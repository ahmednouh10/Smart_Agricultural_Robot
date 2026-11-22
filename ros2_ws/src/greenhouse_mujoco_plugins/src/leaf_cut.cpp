// greenhouse.leaf_cut: MuJoCo engine (sensor) plugin. Cuts target leaves when BOTH shear jaws squeeze the petiole.
// ---------------------------------------------------------------------------------------------------------------
// MuJoCo port of the Gazebo LeafCutPlugin (greenhouse_robot_gazebo/src/leaf_cut_plugin.cpp). It is pure MuJoCo (no ROS), so
// the same library runs in Track A (mujoco_ros2_control loads it through the ament index resource "mujoco_plugins") and in
// Track B (Python: mujoco.mj_loadPluginLibrary(...)).
//
// Model convention (written by greenhouse_robot_mujoco/scripts/tomato_aisle.py):
//   equality weld  <weld_prefix><id>   holds the leaf body (free joint) to its petiole body (the plant side)
//   geom           <petiole_prefix><id> collision capsule on the petiole body, the only leaf part the jaws touch
// Every step, after the constraint solve (sensor stage ACC), the plugin sums the contact NORMAL force of each jaw body on
// each petiole geom. When both jaws press with >= cut_force for hold_steps consecutive steps, it sets
// d->eq_active[weld] = 0 (the leaf falls under gravity) and switches that petiole geom's collision off (the stalk is cut,
// so the jaws close through it). A leaf is "cut" exactly when its weld is inactive, so a reset / keyframe / mj_copyData
// restores everything consistently (the hold counters are the plugin state).
// The plugin reads contact forces only: it does not care how the shear is actuated (position or motor actuator).
//
// Recorder (for replay / video): when `record` (or env LEAF_CUT_RECORD) is a path prefix, the first mjData that is
// stepped writes rows [time, qpos(nq), eq_active(neq)] as little-endian float64 at `record_rate` Hz of simulation time
// to <prefix>.bin, a description to <prefix>.header.json, an exact copy of the MJCF (config `mjcf`) to <prefix>.mjcf.xml,
// and one JSON line per cut to <prefix>.events.jsonl. Cut events are also printed on stderr ("[leaf_cut] ...").
//
// Sensor output (3 per leaf, model order): attached (1/0), F_left [N], F_right [N] of the current step.
//
// MJCF:
//   <extension><plugin plugin="greenhouse.leaf_cut"><instance name="leaf_cut">
//     <config key="cut_force" value="20"/> <config key="hold_steps" value="20"/> ...</instance></plugin></extension>
//   <sensor><plugin name="leaf_cut" instance="leaf_cut"/></sensor>
#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

namespace {

const char* kAttributes[] = {"cut_force", "hold_steps", "left_jaw", "right_jaw", "weld_prefix",
                             "petiole_prefix", "record", "record_rate", "mjcf"};

std::string cfg(const mjModel* m, int instance, const char* key, const char* dflt) {
  const char* v = mj_getPluginConfig(m, instance, key);
  return (v && v[0]) ? std::string(v) : std::string(dflt);
}

struct Leaf {
  std::string id;
  int eq = -1, geom = -1, conaffinity = 0, contype = 0;
};

struct Layout {                    // per model, rebuilt if the model pointer changes
  const mjModel* m = nullptr;
  int instance = -1, sensor_adr = -1, left = -1, right = -1, hold = 20;
  double cut_force = 20.0;
  std::vector<Leaf> leaves;
  std::vector<int> geom2leaf;
};

Layout g_lay;

const Layout& layout(const mjModel* m, int instance) {
  if (g_lay.m == m && g_lay.instance == instance) return g_lay;
  Layout L; L.m = m; L.instance = instance;
  L.cut_force = std::atof(cfg(m, instance, "cut_force", "20").c_str());
  L.hold = std::atoi(cfg(m, instance, "hold_steps", "20").c_str());
  L.left = mj_name2id(m, mjOBJ_BODY, cfg(m, instance, "left_jaw", "left_blade_link").c_str());
  L.right = mj_name2id(m, mjOBJ_BODY, cfg(m, instance, "right_jaw", "right_blade_link").c_str());
  const std::string wp = cfg(m, instance, "weld_prefix", "leaf_weld_"), pp = cfg(m, instance, "petiole_prefix", "petiole_");
  L.geom2leaf.assign(m->ngeom, -1);
  for (int i = 0; i < m->neq; ++i) {
    const char* n = mj_id2name(m, mjOBJ_EQUALITY, i);
    if (!n || std::strncmp(n, wp.c_str(), wp.size()) != 0) continue;
    Leaf f; f.id = n + wp.size(); f.eq = i;
    f.geom = mj_name2id(m, mjOBJ_GEOM, (pp + f.id).c_str());
    if (f.geom < 0) { mju_warning("leaf_cut: no petiole geom %s%s", pp.c_str(), f.id.c_str()); continue; }
    f.contype = m->geom_contype[f.geom]; f.conaffinity = m->geom_conaffinity[f.geom];
    L.geom2leaf[f.geom] = (int)L.leaves.size(); L.leaves.push_back(f);
  }
  for (int i = 0; i < m->nsensor; ++i)
    if (m->sensor_type[i] == mjSENS_PLUGIN && m->sensor_plugin[i] == instance) L.sensor_adr = m->sensor_adr[i];
  if (L.left < 0 || L.right < 0) mju_warning("leaf_cut: jaw bodies not found");
  g_lay = L;
  return g_lay;
}

int count_leaves(const mjModel* m, int instance) {
  const std::string wp = cfg(m, instance, "weld_prefix", "leaf_weld_");
  int n = 0;
  for (int i = 0; i < m->neq; ++i) {
    const char* s = mj_id2name(m, mjOBJ_EQUALITY, i);
    if (s && std::strncmp(s, wp.c_str(), wp.size()) == 0) ++n;
  }
  return n;
}

// ------------------------------------------------------------------ recorder (one per process: the first stepped mjData)
struct Recorder {
  const mjData* owner = nullptr;
  FILE* bin = nullptr;
  FILE* events = nullptr;
  double period = 0.01, next_t = 0.0, last_t = -1.0;
  std::vector<double> row;
  long rows = 0;
};
Recorder g_rec;

std::string json_str(const std::string& s) {
  std::string o = "\"";
  for (char c : s) { if (c == '"' || c == '\\') o += '\\'; o += c; }
  return o + "\"";
}

void open_recorder(const mjModel* m, const mjData* d, int instance, const Layout& L) {
  g_rec.owner = d;
  const char* env = std::getenv("LEAF_CUT_RECORD");
  const std::string prefix = (env && env[0]) ? std::string(env) : cfg(m, instance, "record", "");
  if (prefix.empty()) return;
  namespace fs = std::filesystem;
  std::error_code ec;
  if (fs::path(prefix).has_parent_path()) fs::create_directories(fs::path(prefix).parent_path(), ec);
  const double rate = std::atof(cfg(m, instance, "record_rate", "100").c_str());
  g_rec.period = 1.0 / (rate > 0 ? rate : 100.0);
  g_rec.next_t = d->time; g_rec.last_t = d->time;
  g_rec.bin = std::fopen((prefix + ".bin").c_str(), "wb");
  g_rec.events = std::fopen((prefix + ".events.jsonl").c_str(), "w");
  if (!g_rec.bin) { mju_warning("leaf_cut: cannot write %s.bin", prefix.c_str()); return; }
  const std::string mjcf = cfg(m, instance, "mjcf", "");
  std::string mjcf_copy;
  if (!mjcf.empty() && fs::exists(mjcf)) {
    mjcf_copy = prefix + ".mjcf.xml";
    fs::copy_file(mjcf, mjcf_copy, fs::copy_options::overwrite_existing, ec);
    if (ec) mjcf_copy.clear();
  }
  g_rec.row.assign(1 + m->nq + m->neq, 0.0);
  FILE* h = std::fopen((prefix + ".header.json").c_str(), "w");
  if (h) {
    std::fprintf(h, "{\n \"format\": \"greenhouse.leaf_cut record v1: little-endian float64 rows [time, qpos(nq), eq_active(neq)]\",\n");
    std::fprintf(h, " \"rate_hz\": %.6g,\n \"timestep\": %.9g,\n \"nq\": %d,\n \"neq\": %d,\n \"row_len\": %d,\n",
                 1.0 / g_rec.period, m->opt.timestep, (int)m->nq, (int)m->neq, (int)(1 + m->nq + m->neq));
    std::fprintf(h, " \"cut_force_N\": %.6g,\n \"hold_steps\": %d,\n", L.cut_force, L.hold);
    std::fprintf(h, " \"mjcf_source\": %s,\n \"mjcf\": %s,\n", json_str(mjcf).c_str(), json_str(mjcf_copy).c_str());
    std::fprintf(h, " \"joints\": [");
    for (int j = 0; j < m->njnt; ++j) {
      const char* n = mj_id2name(m, mjOBJ_JOINT, j);
      std::fprintf(h, "%s\n  {\"name\": %s, \"type\": %d, \"qposadr\": %d}", j ? "," : "", json_str(n ? n : "").c_str(),
                   m->jnt_type[j], m->jnt_qposadr[j]);
    }
    std::fprintf(h, "],\n \"equalities\": [");
    for (int i = 0; i < m->neq; ++i) {
      const char* n = mj_id2name(m, mjOBJ_EQUALITY, i);
      std::fprintf(h, "%s%s", i ? ", " : "", json_str(n ? n : "").c_str());
    }
    std::fprintf(h, "],\n \"leaves\": [");
    for (size_t k = 0; k < L.leaves.size(); ++k)
      std::fprintf(h, "%s\n  {\"id\": %s, \"eq_index\": %d, \"petiole_geom\": %d}", k ? "," : "",
                   json_str(L.leaves[k].id).c_str(), L.leaves[k].eq, L.leaves[k].geom);
    std::fprintf(h, "]\n}\n");
    std::fclose(h);
  }
  std::fprintf(stderr, "[leaf_cut] recording %s.bin at %.0f Hz (row = 1 + nq %d + neq %d)\n", prefix.c_str(),
               1.0 / g_rec.period, (int)m->nq, (int)m->neq);
}

void close_recorder() {
  if (g_rec.bin) std::fclose(g_rec.bin);
  if (g_rec.events) std::fclose(g_rec.events);
  g_rec = Recorder();
}

void record(const mjModel* m, const mjData* d) {
  if (!g_rec.bin) return;
  if (d->time < g_rec.last_t - 1e-9) g_rec.next_t = d->time;      // reset: time went back, keep recording
  g_rec.last_t = d->time;
  if (d->time + 1e-9 < g_rec.next_t) return;
  g_rec.next_t += g_rec.period;
  if (g_rec.next_t < d->time) g_rec.next_t = d->time + g_rec.period;
  double* r = g_rec.row.data();
  r[0] = d->time;
  for (int i = 0; i < m->nq; ++i) r[1 + i] = d->qpos[i];
  for (int i = 0; i < m->neq; ++i) r[1 + m->nq + i] = d->eq_active[i] ? 1.0 : 0.0;
  std::fwrite(r, sizeof(double), g_rec.row.size(), g_rec.bin);
  if (++g_rec.rows % 100 == 0) std::fflush(g_rec.bin);
}

// ------------------------------------------------------------------ plugin callbacks
int nstate(const mjModel* m, int instance) { return count_leaves(m, instance); }
int nsensordata(const mjModel* m, int instance, int) { return 3 * count_leaves(m, instance); }
int init(const mjModel*, mjData* d, int instance) { d->plugin_data[instance] = 0; return 0; }
void destroy(mjData* d, int) { if (d == g_rec.owner) close_recorder(); }
void reset(const mjModel* m, mjtNum* state, void*, int instance) {
  const int n = count_leaves(m, instance);
  if (state) for (int k = 0; k < n; ++k) state[k] = 0;
}

void compute(const mjModel* m, mjData* d, int instance, int) {
  const Layout& L = layout(m, instance);
  if (!g_rec.owner) open_recorder(m, d, instance, L);
  const int n = (int)L.leaves.size();
  std::vector<double> fl(n, 0.0), fr(n, 0.0);
  mjtNum f6[6];
  for (int i = 0; i < d->ncon; ++i) {
    const mjContact& c = d->contact[i];
    if (c.exclude || c.efc_address < 0) continue;
    int g = c.geom[0], other = c.geom[1];
    if (g < 0 || other < 0) continue;
    int k = L.geom2leaf[g];
    if (k < 0) { k = L.geom2leaf[other]; std::swap(g, other); }
    if (k < 0) continue;
    const int b = m->geom_bodyid[other];
    if (b != L.left && b != L.right) continue;
    mj_contactForce(m, d, i, f6);
    (b == L.left ? fl : fr)[k] += std::fabs(f6[0]);
  }
  mjtNum* state = d->plugin_state + m->plugin_stateadr[instance];
  mjtNum* out = L.sensor_adr >= 0 ? d->sensordata + L.sensor_adr : nullptr;
  mjModel* mm = const_cast<mjModel*>(m);   // geom collision flags of a cut petiole (the owner data decides)
  for (int k = 0; k < n; ++k) {
    const Leaf& f = L.leaves[k];
    if (d->eq_active[f.eq]) {
      if (fl[k] >= L.cut_force && fr[k] >= L.cut_force) {
        if (++state[k] >= L.hold) {
          d->eq_active[f.eq] = 0; state[k] = 0;
          std::fprintf(stderr, "[leaf_cut] t=%.3f cut %s F_left=%.1f F_right=%.1f N\n", d->time, f.id.c_str(), fl[k], fr[k]);
          if (g_rec.events && d == g_rec.owner) {
            std::fprintf(g_rec.events, "{\"t\": %.4f, \"leaf\": \"%s\", \"F_left\": %.2f, \"F_right\": %.2f}\n", d->time,
                         f.id.c_str(), fl[k], fr[k]);
            std::fflush(g_rec.events);
          }
        }
      } else {
        state[k] = 0;
      }
    }
    if (d == g_rec.owner) {
      mm->geom_contype[f.geom] = d->eq_active[f.eq] ? f.contype : 0;
      mm->geom_conaffinity[f.geom] = d->eq_active[f.eq] ? f.conaffinity : 0;
    }
    if (out) { out[3 * k] = d->eq_active[f.eq] ? 1 : 0; out[3 * k + 1] = fl[k]; out[3 * k + 2] = fr[k]; }
  }
  if (d == g_rec.owner) record(m, d);
}

}  // namespace

mjPLUGIN_LIB_INIT(greenhouse_leaf_cut) {
  mjpPlugin p;
  mjp_defaultPlugin(&p);
  p.name = "greenhouse.leaf_cut";
  p.capabilityflags |= mjPLUGIN_SENSOR;
  p.needstage = mjSTAGE_ACC;
  p.nattribute = sizeof(kAttributes) / sizeof(kAttributes[0]);
  p.attributes = kAttributes;
  p.nstate = nstate;
  p.nsensordata = nsensordata;
  p.init = init;
  p.destroy = destroy;
  p.reset = reset;
  p.compute = compute;
  mjp_registerPlugin(&p);
}
