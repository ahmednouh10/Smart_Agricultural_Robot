// U11: every saved planner trajectory, sampled as the JTC does (quintic spline through position / velocity / acceleration, 100 Hz,
// position + velocity commands, stamped now + lead time) and fed to the real FirmwareCore: clamp_count must stay 0.
// Usage: test_clamp_replay <trajectories.txt>  (written by scripts/replay_clamp.py). Exit code 0 = PASS.
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "greenhouse_robot_hardware/firmware_core.hpp"

using namespace gh_hw;

namespace
{
struct Pt {double t, q[4], v[4], a[4];};
struct Traj {std::string name; std::vector<Pt> p;};
const int kAxisOf[4] = {LIFT, SHOULDER, ELBOW, WRIST_PITCH};

// cubic Hermite through (p0, v0) -> (p1, v1): what JTC uses when the goal carries positions and velocities only
void cubic(double p0, double v0, double p1, double v1, double T, double s, double & p, double & v)
{
  const double c2 = 3 * (p1 - p0) / (T * T) - (2 * v0 + v1) / T, c3 = -2 * (p1 - p0) / (T * T * T) + (v0 + v1) / (T * T);
  p = p0 + v0 * s + c2 * s * s + c3 * s * s * s; v = v0 + 2 * c2 * s + 3 * c3 * s * s;
}
// quintic through (p0, v0, a0) -> (p1, v1, a1) over T at time s in [0, T]
void quintic(double p0, double v0, double a0, double p1, double v1, double a1, double T, double s, double & p, double & v)
{
  const double c0 = p0, c1 = v0, c2 = 0.5 * a0, T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
  const double c3 = (20 * (p1 - p0) - (8 * v1 + 12 * v0) * T - (3 * a0 - a1) * T2) / (2 * T3);
  const double c4 = (-30 * (p1 - p0) + (14 * v1 + 16 * v0) * T + (3 * a0 - 2 * a1) * T2) / (2 * T4);
  const double c5 = (12 * (p1 - p0) - 6 * (v1 + v0) * T - (a0 - a1) * T2) / (2 * T5);
  p = c0 + c1 * s + c2 * s * s + c3 * s * s * s + c4 * s * s * s * s + c5 * s * s * s * s * s;
  v = c1 + 2 * c2 * s + 3 * c3 * s * s + 4 * c4 * s * s * s + 5 * c5 * s * s * s * s;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {std::fprintf(stderr, "usage: %s trajectories.txt\n", argv[0]); return 2;}
  std::ifstream in(argv[1]); std::string line; std::vector<Traj> trajs;
  while (std::getline(in, line)) {
    if (line.rfind("TRAJ ", 0) == 0) {
      std::istringstream s(line); std::string tag; Traj t; int n; s >> tag >> t.name >> n;
      for (int i = 0; i < n; ++i) {std::getline(in, line); std::istringstream r(line); Pt p; r >> p.t; for (int k = 0; k < 4; ++k) {r >> p.q[k];} for (int k = 0; k < 4; ++k) {r >> p.v[k];} for (int k = 0; k < 4; ++k) {r >> p.a[k];} t.p.push_back(p);}
      trajs.push_back(t);
    }
  }
  const std::string var = argc > 2 ? argv[2] : "C";
  const bool variant_b = var == "B" || var == "C", cubic_only = var == "C";
  int bad = 0; uint64_t worst = 0; std::string worst_name;
  for (const Traj & tr : trajs) {
    FirmwareCore core; uint64_t t = 1000000;
    double q0[4]; for (int k = 0; k < 4; ++k) {q0[k] = tr.p.front().q[k];}
    const double arm[3] = {q0[0], q0[1], q0[2]}; core.homed_arm(arm); core.homed_steer(0.0);
    // waypoints as the JTC builds them: the current state (at rest) then the points after t = 0
    // variant A (the effort record's convention, exec_compare / mjarm.traj_points): the t = 0 point is dropped and JTC prepends the
    // current state with zero acceleration. variant B (what MoveIt sends): the t = 0 point is kept. Selected by argv[2] = "A" | "B". variant C (default): B with positions + velocities only (no accelerations in the goal), so JTC interpolates cubic.
    std::vector<Pt> w; Pt s0{}; s0.t = 0.0; for (int k = 0; k < 4; ++k) {s0.q[k] = q0[k]; s0.v[k] = 0.0; s0.a[k] = 0.0;}
    if (variant_b) {for (const Pt & p : tr.p) {w.push_back(p);}} else {w.push_back(s0); for (const Pt & p : tr.p) {if (p.t > 1e-6) {w.push_back(p);}}}
    const double T = w.back().t;
    auto sample = [&](double x, double * pos, double * vel) {
      for (int k = 0; k < 4; ++k) {pos[k] = w.back().q[k]; vel[k] = 0.0;}
      if (x <= 0.0) {for (int k = 0; k < 4; ++k) {pos[k] = q0[k]; vel[k] = 0.0;} return;}
      if (x >= T) {return;}
      size_t i = 1; while (i < w.size() - 1 && w[i].t < x) {++i;}
      const Pt & a = w[i - 1], & b = w[i];
      for (int k = 0; k < 4; ++k) {if (cubic_only) {cubic(a.q[k], a.v[k], b.q[k], b.v[k], b.t - a.t, x - a.t, pos[k], vel[k]);} else {quintic(a.q[k], a.v[k], a.a[k], b.q[k], b.v[k], b.a[k], b.t - a.t, x - a.t, pos[k], vel[k]);}}
    };
    // pre-roll: hold at the start pose (the pitch servo axis starts at 0 and slews there), then reset the counters of interest
    CommandMsg c; c.host_time_us = t; c.t_exec_us = t; c.mode = ModeRequest::ENABLE; for (auto & a : c.axis) {a.cmd = AxisCmd::TRACK;}
    for (int k = 0; k < 3; ++k) {c.axis[kAxisOf[k]].ref = static_cast<float>(q0[k]);}
    core.on_command(c, t);
    unsigned axes_mask = 0; uint64_t t_start = 0; uint16_t clamp0 = 0, resync0 = 0; const double t_traj0 = 2.0;
    const int total_ms = static_cast<int>((t_traj0 + T + 0.6) * 1000);
    for (int ms = 0; ms < total_ms; ++ms) {
      if (ms % 10 == 0) {
        CommandMsg m; m.host_time_us = t; m.t_exec_us = t + static_cast<uint64_t>(kLeadTime * 1e6); m.mode = ModeRequest::NONE;
        const double x = (m.t_exec_us - 1000000) * 1e-6 - t_traj0; double pos[4], vel[4]; sample(x, pos, vel);
        for (int i = 0; i < kNumAxes; ++i) {m.axis[i].cmd = AxisCmd::TRACK; m.axis[i].ref = 0.f; m.axis[i].ref_dot = 0.f;}
        for (int k = 0; k < 4; ++k) {m.axis[kAxisOf[k]].ref = static_cast<float>(pos[k]); m.axis[kAxisOf[k]].ref_dot = static_cast<float>(vel[k]);}
        if (std::getenv("GH_DEBUG") && tr.name == std::getenv("GH_DEBUG") && ms < 30) {std::printf("send ms %d x %.3f ref_lift %.9f vel %.6f t_exec %llu\n", ms, x, pos[0], vel[0], static_cast<unsigned long long>(m.t_exec_us));}
        core.on_command(m, t);
      }
      for (int i = LIFT; i <= ELBOW; ++i) {core.set_encoder(i, static_cast<int32_t>(std::llround(core.axis(i).step_pos() * kAxes[i].counts_per_unit)));}
      core.set_encoder(WRIST_PITCH, static_cast<int32_t>(std::lround(core.axis(WRIST_PITCH).servo_target() * kAxes[WRIST_PITCH].counts_per_unit)));   // wrist encoder, student 2026-12-15
      t += 1000; core.tick(t, 1e-3); if (ms > static_cast<int>(t_traj0 * 1000) - 50) {axes_mask |= core.state(t).clamp_axes;}
      if (std::getenv("GH_DEBUG") && tr.name == std::getenv("GH_DEBUG") && core.axis(ELBOW).lim.clamped) {std::printf("ms %d lim.p %.9f v %.7f x %.3f\n", ms, core.axis(ELBOW).lim.p, core.axis(ELBOW).lim.v, ms * 1e-3 - 2.0);}
      if (ms == static_cast<int>(t_traj0 * 1000) - 50) {clamp0 = core.clamp_count(); resync0 = core.resync_count(); t_start = t;}
    }
    (void)t_start;
    const uint64_t dc = static_cast<uint16_t>(core.clamp_count() - clamp0), dr = static_cast<uint16_t>(core.resync_count() - resync0);
    if (dc > 0 || dr > 0 || core.fault()) {++bad; if (dc > worst) {worst = dc; worst_name = tr.name;} std::printf("FAIL %s: clamp %llu resync %llu fault %d axes mask 0x%02x\n", tr.name.c_str(), static_cast<unsigned long long>(dc), static_cast<unsigned long long>(dr), core.fault(), axes_mask);}
  }
  std::printf("U11: %zu trajectories replayed, %d with a clamp / resync / fault (worst %llu on %s)\n", trajs.size(), bad, static_cast<unsigned long long>(worst), worst_name.c_str());
  return bad == 0 && trajs.size() == 131 ? 0 : 1;
}
