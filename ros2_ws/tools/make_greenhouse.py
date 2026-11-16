#!/usr/bin/env python3
"""Generate the greenhouse Gazebo model and world (the default test environment).

    python3 tools/make_greenhouse.py                 # then: colcon build --symlink-install
    python3 tools/make_greenhouse.py --worlds-only   # rewrite only the .world files (soil, cut force), no Blender

Edit PARAMS below and re-run to change the layout, the plant size or the soil. Writes:
    src/greenhouse_robot_bringup/models/greenhouse/   model.sdf, model.config, meshes/*.dae, materials/, params.json
    src/greenhouse_robot_bringup/worlds/greenhouse.world          (default world of sim.launch.py)
    src/greenhouse_robot_bringup/worlds/greenhouse_camera.world   (same + still cameras, for tools/greenhouse_shots.py)
The meshes are built by Blender in the background (tools/blender_greenhouse.py). Check the arm reach afterwards with
tools/check_reach.py.

Frame: x along the rows, y across, z up. The robot spawns at the origin, in the headland, facing down its aisle (y = 0).
"""
import json, os, subprocess, sys
import numpy as np
from PIL import Image

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRINGUP = os.path.join(WS, "src", "greenhouse_robot_bringup")
MODEL = os.path.join(BRINGUP, "models", "greenhouse")

PARAMS = dict(
    seed=7,
    # ---- layout (student's data checklist: aisle 70-80 cm, bed 90-100 cm with two staggered lines, plants 40-50 cm apart,
    #      2.5-3 plants/m2, headland 120-150 cm). Aisle and plant-line position are chosen inside those ranges so that the
    #      arm (lateral reach 0.557 m) reaches the plant lines on both sides: stems at 0.35 + 0.15 = 0.50 m from the aisle centre.
    aisle_width=0.70,
    bed_width=0.90, bed_height=0.15,          # raised bed ("mastaba") with plastic mulch
    line_from_edge=0.15,                      # plant line to the bed edge; the two lines are 0.60 m apart
    plant_spacing=0.45,
    n_beds=5, robot_aisle=1,                  # 5 beds, 4 aisles; the robot's aisle is between bed 1 and bed 2 (0-based, from +y)
    row_length=11.0, row_x_start=0.8,         # ASSUMED short section of a 40 m house (rendering cost)
    headland_front=1.5, headland_rear=1.2,
    # ---- plants: tomato about 6-8 weeks after transplanting. The height is limited by the robot, not by the crop: the cutting
    #      point reaches 0.858 m above the floor (lift 0.42 m, wrist level). Mature trellised plants grow to 2-2.5 m.
    plant_height_min=0.50, plant_height_max=0.66,   # above the bed top -> tallest point 0.81 m above the aisle floor
    canopy_radius=0.22,
    infected_leaf_fraction=0.04,              # yellow-brown leaves: separate models the shear can cut off (see leaf_models)
    leaf_nominal_length=0.25, leaf_rise=0.45, leaf_droop=0.70,   # shape of an infected leaf (stalk rises about 11 deg)
    stalk_radius=0.003,                       # leaf stalk (petiole) collision radius; real tomato petioles are 4-8 mm thick
    cut_force=33.0,                           # N each jaw must apply to cut the stalk: tomato pedicel 4 mm, 32.8 N (Agronomy 14:2274, 2024). Measure on real petioles
    leaf_mass=0.010,
    # ---- structure: single-span plastic tunnel, ASSUMED 9 m wide x 3.2 m high (common Egyptian plastic house section)
    house_width=9.0, house_height=3.2, hoop_spacing=2.0, wire_height=2.2, door_width=3.0, door_height=2.4,
    # ---- soil (wheel-soil contact). mu: rubber on sandy loam / clay loam, 0.38-0.40 (Varghese et al. 2012, cited in the
    #      reference paper), range studied 0.3-0.5. Gazebo uses the SMALLER of the tyre mu (sim.launch.py mu:=, default 0.5)
    #      and this soil mu. Contact stiffness 500 kN/m and damping 3 kN s/m (rubber tyre on agricultural soil, Yoo et al.
    #      2021) are tyre-soil PAIR values and stay on the tyres (sim.launch.py kp:=, kd:=): Gazebo puts the two surfaces'
    #      stiffnesses in series, so setting them on the soil as well would halve the stiffness. Rolling resistance:
    #      sim.launch.py crr:= (default 0.10, assumed). None of these was measured on Egyptian greenhouse soil.
    soil_mu=0.40,
    robot_half_width=0.245,
)


def derive(P):
    pitch = P["aisle_width"] + P["bed_width"]
    P["bed_centres"] = [round((P["robot_aisle"] + 0.5 - i) * pitch, 4) for i in range(P["n_beds"])]
    P["aisle_centres"] = [round((P["robot_aisle"] - i) * pitch, 4) for i in range(P["n_beds"] - 1)]
    P["house_y_centre"] = round(sum(P["bed_centres"]) / P["n_beds"], 4)
    P["house_x_start"] = round(P["row_x_start"] - P["headland_front"], 4)
    P["house_length"] = round(P["headland_front"] + P["row_length"] + P["headland_rear"], 4)
    P["plants_per_m2"] = round(2 / (pitch * P["plant_spacing"]), 2)
    P["side_path"] = round((P["house_width"] - P["n_beds"] * P["bed_width"] - (P["n_beds"] - 1) * P["aisle_width"]) / 2, 3)
    return P


def soil_texture(path, rgb, seed):
    """Tileable soil texture: smooth noise at three scales plus small dark and light grains."""
    rng = np.random.default_rng(seed); n = 512; img = np.zeros((n, n))
    for cells, w in ((8, 0.5), (32, 0.3), (128, 0.2)):
        g = rng.random((cells, cells)); g = np.kron(g, np.ones((n // cells, n // cells)))
        k = n // cells
        for ax in (0, 1):                                    # blur by averaging rolled copies (keeps it tileable)
            g = sum(np.roll(g, s, axis=ax) for s in range(-k // 2, k // 2 + 1)) / (2 * (k // 2) + 1)
        img += w * (g - g.mean()) / (g.std() + 1e-9)
    img = 1 + 0.10 * img
    speck = rng.random((n, n)); img[speck > 0.985] *= 0.75; img[speck < 0.01] *= 1.2
    out = np.clip(np.array(rgb)[None, None, :] * img[:, :, None], 0, 255).astype(np.uint8)
    Image.fromarray(out).save(path)


def box(name, size, pose, material, collision=False, mu=None):
    s = " ".join(f"{v:g}" for v in size); p = " ".join(f"{v:g}" for v in pose)
    out = f'      <visual name="{name}"><pose>{p} 0 0 0</pose><geometry><box><size>{s}</size></box></geometry>{material}</visual>\n'
    if collision:
        out += (f'      <collision name="{name}_c"><pose>{p} 0 0 0</pose><geometry><box><size>{s}</size></box></geometry>'
                f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>\n')
    return out


def script(name):
    return ("<material><script><uri>model://greenhouse/materials/scripts</uri><uri>model://greenhouse/materials/textures</uri>"
            f"<name>{name}</name></script></material>")


def colour(r, g, b, spec=0.05):
    return f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse><specular>{spec} {spec} {spec} 1</specular></material>"


def model_sdf(P):
    mu = P["soil_mu"]; hx, hl = P["house_x_start"], P["house_length"]; yc = P["house_y_centre"]
    xm = P["row_x_start"] + P["row_length"] / 2
    s = '<?xml version="1.0"?>\n<!-- GENERATED by tools/make_greenhouse.py: do not edit, change PARAMS there and re-run. -->\n'
    s += '<sdf version="1.6">\n  <model name="greenhouse">\n    <static>true</static>\n    <link name="link">\n'
    s += (f'      <collision name="soil"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>'
          f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>\n')
    s += f'      <visual name="outside"><pose>{hx + hl / 2:g} {yc:g} -0.02 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry>{script("Greenhouse/Sand")}</visual>\n'
    s += box("floor", (hl, P["house_width"], 0.02), (hx + hl / 2, yc, -0.01), script("Greenhouse/Soil"))
    for i, yb in enumerate(P["bed_centres"]):
        s += box(f"bed{i}", (P["row_length"], P["bed_width"], P["bed_height"]), (xm, yb, P["bed_height"] / 2), script("Greenhouse/BedSoil"), True, mu)
        s += box(f"mulch{i}", (P["row_length"] - 0.1, P["bed_width"] - 0.08, 0.006), (xm, yb, P["bed_height"] + 0.003), colour(0.04, 0.04, 0.045, 0.25))
    for name, extra in (("crop", ""), ("structure", ""), ("cover", "<transparency>0.78</transparency><cast_shadows>false</cast_shadows>")):
        s += f'      <visual name="{name}"><geometry><mesh><uri>model://greenhouse/meshes/{name}.dae</uri></mesh></geometry>{extra}</visual>\n'
    return s + "    </link>\n  </model>\n</sdf>\n"


MATERIALS = """// GENERATED by tools/make_greenhouse.py
material Greenhouse/Soil
{ technique { pass { ambient 0.85 0.85 0.85 1  diffuse 1 1 1 1  specular 0.02 0.02 0.02 1 2
  texture_unit { texture soil.png  scale %(sx).4f %(sy).4f } } } }
material Greenhouse/BedSoil
{ technique { pass { ambient 0.85 0.85 0.85 1  diffuse 1 1 1 1  specular 0.02 0.02 0.02 1 2
  texture_unit { texture bed_soil.png  scale 0.1 0.5 } } } }
material Greenhouse/Sand
{ technique { pass { ambient 0.85 0.85 0.85 1  diffuse 1 1 1 1  specular 0.02 0.02 0.02 1 2
  texture_unit { texture sand.png  scale 0.02 0.02 } } } }
"""


def leaf_models(P, leaves):
    """Each infected leaf: a small model held by a fixed joint ("stalk") to the world. One LeafCutPlugin in the world
    (greenhouse_robot_gazebo) detaches the joint when both shear jaws press on the stalk with cut_force."""
    import math
    out = ""; t0, t1 = 0.02, 0.35; rise, droop = P["leaf_rise"], P["leaf_droop"]
    at = lambda t: (t, rise * t - droop * t * t)                      # stalk curve in units of the leaf length (x, z)
    (xa, za), (xb, zb) = at(t0), at(t1)
    theta = math.atan2(zb - za, xb - xa); seg = math.hypot(xb - xa, zb - za)
    for i, lf in enumerate(leaves):
        L = lf["length"]; x, y, z = lf["petiole_base"]; sc = L / P["leaf_nominal_length"]
        cx, cz, ln = L * (xa + xb) / 2, L * (za + zb) / 2, L * seg
        lf.update(name=f"infected_leaf_{i}", stalk_angle=round(theta, 4), stalk_from=round(L * t0, 4), stalk_to=round(L * t1, 4))
        out += f'''    <model name="infected_leaf_{i}">
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {lf["az"]:.4f}</pose>
      <allow_auto_disable>false</allow_auto_disable>
      <link name="leaf">
        <inertial><pose>{0.4 * L:.4f} 0 {0.03 * L:.4f} 0 0 0</pose><mass>{P["leaf_mass"]}</mass>
          <inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <visual name="v"><geometry><mesh><uri>model://greenhouse/meshes/infected_leaf.dae</uri><scale>{sc:.3f} {sc:.3f} {sc:.3f}</scale></mesh></geometry></visual>
        <collision name="stalk"><pose>{cx:.4f} 0 {cz:.4f} 0 {math.pi / 2 - theta:.4f} 0</pose>
          <geometry><cylinder><radius>{P["stalk_radius"]}</radius><length>{ln:.4f}</length></cylinder></geometry>
          <surface><contact><ode><kp>2e5</kp><kd>50</kd><max_vel>0.05</max_vel><min_depth>0.0001</min_depth></ode></contact>
            <friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface></collision>
      </link>
      <joint name="stalk" type="fixed"><parent>world</parent><child>leaf</child></joint>
    </model>
'''
    return out


def world_sdf(P, leaves, cameras=False):
    cams = leaf_models(P, leaves)
    cams += (f'    <plugin name="leaf_cut" filename="libleaf_cut_plugin.so"><cut_force>{P["cut_force"]}</cut_force>'
             f'<hold_steps>20</hold_steps><model_prefix>infected_leaf_</model_prefix></plugin>\n')
    if cameras:                                               # still cameras for tools/greenhouse_shots.py
        yc = P["house_y_centre"]
        xs = P["row_x_start"] + 0.25 - 0.144 + 4 * P["plant_spacing"]      # robot position for the stills (station 2)
        for name, pose in (("overview", f"-5.0 {yc - 4.2:g} 3.2 0 0.245 0.40"), ("aisle", f"{xs - 2.4:g} 0 1.45 0 0.33 0"),
                           ("side", f"{xs + 2.1:g} -0.02 1.0 0 0.22 3.1416"), ("top", f"{xs + 0.2:g} 0 3.0 0 1.5707 0")):
            cams += (f'    <model name="cam_{name}"><static>true</static><pose>{pose}</pose><link name="link">'
                     f'<sensor name="cam" type="camera"><always_on>1</always_on><update_rate>1</update_rate><camera>'
                     f'<horizontal_fov>1.15</horizontal_fov><image><width>1280</width><height>720</height></image>'
                     f'<clip><near>0.05</near><far>150</far></clip><save enabled="true"><path>/tmp/gh_shots/{name}</path></save>'
                     f'</camera></sensor></link></model>\n')
    return f'''<?xml version="1.0"?>
<!-- GENERATED by tools/make_greenhouse.py. Tomato greenhouse: {P["n_beds"]} raised beds x 2 plant lines, {P["row_length"]:g} m rows,
     aisle {P["aisle_width"]:g} m, bed {P["bed_width"]:g} m, plants {P["plant_spacing"]:g} m apart ({P["plants_per_m2"]} plants/m2), soil mu {P["soil_mu"]}.
     The robot spawns at the origin, in the {P["headland_front"]:g} m headland, facing down its aisle (y = 0). 1 ms physics.
     infected_leaf_N: cuttable leaves (stalk joint breaks when both shear jaws apply {P["cut_force"]:g} N, LeafCutPlugin). -->
<sdf version="1.6">
  <world name="greenhouse">
    <scene>
      <ambient>0.62 0.62 0.62 1</ambient>
      <background>0.72 0.84 0.95 1</background>
      <shadows>false</shadows>
    </scene>
    <include><uri>model://sun</uri></include>
    <include><uri>model://greenhouse</uri></include>
{cams}    <gui>
      <camera name="user_camera"><pose>-3.4 -2.3 2.1 0 0.30 0.40</pose></camera>
    </gui>
    <physics name="default_physics" default="0" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
      <ode>
        <solver><type>quick</type><iters>50</iters><sor>1.3</sor></solver>
        <constraints><cfm>0</cfm><erp>0.2</erp><contact_max_correcting_vel>100</contact_max_correcting_vel><contact_surface_layer>0.001</contact_surface_layer></constraints>
      </ode>
    </physics>
  </world>
</sdf>
'''


def worlds_only():
    """Rewrite the two world files from the existing meshes/crop_info.json (no Blender)."""
    P = json.load(open(os.path.join(MODEL, "params.json")))
    info = json.load(open(os.path.join(MODEL, "meshes", "crop_info.json")))
    P.update({k: v for k, v in PARAMS.items() if k in ("cut_force", "stalk_radius", "leaf_mass", "soil_mu")})
    open(os.path.join(BRINGUP, "worlds", "greenhouse.world"), "w").write(world_sdf(P, info["infected_leaves"]))
    open(os.path.join(BRINGUP, "worlds", "greenhouse_camera.world"), "w").write(world_sdf(P, info["infected_leaves"], cameras=True))
    open(os.path.join(MODEL, "model.sdf"), "w").write(model_sdf(P))
    json.dump(info, open(os.path.join(MODEL, "meshes", "crop_info.json"), "w"), indent=1)
    print("rewrote the worlds from the existing meshes")


def main():
    if "--worlds-only" in sys.argv:
        return worlds_only()
    P = derive(dict(PARAMS))
    for d in ("meshes", os.path.join("materials", "scripts"), os.path.join("materials", "textures")):
        os.makedirs(os.path.join(MODEL, d), exist_ok=True)
    json.dump(P, open(os.path.join(MODEL, "params.json"), "w"), indent=1)
    r = subprocess.run(["blender", "-b", "--python", os.path.join(WS, "tools", "blender_greenhouse.py"), "--",
                        os.path.join(MODEL, "params.json"), os.path.join(MODEL, "meshes")], capture_output=True, text=True)
    ok = [l for l in r.stdout.splitlines() if "GREENHOUSE_MESHES_OK" in l]
    if not ok:
        print(r.stdout[-3000:], r.stderr[-3000:]); sys.exit("Blender failed")
    print(ok[0])
    info = json.load(open(os.path.join(MODEL, "meshes", "crop_info.json")))
    P["plants"] = info["plants"]; P["tallest_point"] = round(info["tallest"], 3)
    json.dump(P, open(os.path.join(MODEL, "params.json"), "w"), indent=1)
    T = os.path.join(MODEL, "materials", "textures")
    soil_texture(os.path.join(T, "soil.png"), (148, 112, 78), 1)        # sandy loam, dry surface
    soil_texture(os.path.join(T, "bed_soil.png"), (110, 80, 55), 2)     # moist bed soil
    soil_texture(os.path.join(T, "sand.png"), (205, 180, 135), 3)       # desert sand outside
    open(os.path.join(MODEL, "materials", "scripts", "greenhouse.material"), "w").write(
        MATERIALS % dict(sx=2.0 / P["house_length"], sy=2.0 / P["house_width"]))
    open(os.path.join(MODEL, "model.sdf"), "w").write(model_sdf(P))
    open(os.path.join(MODEL, "model.config"), "w").write(
        '<?xml version="1.0"?>\n<model><name>greenhouse</name><version>1.0</version><sdf version="1.6">model.sdf</sdf>'
        '<description>Tomato greenhouse generated by tools/make_greenhouse.py</description></model>\n')
    open(os.path.join(BRINGUP, "worlds", "greenhouse.world"), "w").write(world_sdf(P, info["infected_leaves"]))
    open(os.path.join(BRINGUP, "worlds", "greenhouse_camera.world"), "w").write(world_sdf(P, info["infected_leaves"], cameras=True))
    json.dump(info, open(os.path.join(MODEL, "meshes", "crop_info.json"), "w"), indent=1)      # now with the leaf model names
    print(f"{P['plants']} plants, tallest point {P['tallest_point']} m above the floor, {P['plants_per_m2']} plants/m2, "
          f"house {P['house_length']} x {P['house_width']} m, side path {P['side_path']} m")
    print("wrote", MODEL, "and worlds/greenhouse.world; now run: colcon build --symlink-install")


if __name__ == "__main__":
    main()
