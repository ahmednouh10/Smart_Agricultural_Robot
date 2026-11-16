"""Blender (background) script: builds the greenhouse meshes from a parameter file and exports Collada.

    blender -b --python tools/blender_greenhouse.py -- <params.json> <mesh output dir>

Called by tools/make_greenhouse.py; not meant to be run by hand. Everything is built in world coordinates
(x along the rows, y across, z up; the robot's aisle is y = 0), so the meshes need no pose in the SDF.
Exports: crop.dae (tomato plants, training strings), structure.dae (hoops, purlins, crop wires, drip lines, door frame),
cover.dae (plastic film). Writes crop_info.json (plant count, tallest point, infected leaves = ground truth).
"""
import bpy, bmesh, json, math, os, random, sys
from mathutils import Vector, Matrix

argv = sys.argv[sys.argv.index("--") + 1:]
P = json.load(open(argv[0])); OUT = argv[1]
rng = random.Random(P["seed"])
X, Z = Vector((1, 0, 0)), Vector((0, 0, 1))
NEW = []                                   # vertices created for the plant being built (to clamp its height)


def material(name, rgb):
    m = bpy.data.materials.new(name); m.diffuse_color = (*rgb, 1); m.use_nodes = True
    bsdf = m.node_tree.nodes["Principled BSDF"]; bsdf.inputs["Base Color"].default_value = (*rgb, 1)
    bsdf.inputs["Specular"].default_value = 0.1; bsdf.inputs["Roughness"].default_value = 0.8
    return m


def tube(bm, pts, radii, sides, mi, ref):
    """Tube through pts; ref = a fixed axis not parallel to the tube (keeps the rings untwisted)."""
    rings, faces = [], []
    for i, p in enumerate(pts):
        d = (pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]).normalized()
        u = d.cross(ref).normalized(); v = d.cross(u).normalized()
        r = radii[i] if isinstance(radii, (list, tuple)) else radii
        ring = [bm.verts.new(p + r * (math.cos(2 * math.pi * k / sides) * u + math.sin(2 * math.pi * k / sides) * v)) for k in range(sides)]
        rings.append(ring); NEW.extend(ring)
    for a, b in zip(rings, rings[1:]):
        for k in range(sides):
            f = bm.faces.new((a[k], a[(k + 1) % sides], b[(k + 1) % sides], b[k])); f.material_index = mi; f.smooth = True
            faces.append(f)
    bmesh.ops.recalc_face_normals(bm, faces=faces)


def sphere(bm, c, r, mi):
    kw = dict(u_segments=7, v_segments=5, matrix=Matrix.Translation(c))
    try: out = bmesh.ops.create_uvsphere(bm, radius=r, **kw)
    except TypeError: out = bmesh.ops.create_uvsphere(bm, diameter=r, **kw)        # Blender < 3.0
    NEW.extend(out["verts"])
    for f in {f for v in out["verts"] for f in v.link_faces}:
        f.material_index = mi; f.smooth = True


def leaflet(bm, base, d, n, L, W, mi):
    """A pointed leaflet from base along d (n = leaf-plane normal). Both sides are built: Gazebo culls back faces."""
    s = d.cross(n).normalized(); droop = -0.25 * L
    pts = [base, base + d * 0.30 * L + s * 0.5 * W + n * 0.006, base + d * 0.30 * L - s * 0.5 * W + n * 0.006,
           base + d * 0.68 * L + s * 0.38 * W + n * droop * 0.3, base + d * 0.68 * L - s * 0.38 * W + n * droop * 0.3,
           base + d * L + n * droop]
    for order in (((0, 1, 2), (1, 3, 4, 2), (3, 5, 4)), ((0, 2, 1), (1, 2, 4, 3), (3, 4, 5))):
        v = [bm.verts.new(p) for p in pts]; NEW.extend(v)
        for idx in order:
            bm.faces.new([v[i] for i in idx]).material_index = mi


def leaf(bm, node, az, length, mi_leaf, mi_stem, shape=None):
    """Compound tomato leaf: a drooping rachis with two leaflet pairs and a terminal leaflet. Returns its mid point."""
    dh = Vector((math.cos(az), math.sin(az), 0))
    rise, droop = shape or (rng.uniform(0.35, 0.6), rng.uniform(0.6, 0.85))
    at = lambda t: node + dh * (t * length) + Z * (length * (rise * t - droop * t * t))
    tube(bm, [at(0), at(0.35), at(0.7)], [0.003, 0.0022, 0.0015], 3, mi_stem, Z)
    Ll = 0.34 * length
    for t in (0.35, 0.7):
        for side in (1, -1):
            a = az + side * math.radians(rng.uniform(55, 75))
            leaflet(bm, at(t), Vector((math.cos(a), math.sin(a), -0.15)).normalized(), Z, Ll * rng.uniform(0.85, 1.1), 0.5 * Ll, mi_leaf)
    tip_dir = (at(1.0) - at(0.7)).normalized()
    leaflet(bm, at(0.7), tip_dir, dh.cross(Z).cross(tip_dir).normalized(), 0.42 * length, 0.2 * length, mi_leaf)
    return at(0.5)


def plant(bm, x, y, z0, h, M, info):
    """One tomato plant rooted at (x, y, z0), h tall, with its training string up to the crop wire."""
    NEW.clear()
    n_seg = max(4, int(h / 0.08)); pts = [Vector((x, y, z0))]
    for i in range(1, n_seg + 1):
        pts.append(Vector((x + rng.uniform(-0.012, 0.012), y + rng.uniform(-0.012, 0.012), z0 + h * i / n_seg)))
    tube(bm, pts, [0.0075 - 0.004 * i / n_seg for i in range(n_seg + 1)], 6, M["stem"], X)
    az = rng.uniform(0, 2 * math.pi); z = 0.10
    while z < h - 0.03:                                          # leaves up the stem, golden-angle spiral
        f = z / h; length = P["canopy_radius"] * (0.75 + 0.9 * f * (1 - f) * 2) * rng.uniform(0.85, 1.1)
        if f > 0.8: length *= 0.55                               # young leaves at the top
        node = pts[min(n_seg, int(round(f * n_seg)))].copy(); node.z = z0 + z
        sick = rng.random() < P["infected_leaf_fraction"] and 0.25 < f < 0.9
        if sick:        # infected leaves are separate, cuttable models in the world (make_greenhouse.py), not part of this mesh
            info["infected_leaves"].append({"petiole_base": [round(c, 4) for c in node], "az": round(az % (2 * math.pi), 4),
                                            "length": round(length, 4)})
        else:
            leaf(bm, node, az, length, M["leaf"] if rng.random() < 0.6 else M["leaf2"], M["stem"])
        az += math.radians(137.5) + rng.uniform(-0.3, 0.3); z += rng.uniform(0.045, 0.065)
    for k in range(rng.choice((1, 1, 2))):                       # fruit trusses on the lower stem
        zt = z0 + h * (0.28 + 0.22 * k) * rng.uniform(0.9, 1.1); a = rng.uniform(0, 2 * math.pi)
        out = Vector((math.cos(a), math.sin(a), 0)); base = Vector((x, y, zt))
        tube(bm, [base, base + out * 0.04 - Z * 0.01, base + out * 0.07 - Z * 0.04], 0.002, 3, M["stem"], Z)
        for j in range(rng.randint(3, 5)):
            r = rng.uniform(0.016, 0.026)
            c = base + out * (0.05 + 0.02 * j) + Vector((rng.uniform(-0.02, 0.02), rng.uniform(-0.02, 0.02), -0.035 - 0.012 * j))
            ripe = rng.random() < (0.55 if k == 0 else 0.15)
            sphere(bm, c, r, M["red"] if ripe else (M["orange"] if rng.random() < 0.25 else M["green"]))
    top = z0 + h
    for v in NEW:                                                # nothing above the stated plant height
        if v.co.z > top: v.co.z = top
    info["tallest"] = max(info["tallest"], max(v.co.z for v in NEW))
    wire = P["wire_height"]
    tube(bm, [Vector((x, y, top - 0.02)), Vector((x, y, wire))], 0.0012, 3, M["twine"], X)


def export(name, bm, mats):
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    for m in mats: me.materials.append(m)
    ob = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(ob)
    bpy.ops.object.select_all(action="DESELECT"); ob.select_set(True); bpy.context.view_layer.objects.active = ob
    bpy.ops.wm.collada_export(filepath=os.path.join(OUT, name + ".dae"), selected=True, triangulate=True)
    return len(me.polygons)


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.context.scene.unit_settings.system = "METRIC"; bpy.context.scene.unit_settings.scale_length = 1.0

# ------------------------------------------------------------------ crop
names = ["stem", "leaf", "leaf2", "sick", "red", "orange", "green", "twine"]
rgb = {"stem": (0.30, 0.45, 0.18), "leaf": (0.13, 0.38, 0.10), "leaf2": (0.22, 0.48, 0.15), "sick": (0.62, 0.50, 0.12),
       "red": (0.80, 0.08, 0.05), "orange": (0.90, 0.45, 0.08), "green": (0.45, 0.62, 0.22), "twine": (0.92, 0.92, 0.85)}
M = {n: i for i, n in enumerate(names)}
bm = bmesh.new(); info = {"plants": 0, "tallest": 0.0, "infected_leaves": []}
x0, x1 = P["row_x_start"], P["row_x_start"] + P["row_length"]
for yb in P["bed_centres"]:
    for li, s in enumerate((1, -1)):                             # two plant lines per bed, staggered ("crow's foot")
        y = yb + s * (P["bed_width"] / 2 - P["line_from_edge"])
        x = x0 + 0.25 + (P["plant_spacing"] / 2 if li else 0.0)
        while x <= x1 - 0.2:
            plant(bm, x + rng.uniform(-0.02, 0.02), y + rng.uniform(-0.015, 0.015), P["bed_height"],
                  rng.uniform(P["plant_height_min"], P["plant_height_max"]), M, info)
            info["plants"] += 1; x += P["plant_spacing"]
info["crop_triangles"] = export("crop", bm, [material("crop_" + n, rgb[n]) for n in names])

# one infected leaf, at the origin along +x, nominal length; the world places and scales it per leaf
bm = bmesh.new()
leaf(bm, Vector((0, 0, 0)), 0.0, P["leaf_nominal_length"], 0, 1, shape=(P["leaf_rise"], P["leaf_droop"]))
export("infected_leaf", bm, [material("leaf_infected", rgb["sick"]), material("leaf_stalk", rgb["stem"])])

# ------------------------------------------------------------------ structure
yc, a, b = P["house_y_centre"], P["house_width"] / 2, P["house_height"]
hx0, hx1 = P["house_x_start"], P["house_x_start"] + P["house_length"]
arc = lambda t, x: Vector((x, yc + a * math.cos(t), b * math.sin(t)))
bm = bmesh.new(); S = {"steel": 0, "black": 1}
n_hoops = int(round(P["house_length"] / P["hoop_spacing"])) + 1
for i in range(n_hoops):
    x = hx0 + (hx1 - hx0) * i / (n_hoops - 1)
    tube(bm, [arc(math.pi * k / 24, x) for k in range(25)], 0.03, 6, S["steel"], X)
for t in (math.radians(d) for d in (25, 55, 90, 125, 155)):     # purlins
    tube(bm, [arc(t, hx0), arc(t, hx1)], 0.02, 6, S["steel"], Z if abs(math.cos(t)) > 0.2 else Vector((0, 1, 0)))
for yb in P["bed_centres"]:
    for s in (1, -1):
        y = yb + s * (P["bed_width"] / 2 - P["line_from_edge"])
        tube(bm, [Vector((x0 - 0.3, y, P["wire_height"])), Vector((x1 + 0.3, y, P["wire_height"]))], 0.003, 4, S["steel"], Z)   # crop wire
        tube(bm, [Vector((x0, y + 0.04, P["bed_height"] + 0.012)), Vector((x1, y + 0.04, P["bed_height"] + 0.012))], 0.008, 5, S["black"], Z)   # drip line
    for x in (x0 - 0.3, x1 + 0.3):                               # end posts carrying the crop wires
        tube(bm, [Vector((x, yb, 0)), Vector((x, yb, P["wire_height"]))], 0.02, 6, S["steel"], X)
        tube(bm, [Vector((x, yb - P["bed_width"] / 2, P["wire_height"])), Vector((x, yb + P["bed_width"] / 2, P["wire_height"]))], 0.015, 5, S["steel"], Z)
dw, dh = P["door_width"] / 2, P["door_height"]                   # door frame in the front gable
for y in (yc - dw, yc + dw):
    tube(bm, [Vector((hx0, y, 0)), Vector((hx0, y, dh))], 0.03, 6, S["steel"], X)
tube(bm, [Vector((hx0, yc - dw, dh)), Vector((hx0, yc + dw, dh))], 0.03, 6, S["steel"], Z)
info["structure_triangles"] = export("structure", bm, [material("steel", (0.62, 0.64, 0.66)), material("drip_black", (0.03, 0.03, 0.03))])

# ------------------------------------------------------------------ plastic cover (both sides, see leaflet)
bm = bmesh.new()
def quad(p):
    for order in ((0, 1, 2, 3), (3, 2, 1, 0)):
        bm.faces.new([bm.verts.new(p[i]) for i in order])
for k in range(24):                                              # roof film
    t0, t1 = math.pi * k / 24, math.pi * (k + 1) / 24
    quad([arc(t0, hx0), arc(t1, hx0), arc(t1, hx1), arc(t0, hx1)])
for x, door in ((hx1, False), (hx0, True)):                      # gables; the front one keeps the doorway open
    n = 36
    for k in range(n):
        ya, yb_ = yc - a + 2 * a * k / n, yc - a + 2 * a * (k + 1) / n
        top = lambda y: b * math.sqrt(max(0.0, 1 - ((y - yc) / a) ** 2))
        low = dh if door and (ya + yb_) / 2 > yc - dw and (ya + yb_) / 2 < yc + dw else 0.0
        if min(top(ya), top(yb_)) > low or low == 0.0:
            quad([Vector((x, ya, low)), Vector((x, yb_, low)), Vector((x, yb_, max(low, top(yb_)))), Vector((x, ya, max(low, top(ya))))])
info["cover_triangles"] = export("cover", bm, [material("film", (0.93, 0.96, 0.96))])

json.dump(info, open(os.path.join(OUT, "crop_info.json"), "w"), indent=1)
print("GREENHOUSE_MESHES_OK", {k: v for k, v in info.items() if k != "infected_leaves"}, "infected leaves:", len(info["infected_leaves"]))
