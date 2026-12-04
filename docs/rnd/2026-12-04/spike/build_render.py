"""Spike: photo-textured leaf meshes (shape from the PlantVillage segmentation mask) rendered by MuJoCo with Mesa."""
import os, glob, numpy as np
from PIL import Image
D = os.path.dirname(os.path.abspath(__file__))
leaves = []
for f in sorted(glob.glob(f"{D}/seg/*.jpg")):
    im = np.asarray(Image.open(f).convert("RGB")).astype(float)
    mask = im.sum(-1) > 45
    from scipy import ndimage
    mask = ndimage.binary_opening(ndimage.binary_fill_holes(mask), iterations=2)
    # bleed leaf colour into the background so edge texels are never black
    _, (ii, jj) = ndimage.distance_transform_edt(~mask, return_indices=True)
    im = im[ii, jj]
    n = 128; h, w = mask.shape; cs = h // n
    cell = ndimage.binary_erosion(mask, iterations=2).reshape(n, cs, n, cs).mean((1, 3)) > 0.5
    V, T, F, idx = [], [], [], {}
    def vid(i, j):
        if (i, j) not in idx:
            idx[(i, j)] = len(V); V.append((j / n - 0.5, 0.0, 0.5 - i / n)); T.append((j / n, 1 - i / n))   # leaf in x-z plane, 1 unit
        return idx[(i, j)]
    for i in range(n):
        for j in range(n):
            if cell[i, j]:
                a, b, c, d = vid(i, j), vid(i, j + 1), vid(i + 1, j + 1), vid(i + 1, j)
                F += [(a, b, c), (a, c, d), (a, c, b), (a, d, c)]          # both sides
    name = os.path.basename(f)[:-4]
    Image.fromarray(im.astype(np.uint8)).save(f"{D}/{name}.png")
    leaves.append((name, V, T, F))
    # true petiole end: lowest mask pixel row's mean column -> approx stalk tip (PlantVillage leaves stand stalk-down)
ext = f'''<mujoco model="leaf_spike"><visual><global offwidth="848" offheight="480"/><quality shadowsize="2048"/>
<headlight ambient="0.55 0.55 0.55" diffuse="0.6 0.6 0.6"/></visual>
<asset><texture name="soil" type="2d" builtin="flat" width="64" height="64" rgb1="0.33 0.24 0.16"/>
<material name="soil" texture="soil"/>'''
for n, V, T, F in leaves:
    ext += f'<texture name="t_{n}" type="2d" file="{D}/{n}.png"/><material name="m_{n}" texture="t_{n}" specular="0.1" shininess="0.2"/>'
    ext += f'<mesh name="g_{n}" vertex="{" ".join(f"{x:.4f} {y:.4f} {z:.4f}" for x,y,z in V)}" texcoord="{" ".join(f"{u:.4f} {v:.4f}" for u,v in T)}" face="{" ".join(f"{a} {b} {c}" for a,b,c in F)}" scale="0.09 0.09 0.09" inertia="shell"/>'
ext += '</asset><worldbody><light pos="0.3 -0.6 1.2" dir="-0.2 0.5 -1" diffuse="0.7 0.7 0.7"/>'
ext += '<geom type="plane" size="2 2 0.1" material="soil"/><geom type="box" pos="0 0.35 0.4" size="1 0.01 0.6" rgba="0.42 0.36 0.28 1"/>'
for k, (n, *_ ) in enumerate(leaves):
    x = -0.055 + (k % 2) * 0.11; z = 0.42 + (0.05 if k < 2 else -0.05)
    ext += f'<geom type="mesh" mesh="g_{n}" material="m_{n}" pos="{x:.3f} 0.0 {z:.3f}" euler="{8*(k-1.5):.0f} 0 {10*(k-1.5):.0f}" contype="0" conaffinity="0"/>'
ext += '<camera name="d405" pos="0 -0.21 0.42" xyaxes="1 0 0 0 0 1" fovy="58"/></worldbody></mujoco>'
open(f"{D}/scene.xml", "w").write(ext)
import mujoco
m = mujoco.MjModel.from_xml_path(f"{D}/scene.xml"); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
r = mujoco.Renderer(m, 480, 848); r.update_scene(d, camera="d405"); rgb = r.render()
r.enable_depth_rendering(); r.update_scene(d, camera="d405"); dep = r.render()
Image.fromarray(rgb).save(f"{D}/render.png"); np.save(f"{D}/depth.npy", dep)
print("rendered", rgb.shape, "depth range %.3f-%.3f m" % (dep[dep > 0].min(), dep.max()), "| GL:", os.environ.get("MUJOCO_GL"))
