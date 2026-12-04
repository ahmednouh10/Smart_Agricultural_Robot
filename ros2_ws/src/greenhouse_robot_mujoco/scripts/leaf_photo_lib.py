#!/usr/bin/env python3
"""Photo-leaf library for the tomato aisle (perception step, Phase 2).

Source: PlantVillage *segmented* tomato leaves (github.com/spMohanty/PlantVillage-Dataset, raw/segmented/), 12 photos per
class (Early blight, Late blight, Septoria leaf spot, healthy). Licence and the exact file list: meshes/leaf_photos/SOURCES.md.

  python3 leaf_photo_lib.py select   # (overwrites FILES.json: re-apply its 'excluded' list) network (gh api + raw download): 20 evenly spaced candidates per class, analysed,
                                     #   the 12 best per class kept -> meshes/leaf_photos/FILES.json (the fixed list)
  python3 leaf_photo_lib.py build    # FILES.json -> textures (colour bled), leaf_lib.json (outline mask, leaflet base, tip),
                                     #   contact_sheet.png, SOURCES.md. Downloads missing photos by their git blob SHA.

Per photo (deterministic, no random numbers):
  1. mask = non-black pixels, holes filled, opened, largest component;
  2. blade = opening of the mask by a disc of 0.30 x the largest inscribed radius (removes the thin stalk and tips);
     stalk = the mask part outside the blade that touches it;
  3. leaflet BASE = the blade pixels touching the stalk (junction of stalk and blade, centroid); no stalk -> the end of the
     blade's principal axis that is broader (the base is blunter than the pointed tip);
  4. TIP = the mask pixel farthest from the base; the leaflet frame is (base, unit(tip - base), length |tip - base|);
  5. texture = the photo with the leaf colour bled into the black background (no dark fringe at the mesh edge);
  6. outline grid 128 x 128 = the blade (dilated by one cell, inside the mask), eroded by 1 px so no black edge texel shows.
leaf_lib.json holds, per photo: class, texture file, base / tip (image px / 256, y down), outline mask (packbits, base64).
The generator tomato_aisle.py reads only that json and the PNG textures (numpy only)."""
import base64, hashlib, json, os, sys, urllib.parse, urllib.request
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, "..", "meshes", "leaf_photos"))
CACHE = os.environ.get("LEAF_PHOTO_CACHE", "/tmp/leaf_photo_cache")        # raw downloads (not committed; *.jpg is gitignored)
REPO, COMMIT = "spMohanty/PlantVillage-Dataset", "7f7ecc7e1eaca78107e3affe7cb5abd9427e139a"
CLASSES = {"Early_blight": "Tomato___Early_blight", "Late_blight": "Tomato___Late_blight",
           "Septoria_leaf_spot": "Tomato___Septoria_leaf_spot", "healthy": "Tomato___healthy"}
N_CAND, N_KEEP, GRID = 60, 12, 128


# ---------------------------------------------------------------------------------------------------------- analysis
def _disk(r):
    r = int(round(r)); y, x = np.mgrid[-r:r + 1, -r:r + 1]; return x * x + y * y <= r * r + 0.5


def _largest(mask, ndi):
    lab, n = ndi.label(mask)
    if n == 0: return mask
    sizes = ndi.sum(mask, lab, range(1, n + 1)); return lab == (1 + int(np.argmax(sizes)))


def analyze(rgb):
    """rgb: HxWx3 uint8 photo on black. Returns dict(mask, blade, base, tip, method, ...) in pixel coords (x, y)."""
    from scipy import ndimage as ndi
    im = rgb.astype(float)
    mask = ndi.binary_opening(ndi.binary_fill_holes(im.sum(-1) > 45), iterations=2)
    mask = _largest(mask, ndi)
    dist = ndi.distance_transform_edt(mask); rb = max(2.0, 0.30 * dist.max())
    blade = _largest(ndi.binary_opening(mask, structure=_disk(rb)), ndi)
    by, bx = np.nonzero(blade); bp = np.stack([bx, by], 1).astype(float); c = bp.mean(0)
    # principal axis of the blade. PlantVillage leaves are photographed stalk-down: the base end is the LOWER end of the axis
    # (larger image y); if both ends are at the same height (|dy| < 10 % of the axis) the broader end (outer 20 %) is the base
    w_, V = np.linalg.eigh(np.cov((bp - c).T)); ax = V[:, 1]; lat = np.array([-ax[1], ax[0]])
    t = (bp - c) @ ax; wv = (bp - c) @ lat; lo, hi = t.min(), t.max(); span = hi - lo
    y_lo, y_hi = bp[np.argmin(t)][1], bp[np.argmax(t)][1]
    if abs(y_lo - y_hi) > 0.10 * span: sgn = -1.0 if y_lo > y_hi else 1.0
    else: sgn = -1.0 if np.ptp(wv[(t - lo) < 0.20 * span]) >= np.ptp(wv[(hi - t) < 0.20 * span]) else 1.0
    end_base = bp[np.argmin(t)] if sgn < 0 else bp[np.argmax(t)]
    # stalk = a thin mask part outside the blade that touches it (longest one); its junction with the blade is the base.
    # No stalk: the broader end of the principal axis (the pointed end is the tip).
    rest = mask & ~ndi.binary_dilation(blade, iterations=1); lab, n = ndi.label(rest)
    best_ext, best_j = 0.0, None
    for k in range(1, n + 1):
        comp = lab == k
        if comp.sum() < 10 or dist[comp].max() > 0.6 * rb: continue                   # not thin
        cj = ndi.binary_dilation(comp, iterations=3) & blade
        if not cj.any(): continue
        jy, jx = np.nonzero(cj); j = np.array([jx.mean(), jy.mean()])
        if ((j - c) @ ax) * sgn < 0.15 * span: continue                              # junction not at the base end
        ys, xs = np.nonzero(comp); ext = float(np.hypot(xs - j[0], ys - j[1]).max())
        if ext > best_ext: best_ext, best_j = ext, j
    if best_j is not None and best_ext >= 10.0: base, method, stalk_px = best_j, "stalk", best_ext
    else: base, method, stalk_px = end_base, "axis", 0.0
    base = bp[np.argmin(np.hypot(bp[:, 0] - base[0], bp[:, 1] - base[1]))]             # on the blade outline
    tip = bp[np.argmax(np.hypot(bp[:, 0] - base[0], bp[:, 1] - base[1]))]
    try: solidity = float(blade.sum() / max(1.0, _hull_area(bp)))
    except Exception: solidity = 0.0
    return dict(mask=mask, blade=blade, base=base, tip=tip, method=method, stalk_px=float(stalk_px), solidity=solidity,
                area_frac=float(mask.mean()), blade_frac=float(blade.sum() / mask.sum()), axis_span=float(span),
                border=bool(mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any()))


def _hull_area(p):
    from scipy.spatial import ConvexHull
    return ConvexHull(p).volume                                 # 2-D: volume = area


def quality(a):
    """Ranking score (higher = better) for choosing the 12 photos of a class: a real stalk, one clean blade (no fragments,
    no big notches), large enough, not cut by the image border, tip at the far end."""
    L = float(np.hypot(*(a["tip"] - a["base"])))
    s = 3.0 if a["method"] == "stalk" else 0.0
    s += 1.0 if not a["border"] else 0.0
    s += 3.0 * min(1.0, a["area_frac"] / 0.30)                                   # leaflet fills the photo
    s += 3.0 * min(1.0, max(0.0, (a["blade_frac"] - 0.85) / 0.1))                # no fragments / torn pieces
    s += 3.0 * min(1.0, max(0.0, (a["solidity"] - 0.70) / 0.2))                  # no big notches
    s += 1.0 if L > 0.85 * a["axis_span"] else 0.0                               # tip really at the far end
    d = a["tip"] - a["base"]
    s += 3.0 * min(1.0, max(0.0, (-d[1] / max(L, 1e-9) - 0.5) / 0.35))           # upright: tip above the base (within ~45 deg)
    return s


def mask_diag(a):
    ys, xs = np.nonzero(a["mask"]); return float(np.hypot(np.ptp(xs), np.ptp(ys)))


def bleed(rgb, mask):
    """Replace the background by the colour of the nearest leaf pixel (no black fringe after texture filtering)."""
    from scipy import ndimage as ndi
    _, (ii, jj) = ndi.distance_transform_edt(~mask, return_indices=True)
    return rgb[ii, jj]


def outline_mask(a, n=GRID):
    """n x n boolean outline grid of the blade (dilated by 1 cell, inside the eroded mask)."""
    from scipy import ndimage as ndi
    h = a["mask"].shape[0]; cs = h // n
    m = ndi.binary_erosion(a["mask"], iterations=1) & ndi.binary_dilation(a["blade"], iterations=cs)
    return m.reshape(n, cs, n, cs).mean((1, 3)) > 0.5


def pack_mask(m): return base64.b64encode(np.packbits(m.astype(np.uint8))).decode()


def unpack_mask(s, n=GRID): return np.unpackbits(np.frombuffer(base64.b64decode(s), np.uint8))[: n * n].reshape(n, n).astype(bool)


# ---------------------------------------------------------------------------------------------------------- network
def gh_tree(sha):
    import subprocess
    out = subprocess.run(["gh", "api", f"repos/{REPO}/git/trees/{sha}", "--jq",
                          '.tree[] | select(.type=="blob") | [.path,.sha,.size] | @tsv'], capture_output=True, text=True, timeout=120, check=True).stdout
    return [l.split("\t") for l in out.strip().split("\n")]


def gh_class_dirs():
    import subprocess
    out = subprocess.run(["gh", "api", f"repos/{REPO}/contents/raw/segmented?ref={COMMIT}", "--jq", ".[] | [.name,.sha] | @tsv"],
                         capture_output=True, text=True, timeout=120, check=True).stdout
    return dict(l.split("\t") for l in out.strip().split("\n"))


def blob_sha(data): return hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()


def fetch(cls, name, sha, retries=6):
    path = os.path.join(CACHE, cls, name)
    if os.path.exists(path) and blob_sha(open(path, "rb").read()) == sha: return path
    os.makedirs(os.path.dirname(path), exist_ok=True)
    url = f"https://raw.githubusercontent.com/{REPO}/{COMMIT}/raw/segmented/{CLASSES[cls]}/{urllib.parse.quote(name)}"
    for k in range(retries):
        try:
            data = urllib.request.urlopen(url, timeout=60).read()
            if blob_sha(data) != sha: raise IOError("git blob SHA mismatch")
            open(path, "wb").write(data); return path
        except Exception as e:
            print(f"  retry {k + 1}/{retries} {name}: {e}", file=sys.stderr)
    raise RuntimeError(f"download failed: {url}")


def load_rgb(path):
    from PIL import Image
    return np.asarray(Image.open(path).convert("RGB"))


# ---------------------------------------------------------------------------------------------------------- select / build
def select():
    dirs = gh_class_dirs(); files = {}
    for cls, d in CLASSES.items():
        lst = sorted(gh_tree(dirs[d]), key=lambda r: r[0])
        idx = np.unique(np.linspace(0, len(lst) - 1, N_CAND).round().astype(int))
        scored = []
        for i in idx:
            name, sha, size = lst[i]; a = analyze(load_rgb(fetch(cls, name, sha)))
            scored.append((quality(a), name, sha, int(size), a["method"]))
            print(f"{cls:20s} {name[:44]:44s} q={scored[-1][0]:.2f} {a['method']}")
        top = sorted(sorted(scored, key=lambda r: -r[0])[:N_KEEP], key=lambda r: r[1])
        files[cls] = [dict(name=n, git_blob_sha=s, size=z, method=m, quality=round(q, 3)) for q, n, s, z, m in top]
    os.makedirs(OUT, exist_ok=True)
    json.dump(dict(repo=REPO, commit=COMMIT, source_dir="raw/segmented", classes=CLASSES, candidates_per_class=N_CAND,
                   rule="N_CAND evenly spaced files of the sorted listing; the N_KEEP highest 'quality' (leaf_photo_lib.quality) kept",
                   files=files), open(os.path.join(OUT, "FILES.json"), "w"), indent=1)
    print("wrote FILES.json")


def build():
    from PIL import Image, ImageDraw, ImageFont
    fl = json.load(open(os.path.join(OUT, "FILES.json"))); tex_dir = os.path.join(OUT, "textures"); os.makedirs(tex_dir, exist_ok=True)
    for f_ in os.listdir(tex_dir): os.remove(os.path.join(tex_dir, f_))                 # no stale textures after a removal
    lib, tiles = [], []
    for cls, rows in fl["files"].items():
        for k, r in enumerate(rows):
            rgb = load_rgb(fetch(cls, r["name"], r["git_blob_sha"])); a = analyze(rgb)
            nm = f"{cls}_{k:02d}"
            Image.fromarray(bleed(rgb, a["mask"])).save(os.path.join(tex_dir, nm + ".png"), optimize=True)
            om = outline_mask(a); h = rgb.shape[0]
            lib.append(dict(name=nm, cls=cls, source=r["name"], texture=f"textures/{nm}.png", method=a["method"],
                            base=[round(float(a["base"][0]) / h, 5), round(float(a["base"][1]) / h, 5)],
                            tip=[round(float(a["tip"][0]) / h, 5), round(float(a["tip"][1]) / h, 5)],
                            size_px=h, grid=GRID, mask=pack_mask(om)))
            tiles.append((nm, rgb, a, om))
    json.dump(dict(grid=GRID, photos=lib), open(os.path.join(OUT, "leaf_lib.json"), "w"), separators=(",", ":"))
    contact_sheet(tiles, os.path.join(OUT, "contact_sheet.png"))
    write_sources(fl, lib)
    print(f"{len(lib)} photos; stalk-method {sum(p['method'] == 'stalk' for p in lib)}; outputs in {OUT}")


def contact_sheet(tiles, path, cols=6, s=256):
    from PIL import Image, ImageDraw, ImageFont
    rows = (len(tiles) + cols - 1) // cols
    sheet = Image.new("RGB", (cols * s, rows * (s + 18)), (40, 40, 40)); d = ImageDraw.Draw(sheet)
    try: font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 12)
    except Exception: font = ImageFont.load_default()
    for k, (nm, rgb, a, om) in enumerate(tiles):
        x0, y0 = (k % cols) * s, (k // cols) * (s + 18); t = Image.fromarray(rgb.copy()); td = ImageDraw.Draw(t)
        from scipy import ndimage as ndi
        edge = om.repeat(s // om.shape[0], 0).repeat(s // om.shape[1], 1); edge = edge & ~ndi.binary_erosion(edge)
        arr = np.asarray(t).copy(); arr[edge] = (255, 220, 0); t = Image.fromarray(arr); td = ImageDraw.Draw(t)
        b, p = a["base"], a["tip"]
        td.line([tuple(b), tuple(p)], fill=(80, 160, 255), width=1)
        td.ellipse([b[0] - 5, b[1] - 5, b[0] + 5, b[1] + 5], outline=(255, 0, 0), width=2); td.ellipse([b[0] - 1, b[1] - 1, b[0] + 1, b[1] + 1], fill=(255, 0, 0))
        td.ellipse([p[0] - 3, p[1] - 3, p[0] + 3, p[1] + 3], outline=(80, 160, 255), width=2)
        sheet.paste(t, (x0, y0 + 18)); d.text((x0 + 3, y0 + 2), f"{nm} [{a['method']}]", fill=(255, 255, 255), font=font)
    sheet.save(path, optimize=True)


def write_sources(fl, lib):
    L = ["# Leaf photo library: sources and licence", "",
         "Generated by `scripts/leaf_photo_lib.py build`. Do not edit by hand.", "",
         f"- Source: PlantVillage dataset, https://github.com/{REPO} (pinned commit `{fl['commit']}`), folder `raw/segmented/`",
         "  (leaves cut out on a black background), 12 selected per class, 4 photos with a doubtful leaflet base removed (amendment A1) = 44 photos (10 / 11 / 12 / 11).",
         "- Original data: Hughes DP, Salathe M (2015) and Mohanty SP, Hughes DP, Salathe M (2016), 'Using deep learning for",
         "  image-based plant disease detection', Frontiers in Plant Science 7:1419, doi:10.3389/fpls.2016.01419 (please cite).",
         "", "## Licence finding (checked 2026-12-04)",
         "- The GitHub repository has **no LICENSE file** (GitHub API: `license: null`); its README asks to cite the paper.",
         "- The dataset card of the official Hugging Face mirror (`mohanty/PlantVillage`, and `README_HF.md` in the repository)",
         "  declares **`license: cc-by-sa-3.0`** (Creative Commons Attribution-ShareAlike 3.0).",
         "- Consequence used here: the 44 photos are redistributed (as derived textures: background colour-bled, PNG) with this",
         "  attribution; derived material (textures, meshes) stays under CC BY-SA 3.0. The licence is declared by the mirror, not",
         "  by a file in the GitHub repository; **accepted by the student 2026-12-04 (design amendment A1)**: used under CC BY-SA 3.0.",
         "- Only the colour-bled PNG textures and the outline masks are committed. The original JPEGs (git-ignored `*.jpg`) are",
         "  downloaded on demand by `leaf_photo_lib.py build` and verified against the git blob SHA below.", "",
         "## Processing", "See the header of `scripts/leaf_photo_lib.py`. `contact_sheet.png` shows every photo with the found",
         "leaflet base (red), the tip (blue) and the mesh outline (yellow).", "", "## Exact file list", "",
         "| id | class | PlantVillage file | git blob SHA | base found by |", "|---|---|---|---|---|"]
    by_name = {}
    for cls, rows in fl["files"].items():
        for k, r in enumerate(rows): by_name[f"{cls}_{k:02d}"] = r
    for p in lib:
        r = by_name[p["name"]]
        L.append(f"| {p['name']} | {p['cls']} | `{CLASSES[p['cls']]}/{r['name']}` | `{r['git_blob_sha'][:12]}` | {p['method']} |")
    if fl.get("excluded"):
        L += ["", "## Removed after the contact-sheet check (doubtful leaflet base)", ""] + [f"- `{CLASSES[e['cls']]}/{e['name']}` (blob `{e['git_blob_sha'][:12]}`)" for e in fl["excluded"]]
    open(os.path.join(OUT, "SOURCES.md"), "w").write("\n".join(L) + "\n")


if __name__ == "__main__":
    {"select": select, "build": build}[sys.argv[1] if len(sys.argv) > 1 else "build"]()
