import sys, json, re, os; sys.path.insert(0, "tools/tomato_aisle"); import cut_test as C
src, dst = sys.argv[1], sys.argv[2]; x = open(src).read()
# the wrist's collision box: no contact with plants (diagnostic only)
x2, n = re.subn(r'(<geom name="[^"]*"[^>]*?)contype="1" conaffinity="1"([^>]*?)/>', lambda m: m.group(0) if 'wrist' not in m.group(0) else m.group(1) + 'contype="0" conaffinity="0"' + m.group(2) + "/>", x)
open(dst, "w").write(x2); [os.path.exists(src[:-4] + e) and open(dst[:-4] + e, "w").write(open(src[:-4] + e).read()) for e in (".aisle.json", ".urdf", ".linkage.json")]
print("changed geoms:", sum(1 for a, b in zip(x.splitlines(), x2.splitlines()) if a != b))
ok = 0
for a in (1, 2, 3):
    r = C.test_area(dst, a); ok += sum(t["pass"] for t in r["targets"]); print("area", a, [(t["id"], t["pass"], t["tcp_error_mm_cut"][-1] if t["tcp_error_mm_cut"] else None) for t in r["targets"]], flush=True)
print("cut without wrist contact:", ok, "of 12")
