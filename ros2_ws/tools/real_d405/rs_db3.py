"""Read-only reader of RealSense Viewer rosbag2 (.db3) recordings: CDR messages decoded by hand (no code from the recording is run)."""
import sqlite3, struct, sys, os, json
import numpy as np

class R:
    def __init__(s, b): s.b, s.o = b, 4
    def al(s, n): s.o += (-(s.o - 4)) % n
    def u32(s): s.al(4); v = struct.unpack_from("<I", s.b, s.o)[0]; s.o += 4; return v
    def i32(s): s.al(4); v = struct.unpack_from("<i", s.b, s.o)[0]; s.o += 4; return v
    def u8(s): v = s.b[s.o]; s.o += 1; return v
    def str(s): n = s.u32(); v = s.b[s.o:s.o + n - 1].decode(errors="replace"); s.o += n; return v
    def f64s(s, n): s.al(8); v = struct.unpack_from(f"<{n}d", s.b, s.o); s.o += 8 * n; return v

def image(b):
    r = R(b); sec, ns, frame = r.i32(), r.u32(), r.str(); h, w = r.u32(), r.u32(); enc = r.str(); be = r.u8(); step = r.u32(); n = r.u32(); d = r.b[r.o:r.o + n]
    a = np.frombuffer(d, np.uint16 if enc in ("mono16", "16UC1", "z16") else np.uint8)
    return dict(t=sec + ns * 1e-9, frame=frame, enc=enc, h=h, w=w, img=a.reshape(h, w, -1) if a.size == h * w * 3 else a.reshape(h, w))

def caminfo(b):
    r = R(b); sec, ns, frame = r.i32(), r.u32(), r.str(); h, w = r.u32(), r.u32(); model = r.str(); nd = r.u32(); D = r.f64s(nd); K = r.f64s(9)
    return dict(h=h, w=w, model=model, D=D, K=K)

def string(b): return R(b).str()

def open_db(p): return sqlite3.connect(f"file:{p}?mode=ro&immutable=1", uri=True)

def rows(c, topic, limit=None):
    """Messages of one topic in file order until the damaged part (stops quietly there)."""
    tid = c.execute("select id from topics where name=?", (topic,)).fetchone()[0]; out = []
    try:
        for ts, d in c.execute("select timestamp, data from messages where topic_id=? order by id", (tid,)):
            out.append((ts, d))
            if limit and len(out) >= limit: break
    except sqlite3.DatabaseError: pass
    return out

def rows_at(c, topic, idx):
    """{i: (timestamp, data)} of the i-th messages of one topic, in the same file order as rows(), without reading the other messages' data."""
    tid = c.execute("select id from topics where name=?", (topic,)).fetchone()[0]; ids, want, out = [], set(idx), {}
    try:
        for (i,) in c.execute("select id from messages where topic_id=? order by id", (tid,)):
            ids.append(i)
            if want and len(ids) > max(want): break
    except sqlite3.DatabaseError: pass
    for k in sorted(want):
        if 0 <= k < len(ids):
            try: out[k] = c.execute("select timestamp, data from messages where id=?", (ids[k],)).fetchone()
            except sqlite3.DatabaseError: pass
    return out
