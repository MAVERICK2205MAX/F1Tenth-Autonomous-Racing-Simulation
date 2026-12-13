import csv, glob, os
import numpy as np

base_dir = "/home/admin1/Documents/Drive Simulator Environment Installation"
yp = os.path.join(base_dir, "01_mapping/maps/track4_map.yaml")
if not os.path.isfile(yp):
    yp = sorted(glob.glob(os.path.join(base_dir, "01_mapping/**/*.yaml"), recursive=True))[0]

meta = {"resolution": 0.05, "origin": [0.0, 0.0, 0.0], "negate": 0}
with open(yp) as f:
    for line in f:
        s = line.strip()
        if ":" in s and not s.startswith("#"):
            k, v = [x.strip() for x in s.split(":", 1)]
            if k == "image": meta["image"] = v.strip("\"'")
            elif k == "resolution": meta["resolution"] = float(v)
            elif k == "negate": meta["negate"] = int(v)
            elif k == "origin": meta["origin"] = [float(x) for x in v.strip("[]").split(",")]

with open(os.path.join(os.path.dirname(yp), meta["image"]), "rb") as f:
    magic = f.readline().strip(); toks = []
    while len(toks) < 3:
        ln = f.readline().split(b"#", 1)[0].strip()
        if ln: toks.extend(ln.split())
    w, h = int(toks[0]), int(toks[1])
    img = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape((h, w)) if magic == b"P5" else np.array([int(x) for x in f.read().split()][:w * h], dtype=np.uint8).reshape((h, w))

res, ox, oy = meta["resolution"], meta["origin"][0], meta["origin"][1]
free_raw = (img > 215) if meta["negate"] == 0 else (img < 40)

def get_components(mask):
    vis = np.zeros_like(mask, dtype=bool); comps = []
    for y in range(h):
        for x in range(w):
            if mask[y, x] and not vis[y, x]:
                st = [(y, x)]; vis[y, x] = True; comp = []
                while st:
                    cy, cx = st.pop(); comp.append((cy, cx))
                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            ny, nx = cy + dy, cx + dx
                            if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not vis[ny, nx]:
                                vis[ny, nx] = True; st.append((ny, nx))
                comps.append(comp)
    comps.sort(key=len, reverse=True)
    return comps

def mask_from_comp(comp):
    out = np.zeros((h, w), dtype=bool)
    for y, x in comp: out[y, x] = True
    return out

def edt(mask):
    d = np.where(mask, 1e6, 0.0).astype(np.float32)
    for y in range(1, h):
        for x in range(1, w - 1):
            if d[y, x] > 0: d[y, x] = min(d[y, x], d[y-1, x]+1, d[y, x-1]+1, d[y-1, x-1]+1.414, d[y-1, x+1]+1.414)
    for y in range(h - 2, -1, -1):
        for x in range(w - 2, 0, -1):
            if d[y, x] > 0: d[y, x] = min(d[y, x], d[y+1, x]+1, d[y, x+1]+1, d[y+1, x+1]+1.414, d[y+1, x-1]+1.414)
    return d * res

free = mask_from_comp(get_components(free_raw)[0])

# Identify central track island (largest non-free region not touching image borders)
non_free_comps = get_components(~free)
island_comp = None
for c in non_free_comps:
    if not any(y == 0 or y == h - 1 or x == 0 or x == w - 1 for y, x in c):
        island_comp = c
        break
island = mask_from_comp(island_comp)
outer = (~free) & (~island)

d_island = edt(~island)
d_outer = edt(~outer)

def thin_skeleton(binary):
    sk = binary.astype(np.uint8).copy()
    while True:
        chg = False
        for step in (0, 1):
            rm = []
            for y in range(1, h - 1):
                for x in range(1, w - 1):
                    if sk[y, x] != 1: continue
                    p2,p3,p4,p5,p6,p7,p8,p9 = sk[y-1,x],sk[y-1,x+1],sk[y,x+1],sk[y+1,x+1],sk[y+1,x],sk[y+1,x-1],sk[y,x-1],sk[y-1,x-1]
                    b = p2+p3+p4+p5+p6+p7+p8+p9
                    if b < 2 or b > 6: continue
                    seq = [p2,p3,p4,p5,p6,p7,p8,p9,p2]
                    if sum(1 for k in range(8) if seq[k]==0 and seq[k+1]==1) != 1: continue
                    if (step==0 and p2*p4*p6==0 and p4*p6*p8==0) or (step==1 and p2*p4*p8==0 and p2*p6*p8==0): rm.append((y, x))
            if rm:
                chg = True
                for y, x in rm: sk[y, x] = 0
        if not chg: break
    return sk > 0

best_smooth = None
best_len = 0.0
for max_isl_d in (1.05, 1.20, 1.35, 9.99):
    ring_comps = get_components(free & (d_outer >= 0.18) & (d_island >= 0.18) & (d_island <= max_isl_d))
    if not ring_comps: continue
    skel = thin_skeleton(mask_from_comp(ring_comps[0]))
    pts = set(zip(*np.where(skel)))
    while True:
        sp = [p for p in pts if sum(1 for dy in (-1,0,1) for dx in (-1,0,1) if (dy or dx) and (p[0]+dy, p[1]+dx) in pts) <= 1]
        if not sp: break
        for p in sp: pts.remove(p)
    if len(pts) < 60: continue
    curr = min(pts); ordered = [curr]; vis = {curr}
    while True:
        nb = [(curr[0]+dy, curr[1]+dx) for dy in (-1,0,1) for dx in (-1,0,1) if (dy or dx) and (curr[0]+dy, curr[1]+dx) in pts and (curr[0]+dy, curr[1]+dx) not in vis]
        if not nb: break
        nb.sort(key=lambda p: abs(p[0]-curr[0]) + abs(p[1]-curr[1]))
        curr = nb[0]; ordered.append(curr); vis.add(curr)
    if len(ordered) < 60: continue
    xy = np.array([(ox + (px+0.5)*res, oy + ((h-1-py)+0.5)*res) for py, px in ordered], dtype=np.float64)
    for _ in range(8): xy = 0.25*np.roll(xy, 1, 0) + 0.50*xy + 0.25*np.roll(xy, -1, 0)
    cl = np.vstack([xy, xy[0]])
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(cl[:,0]), np.diff(cl[:,1])))])
    if cum[-1] > 20.0:
        s_new = np.linspace(0.0, cum[-1], max(120, int(round(cum[-1] / 0.10))), endpoint=False)
        best_smooth = np.column_stack([np.interp(s_new, cum, cl[:,0]), np.interp(s_new, cum, cl[:,1])])
        best_len = float(cum[-1])
        break

out_csv = os.path.join(base_dir, "03_path_smoothing/planned_track4_path.csv")
with open(out_csv, "w", newline="") as f:
    wr = csv.writer(f); wr.writerow(["x_m", "y_m"])
    for wx, wy in best_smooth: wr.writerow([f"{wx:.4f}", f"{wy:.4f}"])
print(f"FULL-LOOP PATH PLANNER OK: {len(best_smooth)} waypoints | Perimeter={best_len:.2f}m", flush=True)
