import csv, glob, os, subprocess, tkinter as tk
base = "/home/admin1/Documents/Drive Simulator Environment Installation"
bins = sorted(glob.glob(base + "/sim_build/**/*.x86_64", recursive=True), key=os.path.getmtime, reverse=True)
if bins: subprocess.Popen([bins[0], "-screen-fullscreen", "0", "-screen-width", "860", "-screen-height", "484", "-screen-quality", "Fastest"])
wps = [(float(r[0]), float(r[1])) for r in list(csv.reader(open(base + "/03_path_smoothing/planned_track4_path.csv")))[1:] if len(r) >= 2]
xs, ys = [p[0] for p in wps], [p[1] for p in wps]
sc = 360.0 / max(max(xs)-min(xs), max(ys)-min(ys), 1e-3)
root = tk.Tk(); root.title("Track 4 — Green Path Plan"); root.geometry("440x460+900+40"); root.configure(bg="#0f172a"); root.attributes("-topmost", True)
tk.Label(root, text="TRACK 4 — PLANNED PATH (GREEN LINE)", fg="#4ade80", bg="#0f172a", font=("DejaVu Sans", 11, "bold")).pack(pady=6)
cv = tk.Canvas(root, width=420, height=420, bg="#1e293b", highlightthickness=0); cv.pack()
pts = [c for x, y in wps for c in (30 + (x - min(xs))*sc, 390 - (y - min(ys))*sc)]
pts += pts[:2]
cv.create_line(*pts, fill="#475569", width=26, smooth=True)
cv.create_line(*pts, fill="#00e640", width=3, smooth=True)
root.mainloop()
