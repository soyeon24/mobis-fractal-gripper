import re, sys
rows = {}
for l in open("results/out_F1_v4b.txt", encoding="utf-8", errors="ignore"):
    mm = re.match(r"(\S+)\s+nf=(\d) (\w+)\s+F=\s*([\d.]+).*close=([\d.]+).*peak=([\d.]+) ncon=(\d+) rock=([\d.]+) ok=(\w+)", l)
    if mm:
        o, nf, pad, F, cl, pk, nc, rk, ok = mm.groups(); rows[(o, nf, pad)] = (F, cl, pk, nc, rk, ok)
objs = []
for k in rows:
    if k[0] not in objs: objs.append(k[0])
print("object | F | " + " | ".join(f"{nf}F frac / rigid" for nf in "234"))
for o in objs:
    cells = []
    for nf in "234":
        a, b = rows[(o, nf, "fractal")], rows[(o, nf, "rigid")]
        cells.append(f"{'O' if a[5]=='True' else 'X'} {a[2]}N c{a[3]} t{a[4]} / {'O' if b[5]=='True' else 'X'} {b[2]}N c{b[3]}")
    print(o, "|", rows[(o, "2", "fractal")][0], "|", " | ".join(cells))
import numpy as np
for pad in ("fractal", "rigid"):
    ok = [(float(v[2]), int(v[3])) for k, v in rows.items() if k[2] == pad and v[5] == "True"]
    print(pad, "successful grasps:", len(ok), "mean peak N", round(np.mean([x[0] for x in ok]), 2), "mean contacts", round(np.mean([x[1] for x in ok]), 1))
both = [(float(rows[(o, nf, 'fractal')][2]), float(rows[(o, nf, 'rigid')][2]), int(rows[(o, nf, 'fractal')][3]), int(rows[(o, nf, 'rigid')][3])) for o in objs for nf in "234" if rows[(o, nf, 'fractal')][5] == "True" and rows[(o, nf, 'rigid')][5] == "True"]
b = np.array(both); print("cases where both succeed:", len(b), "peak fractal/rigid", b[:, 0].mean().round(2), b[:, 1].mean().round(2), "contacts", b[:, 2].mean().round(1), b[:, 3].mean().round(1))
