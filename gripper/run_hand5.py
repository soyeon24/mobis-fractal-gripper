import sys, os, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hand as H
t0 = time.time()
print("== H6e. unknown objects, aligned, table-follow, higher lip friction ==")
for mu in (0.8, 1.0):
    agg = {}
    for seed in range(20):
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                r = H.run_grasp(H.obj_random(seed), nf, pad, 60.0, mu=mu, tag="H6e", mode="table_follow")
                a = agg.setdefault((nf, pad), [0, 0]); a[0] += int(r["ok"]); a[1] += 1
    print(" mu =", mu, {k: f"{v[0]}/{v[1]}" for k, v in sorted(agg.items())}, "total", sum(v[0] for v in agg.values()), "/ 120")
print("elapsed", round(time.time() - t0, 1), "s")
