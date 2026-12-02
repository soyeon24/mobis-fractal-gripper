"""H10: design iteration against ejection. sweep tendon moment arms (MCP, PIP, DIP) and distal joint range."""
import sys, os, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hand as H

which = sys.argv[1] if len(sys.argv) > 1 else ""; t0 = time.time()
SMALL = ("battery_AA", "cable_harness_d8")


def preset(name):
    o = H.OBJECTS[name]()
    F = 20.0 if o["cls"] in ("brittle", "soft") else (100.0 if o["mass"] > 0.8 else 60.0)
    return F, ("table_follow" if name in SMALL else "rigid_wrist")


def bench(tag, nfs=(2, 3), pads=("fractal",), seeds=range(20), verbose=False):
    named = []; rnd = []
    for name in H.OBJECTS:
        F, md = preset(name)
        for nf in nfs:
            for pad in pads:
                r = H.run_grasp(name, nf, pad, F, tag=tag, mode=md); named.append(r)
                if verbose and not r["ok"]: H.show(r)
    for seed in seeds:
        for nf in nfs:
            for pad in pads:
                rnd.append(H.run_grasp(H.obj_random(seed), nf, pad, 60.0, tag=tag, mode="table_follow"))
    return named, rnd


def cnt(recs, f=lambda r: True):
    s = [r for r in recs if f(r)]
    return f"{sum(r['ok'] for r in s)}/{len(s)}"


if which == "H10":
    print("== H10. tendon moment arms (MCP,PIP,DIP mm) / DIP limit vs ejection.  fractal pads, 2 and 3 fingers ==")
    base_rng = H.P["rng"]
    for arms, dip in (((12, 9, 6), 80), ((12, 6, 3), 80), ((12, 5, 2), 80), ((14, 5, 2), 80), ((12, 6, 3), 45), ((12, 4, 1.5), 45), ((14, 7, 2.5), 60)):
        H.P["r_arm"] = tuple(a / 1000 for a in arms)
        H.P["rng"] = (base_rng[0], base_rng[1], (0.0, dip * 3.14159 / 180))
        named, rnd = bench(f"H10_{arms}_{dip}")
        fails = sorted({r["obj"] for r in named if not r["ok"]})
        print(f"arms={arms} DIPmax={dip}: named {cnt(named)} (2F {cnt(named, lambda r: r['nf']==2)}, 3F {cnt(named, lambda r: r['nf']==3)})  "
              f"unknown {cnt(rnd)} (2F {cnt(rnd, lambda r: r['nf']==2)}, 3F {cnt(rnd, lambda r: r['nf']==3)})  named fails: {fails}")
        H.log(dict(exp="design_iter", tag="H10", r_arm_mm=arms, dip_max_deg=dip, named=cnt(named), unknown=cnt(rnd)))
if which == "T1":
    print("== T1. left-right half-moons. return-spring ratio (finger stays straight until the pads touch?) ==")
    for k in ((0.04, 0.06, 0.08), (0.04, 0.15, 0.25), (0.04, 0.25, 0.40), (0.03, 0.40, 0.60)):
        H.P["k"] = k
        named, _ = bench(f"T1_{k}", seeds=())
        import numpy as np
        tilt = np.mean([r.get("rocker_max_deg", 0) for r in named])
        fails = sorted({r["obj"] + "/" + str(r["nf"]) for r in named if not r["ok"]})
        print(f"k={k}: named {cnt(named)} (2F {cnt(named, lambda r: r['nf']==2)}, 3F {cnt(named, lambda r: r['nf']==3)}) mean half-moon tilt {tilt:.1f} deg  fails: {fails}")
if which: print("elapsed", round(time.time() - t0, 1), "s")
