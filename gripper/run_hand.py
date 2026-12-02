import sys, os, time, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hand as H
which = sys.argv[1]
t0 = time.time()
def table(recs, keyf):
    agg = {}
    for r in recs:
        k = keyf(r); a = agg.setdefault(k, [0, 0]); a[0] += int(r["ok"]); a[1] += 1
    for k in sorted(agg): print("   ", k, f"{agg[k][0]}/{agg[k][1]}")
if which == "H1":
    print("== H1. every object, same setting (F=40 N, rigid wrist), 2/3/4 fingers, fractal vs rigid pads ==")
    recs = []
    for name in H.OBJECTS:
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                r = H.run_grasp(name, nf, pad, 40.0, tag="H1"); H.show(r); recs.append(r)
    table(recs, lambda r: (r["nf"], r["pad"])); table(recs, lambda r: r["obj"])
if which == "H2":
    print("== H2. small/flat objects with a compliant wrist (fingertips slide along the table) ==")
    for name in ("battery_AA", "cable_harness_d8", "sponge", "egg"):
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                for F in (15.0, 40.0):
                    H.show(H.run_grasp(name, nf, pad, F, tag="H2", mode="table_follow"))
if which == "H1b":
    print("== H1b. the H1 failures again with more tendon force ==")
    for name, nfs in (("cylinder_d60", (4,)), ("box_50", (3, 4)), ("wedge_taper", (2, 3, 4)), ("screw_tub_1.2kg", (2, 3, 4))):
        for nf in nfs:
            for F in (70.0, 100.0):
                for pad in ("fractal", "rigid"):
                    H.show(H.run_grasp(name, nf, pad, F, tag="H1b", snap_close=os.path.join(H.FIGS, f"dbg_{name}_{nf}_{pad}_{int(F)}.png")))
if which == "H3":
    print("== H3. whole set again after fixes (palm collision, 2:1:1 force split for 3 fingers), F=60 N ==")
    recs = []
    for name in H.OBJECTS:
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                rr = H.run_grasp(name, nf, pad, 60.0, tag="H3"); H.show(rr); recs.append(rr)
    table(recs, lambda r: (r["nf"], r["pad"])); table(recs, lambda r: r["obj"])
if which == "H2b":
    print("== H2b. table-following with a softer, longer-stroke wrist (k=100 N/m, 40 mm) ==")
    for name in ("battery_AA", "cable_harness_d8"):
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                for F in (20.0, 40.0):
                    H.show(H.run_grasp(name, nf, pad, F, tag="H2b", mode="table_follow",
                                       snap_close=os.path.join(H.FIGS, f"dbg_tf_{name}_{nf}_{pad}_{int(F)}.png")))
if which == "H2c":
    print("== H2c. 3-finger: thumb return spring x2 so both sides close in sync ==")
    for name in ("battery_AA", "cable_harness_d8", "box_50", "sphere_d50"):
        for pad in ("fractal", "rigid"):
            for F in (20.0, 40.0, 60.0):
                md = "table_follow" if name in ("battery_AA", "cable_harness_d8") else "rigid_wrist"
                H.show(H.run_grasp(name, 3, pad, F, tag="H2c", mode=md))
SMALL = ("battery_AA", "cable_harness_d8")
def preset(name):
    o = H.OBJECTS[name]()
    F = 20.0 if o["cls"] in ("brittle", "soft") else (100.0 if o["mass"] > 0.8 else 60.0)
    return F, ("table_follow" if name in SMALL else "rigid_wrist")
if which == "H4":
    print("== H4. consolidated benchmark: radial 3-finger layout, force preset by class, table-follow for flat objects ==")
    recs = []
    for name in H.OBJECTS:
        F, md = preset(name)
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                rr = H.run_grasp(name, nf, pad, F, tag="H4", mode=md); H.show(rr); recs.append(rr)
    table(recs, lambda r: (r["nf"], r["pad"])); table(recs, lambda r: r["obj"])
if which == "H5":
    print("== H5. maximum payload (bisection on mass, F=100 N). tub d75 and cylinder d60 ==")
    for oname, mk in (("tub_d75", lambda mass: H.obj_cyl(0.0375, 0.07, mass, "tub_d75")), ("cyl_d60", lambda mass: H.obj_cyl(0.03, 0.08, mass, "cyl_d60"))):
        for mu in (0.5, 0.8, 1.0):
            for nf in (2, 3, 4):
                for pad in ("fractal", "rigid"):
                    lo, hi = 0.0, 4.0
                    if not H.run_grasp(mk(0.1), nf, pad, 100.0, mu=mu, tag="H5")["ok"]: hi = 0.1
                    else:
                        lo = 0.1
                        for _ in range(6):
                            mid = (lo + hi) / 2
                            if H.run_grasp(mk(mid), nf, pad, 100.0, mu=mu, tag="H5")["ok"]: lo = mid
                            else: hi = mid
                    print(f"{oname} mu={mu} nf={nf} {pad:7s} max payload ~ {lo:.2f} kg")
                    H.log(dict(exp="payload", tag="H5", obj=oname, mu=mu, nf=nf, pad=pad, F=100.0, max_payload_kg=round(lo, 2)))
if which == "H6":
    print("== H6. unknown objects: 20 random convex shapes (50-300 g), F=60 N ==")
    recs = []
    for seed in range(20):
        o = H.obj_random(seed)
        md = "table_follow" if o["z0"] < 0.024 else "rigid_wrist"
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                rr = H.run_grasp(H.obj_random(seed), nf, pad, 60.0, tag="H6", mode=md); recs.append(rr)
                if not rr["ok"]: H.show(rr)
    table(recs, lambda r: (r["nf"], r["pad"]))
if which == "H7":
    print("== H7. minimum tendon force that still passes lift+shake (bisection 2..100 N), and peak contact force there ==")
    for name in ("egg", "glass_bulb_d60", "sphere_d50", "cylinder_d60", "box_50", "sponge"):
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                lo, hi = 2.0, 100.0; best = None
                rr = H.run_grasp(name, nf, pad, hi, tag="H7")
                if not rr["ok"] and "crushed" not in rr.get("fail", ""):
                    print(f"{name:16s} nf={nf} {pad:7s} fails even at 100 N: {rr.get('fail')}"); continue
                for _ in range(6):
                    mid = (lo + hi) / 2
                    rr = H.run_grasp(name, nf, pad, mid, tag="H7")
                    okk = rr["ok"] or "crushed" in rr.get("fail", "")
                    if okk: hi = mid; best = rr
                    else: lo = mid
                pk = best["peak_contact_N"] if best else None
                print(f"{name:16s} nf={nf} {pad:7s} F_min ~ {hi:5.1f} N  peak contact at F_min = {pk} N")
                H.log(dict(exp="minforce", tag="H7", obj=name, nf=nf, pad=pad, F_min=round(hi, 1), peak_contact_N=pk))
print("elapsed", round(time.time() - t0, 1), "s")
