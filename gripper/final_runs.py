"""Final experiment set for the left-right half-moon hand (v3).  usage: python -I final_runs.py F1|F2|F3|F5|F6"""
import sys, os, time, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import hand as H

which = sys.argv[1]; t0 = time.time()
SMALL = ("battery_AA", "cable_harness_d8")


def preset(name):
    o = H.OBJECTS[name]()
    F = 20.0 if o["cls"] in ("brittle", "soft") else (100.0 if o["mass"] > 0.8 else 60.0)
    return F, ("table_follow" if name in SMALL else "rigid_wrist")


def table(recs, keyf):
    agg = {}
    for r in recs:
        a = agg.setdefault(keyf(r), [0, 0]); a[0] += int(r["ok"]); a[1] += 1
    for k in sorted(agg): print("   ", k, f"{agg[k][0]}/{agg[k][1]}")


def reasons(recs):
    agg = {}
    for r in recs:
        if not r["ok"]:
            k = r["fail"].split("(")[0].split(":")[0].strip()[:34]; agg[k] = agg.get(k, 0) + 1
    print("    failure reasons:", agg)


if which == "F1":
    print("== F1. named objects (final design v3), force preset by class ==")
    recs = []
    for name in H.OBJECTS:
        F, md = preset(name)
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                r = H.run_grasp(name, nf, pad, F, tag="F1", mode=md); recs.append(r); H.show(r)
    table(recs, lambda r: (r["nf"], r["pad"])); table(recs, lambda r: r["obj"]); reasons(recs)
if which == "F2":
    print("== F2. 20 unknown objects, hand aligned to object, strategy by height ==")
    for mu in (0.5, 0.8):
        recs = []
        for seed in range(20):
            for nf in (2, 3, 4):
                for pad in ("fractal", "rigid"):
                    recs.append(H.run_grasp(H.obj_random(seed), nf, pad, 60.0, mu=mu, tag=f"F2_mu{mu}", mode="auto"))
        print(" lip friction mu =", mu, " total", sum(r["ok"] for r in recs), "/", len(recs)); table(recs, lambda r: (r["nf"], r["pad"])); reasons(recs)
if which == "F3":
    print("== F3. maximum payload (bisection, F=100 N) ==")
    for oname, mk in (("cyl_d60", lambda mass: H.obj_cyl(0.03, 0.08, mass, "cyl_d60")), ("tub_d75", lambda mass: H.obj_cyl(0.0375, 0.07, mass, "tub_d75"))):
        for mu in (0.5, 0.8):
            for nf in (2, 3, 4):
                for pad in ("fractal", "rigid"):
                    lo, hi = 0.0, 4.0
                    if not H.run_grasp(mk(0.1), nf, pad, 100.0, mu=mu, tag="F3")["ok"]: hi = 0.1
                    else:
                        lo = 0.1
                        for _ in range(6):
                            mid = (lo + hi) / 2
                            if H.run_grasp(mk(mid), nf, pad, 100.0, mu=mu, tag="F3")["ok"]: lo = mid
                            else: hi = mid
                    print(f"{oname} mu={mu} nf={nf} {pad:7s} max payload ~ {lo:.2f} kg")
                    H.log(dict(exp="payload", tag="F3", obj=oname, mu=mu, nf=nf, pad=pad, F=100.0, max_payload_kg=round(lo, 2)))
if which == "F5":
    print("== F5. left-right adaptation: box turned about the vertical axis / cylinder off the hand centre line (2 fingers) ==")
    for F in (20.0, 40.0, 60.0):
        for yaw in (0, 10, 20, 30, 40):
            for pad in ("fractal", "rigid"):
                o = H.obj_box(0.05, 0.05, 0.08, 0.25, f"box50_yaw{yaw}", yaw=math.radians(yaw))
                r = H.run_grasp(o, 2, pad, F, tag="F5"); H.show(r)
                print(f"      object turned by the grasp: {r.get('obj_rot_deg')} deg")
    for F in (20.0, 40.0):
        for off in (0, 6, 12):
            for pad in ("fractal", "rigid"):
                o = H.obj_cyl(0.03, 0.08, 0.3, f"cyl60_off{off}")
                o["xml"] = o["xml"].replace('pos="0 0 ', f'pos="{off/1000} 0 ', 1)
                r = H.run_grasp(o, 2, pad, F, tag="F5"); H.show(r)
if which == "F6":
    print("== F6. socket friction of the half-moons (mu_s) on the turned box, 2 fingers, F=60 ==")
    for mu_s in (0.0, 0.1, 0.2, 0.3, 0.5):
        for yaw in (10, 20, 30):
            o = H.obj_box(0.05, 0.05, 0.08, 0.25, f"box50_yaw{yaw}", yaw=math.radians(yaw))
            r = H.run_grasp(o, 2, "fractal", 60.0, tag="F6", mu_s=mu_s)
            print(f"mu_s={mu_s} yaw={yaw}: ok={r['ok']} tilt={r['rocker_max_deg']} ncon={r['n_contacts_hold']} peak={r['peak_contact_N']} obj_rot={r.get('obj_rot_deg')} {r.get('fail','')}")
print("elapsed", round(time.time() - t0, 1), "s")
