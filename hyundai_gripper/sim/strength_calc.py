"""Hand calcs using MuJoCo pin loads (40 N grip on 1.2 kg object). Units: N, mm, MPa."""
import json, math, os
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
mat = {"PLA": dict(E=3500, sigma=50, eps_fat=0.010), "PETG": dict(E=2000, sigma=45, eps_fat=0.015)}
# worst-case loads per level from sim (a single child can carry the parent's whole share)
loads = {"L1": 40.5, "L2": 23.1, "L3": 22.2}
W = 20.0  # pad width (mm) along pivot axis
r = {}
# 1) printed pin in a clevis, load spread along pin: M = F*W/8 ; sigma = 32M/(pi d^3)
pins = []
for lv, F in loads.items():
    for d in (2.0, 3.0, 4.0):
        M = F * W / 8
        s = 32 * M / (math.pi * d ** 3)
        pins.append(dict(level=lv, F=F, d=d, sigma=round(s, 1), SF_PLA=round(50 / s, 2)))
r["pin_bending"] = pins
# 2) arc-slide (no pin): bearing pressure on projected arc = F / (span * W)
spans = {"L1": 40, "L2": 20, "L3": 10}
r["arc_bearing"] = [dict(level=lv, F=F, span=spans[lv], p=round(F / (spans[lv] * W), 3),
                         SF_PLA=round(50 / (F / (spans[lv] * W)), 0)) for lv, F in loads.items()]
# 3) retaining lip / neck of the semicircle in shear from tangential (friction) load mu*N, worst tip N=11 N
r["lip_shear"] = dict(Ft=0.4 * 11.1, area_mm2=1.2 * W, tau=round(0.4 * 11.1 / (1.2 * W), 2))
# 4) reset flexure: k = E b h^3 / (12 L) ; strain at max rotation eps = h*theta/(2L)
k_target = 50.0  # N*mm/rad (=0.05 N*m/rad from sim: residual ~3 deg, grasp cost <3%)
flex = []
for m, p in mat.items():
    for L in (8.0, 12.0):
        b = 5.0
        h = (12 * L * k_target / (p["E"] * b)) ** (1 / 3)
        for th_deg in (20, 12):
            eps = h * math.radians(th_deg) / (2 * L)
            flex.append(dict(material=m, L=L, b=b, h=round(h, 2), range_deg=th_deg, strain_pct=round(eps * 100, 2),
                             fatigue_ok=eps <= p["eps_fat"]))
r["flexure"] = flex
json.dump(r, open(os.path.join(OUT, "strength.json"), "w"), indent=1)
for k, v in r.items():
    print(k); [print("  ", x) for x in (v if isinstance(v, list) else [v])]
