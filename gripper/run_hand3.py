"""H6b/H4b: table-following closing as the default strategy for every object.  H6c: + friction / force variants."""
import sys, os, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hand as H

which = sys.argv[1]; t0 = time.time()


def table(recs, keyf):
    agg = {}
    for r in recs:
        a = agg.setdefault(keyf(r), [0, 0]); a[0] += int(r["ok"]); a[1] += 1
    for k in sorted(agg): print("   ", k, f"{agg[k][0]}/{agg[k][1]}")


def fails(recs):
    agg = {}
    for r in recs:
        if not r["ok"]:
            k = r["fail"].split("(")[0].split(":")[0].strip()[:40]; agg[k] = agg.get(k, 0) + 1
    print("    failure reasons:", agg)


if which == "H6b":
    print("== H6b. unknown objects, table-following closing for all (F=60, mu=0.5) ==")
    recs = []
    for seed in range(20):
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                recs.append(H.run_grasp(H.obj_random(seed), nf, pad, 60.0, tag="H6b", mode="table_follow"))
    table(recs, lambda r: (r["nf"], r["pad"])); fails(recs)
    table(recs, lambda r: r["obj"])
if which == "H6c":
    print("== H6c. unknown objects, table-following, variants ==")
    for lbl, kw in (("F=30", dict(F=30.0)), ("F=100", dict(F=100.0)), ("mu=0.8 F=60", dict(F=60.0, mu=0.8)),
                    ("press 250 N/m", dict(F=60.0, press_k=250.0))):
        recs = []
        for seed in range(20):
            for nf in (2, 3, 4):
                for pad in ("fractal", "rigid"):
                    recs.append(H.run_grasp(H.obj_random(seed), nf, pad, tag="H6c", mode="table_follow", **kw))
        print(" variant", lbl); table(recs, lambda r: (r["nf"], r["pad"])); fails(recs)
if which == "H4b":
    print("== H4b. named objects, table-following closing for all, force preset by class ==")
    recs = []
    for name in H.OBJECTS:
        o = H.OBJECTS[name]()
        F = 20.0 if o["cls"] in ("brittle", "soft") else (100.0 if o["mass"] > 0.8 else 60.0)
        for nf in (2, 3, 4):
            for pad in ("fractal", "rigid"):
                r = H.run_grasp(name, nf, pad, F, tag="H4b", mode="table_follow"); recs.append(r)
                if not r["ok"]: H.show(r)
    table(recs, lambda r: (r["nf"], r["pad"])); table(recs, lambda r: r["obj"])
if which == "H6d":
    print("== H6d. unknown objects, hand aligned to the settled object. strategy by height (auto) / always table-follow ==")
    for md in ("auto", "table_follow", "rigid_wrist"):
        recs = []
        for seed in range(20):
            for nf in (2, 3, 4):
                for pad in ("fractal", "rigid"):
                    recs.append(H.run_grasp(H.obj_random(seed), nf, pad, 60.0, tag="H6d_" + md, mode=md))
        print(" strategy", md); table(recs, lambda r: (r["nf"], r["pad"])); fails(recs)
        if md == "auto": table(recs, lambda r: r["obj"])
print("elapsed", round(time.time() - t0, 1), "s")
