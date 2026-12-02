import sys, os, math, time
sys.path.insert(0, os.getcwd())
import hand as H
t0 = time.time()
def setup(D, q_open, k):
    H.P["D"] = D; H.P["q_open"] = q_open; H.P["k"] = k
    H.P["rng"] = ((q_open - 0.2, 1.57), H.P["rng"][1], H.P["rng"][2])
for D, q0, k in ((0.070, -0.6, (0.04, 0.15, 0.25)), (0.070, -0.6, (0.04, 0.08, 0.12)), (0.080, -0.5, (0.04, 0.10, 0.16))):
    setup(D, q0, k); print(f"--- palm D={D*1e3:.0f} mm, MCP rest {math.degrees(q0):.0f} deg, k={k}")
    for F in (30.0, 60.0):
        for yaw in (0, 20, 40):
            for pad in ("fractal", "rigid"):
                o = H.obj_box(0.05, 0.05, 0.08, 0.25, f"box50_yaw{yaw}", yaw=math.radians(yaw))
                r = H.run_grasp(o, 2, pad, F, tag=f"N1_D{D}_k{k}")
                print(f"  box yaw={yaw:2d} F={F:.0f} {pad:7s} ok={r['ok']!s:5} tilt={r['rocker_max_deg']:5.1f} ncon={r['n_contacts_hold']:2d} peak={r['peak_contact_N']:5.2f} turned={r.get('obj_rot_deg')} {r.get('fail','')[:40]}")
        for pad in ("fractal", "rigid"):
            r = H.run_grasp("cylinder_d60", 2, pad, F, tag=f"N1_D{D}_k{k}")
            print(f"  cylinder     F={F:.0f} {pad:7s} ok={r['ok']!s:5} tilt={r['rocker_max_deg']:5.1f} ncon={r['n_contacts_hold']:2d} peak={r['peak_contact_N']:5.2f} {r.get('fail','')[:40]}")
print("elapsed", round(time.time() - t0, 1))
