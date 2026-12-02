"""extra hand experiments: H8 cycle time + pad reset, H9 socket friction of the half-moons."""
import sys, os, time, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
import hand as H

which = sys.argv[1]; t0 = time.time()


def cycle(nf, reset_torque=0.00135, F=60.0, obj="cylinder_d60", tag="H8", ext=True):
    """close on an object standing on the table -> hold -> open -> pad reset. no lift. returns time breakdown."""
    xml, g = H.build(nf, "fractal", H.OBJECTS[obj]())
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    aF = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "flex"); m.actuator_forcerange[aF] = [0, F]
    J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
    rq = [m.jnt_qposadr[J(r)] for r in g["rock"]]; rd = [m.jnt_dofadr[J(r)] for r in g["rock"]]
    fq = [m.jnt_qposadr[J(j)] for f in g["fj"] for j in f]
    q_open = np.array([H.P["q_open"], 0, 0] * nf)
    for f in g["fj"]: d.qpos[m.jnt_qposadr[J(f[0])]] = H.P["q_open"]      # start at the open pose (as run_grasp does)
    aE = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "ext")
    ob = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")

    def touching():
        n = 0
        for c in range(d.ncon):
            b1, b2 = m.geom_bodyid[d.contact[c].geom1], m.geom_bodyid[d.contact[c].geom2]
            if (b1 == ob) != (b2 == ob) and min(b1, b2) != 0: n += 1
        return n
    dt = m.opt.timestep; phase = "settle"; tp = 0.0; L = g["L0"]; d.ctrl[aF] = L; still = 0; rec = dict(exp="cycle", tag=tag, nf=nf, obj=obj, F=F, reset_torque_mNm=reset_torque * 1e3, extension_tendon=ext)
    for i in range(int(8.0 / dt)):
        t = i * dt
        if phase == "settle" and t > 0.4:
            phase = "close"; tp = t; q_open = d.qpos[fq].copy()        # rest pose under gravity (not the spring reference)
            rec["mcp_rest_deg"] = round(float(np.degrees(q_open[0])), 1)
            if nf == 2:
                b0 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "f0r3_b"); b1 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "f1r3_b")
                c0 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "f0r1_b"); c1 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "f1r1_b")
                rec["opening_distal_mm"] = round(float(abs(d.xpos[b0][1] - d.xpos[b1][1])) * 1e3, 1)
                rec["opening_proximal_mm"] = round(float(abs(d.xpos[c0][1] - d.xpos[c1][1])) * 1e3, 1)
        elif phase == "close":
            L = min(g["Lmax"], L + H.P["v_t"] * dt); d.ctrl[aF] = L
            still = still + 1 if (d.actuator_force[aF] > 0.95 * F and abs(d.ten_velocity[0]) < 0.002) or L >= g["Lmax"] else 0
            if still > 0.08 / dt and t - tp > 0.15:
                rec["t_close_s"] = round(t - tp, 3); rec["tendon_stroke_mm"] = round(float(d.ten_length[0]) * 1e3, 1); phase = "hold"; tp = t
        elif phase == "hold" and t - tp > 0.2:
            rec["rocker_tilt_at_grasp_deg"] = round(float(np.degrees(np.abs(d.qpos[rq]).max())), 1); phase = "open"; tp = t
        elif phase == "open":
            L = max(g["L0"], L - H.P["v_t"] * dt); d.ctrl[aF] = L
            if ext: d.ctrl[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "ext")] = H.P["F_ext"]
            if L <= g["L0"] and (d.qpos[fq] - q_open).max() < 0.05 and touching() == 0 and t - tp > 0.05:
                rec["t_open_s"] = round(t - tp, 3); rec["rocker_tilt_after_open_deg"] = round(float(np.degrees(np.abs(d.qpos[rq]).max())), 1)
                phase = "reset"; tp = t
            elif t - tp > 2.0:
                rec["t_open_s"] = None; rec["fingers_on_object_after_open"] = touching()
                rec["fail"] = "fingers still rest on the object 2 s after the tendon was released"; break
        elif phase == "reset":
            d.qfrc_applied[:] = 0
            if reset_torque > 0:
                th = d.qpos[rq]
                d.qfrc_applied[rd] = -np.sign(th) * reset_torque * (np.abs(th) > math.radians(0.3))
            if "t_reset_s" not in rec and np.abs(d.qpos[rq]).max() < math.radians(2.0): rec["t_reset_s"] = round(t - tp, 3)
            if t - tp > 0.5:
                rec["rocker_tilt_after_reset_deg"] = round(float(np.degrees(np.abs(d.qpos[rq]).max())), 1); break
        mujoco.mj_step(m, d)
    ok = rec.get("rocker_tilt_after_reset_deg", 99) < 3.0 and rec.get("t_open_s") is not None
    rec["ok"] = bool(ok)
    if not ok and "fail" not in rec: rec["fail"] = f"pads not back to neutral (max tilt {rec.get('rocker_tilt_after_reset_deg')} deg)"
    if ok: rec["t_cycle_s"] = round(rec["t_close_s"] + rec["t_open_s"] + rec.get("t_reset_s", 0.5), 3)
    H.log(rec); return rec


if which == "H8":
    print("== H8. one open-close cycle and pad reset (cord 3 N -> 1.35 mNm per half-moon, from Part A) ==")
    for nf in (2, 3, 4):
        for obj in ("cylinder_d60", "box_50", "sphere_d50"):
            for rt, ext in ((0.00135, False), (0.0, True), (0.00135, True)):
                r = cycle(nf, rt, obj=obj, ext=ext)
                print({k: v for k, v in r.items() if k not in ("exp", "tag")})
if which == "H9":
    print("== H9. sliding friction of the half-moons in their sockets (mu_s) ==")
    cases = [("egg", 20.0, "rigid_wrist"), ("sponge", 20.0, "rigid_wrist"), ("wedge_taper", 60.0, "rigid_wrist"),
             ("cylinder_d60", 60.0, "rigid_wrist"), ("battery_AA", 60.0, "table_follow"), ("cable_harness_d8", 60.0, "table_follow")]
    for mu_s in (0.0, 0.1, 0.2, 0.3, 0.5):
        nok = 0; tilt = []; ncon = []
        for name, F, md in cases:
            for nf in (2, 3, 4):
                r = H.run_grasp(name, nf, "fractal", F, tag="H9", mode=md, mu_s=mu_s)
                nok += int(r["ok"]); tilt.append(r["rocker_max_deg"]); ncon.append(r["n_contacts_hold"])
                if not r["ok"]: H.show(r)
        print(f"mu_s={mu_s}: success {nok}/18, mean max half-moon tilt {np.mean(tilt):.1f} deg, mean contacts at hold {np.mean(ncon):.1f}")
print("elapsed", round(time.time() - t0, 1), "s")
