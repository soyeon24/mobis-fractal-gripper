"""maximum opening of the 2-finger hand (v4b): gap between the inner faces (pad lips) of the two fingers, no object."""
import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
import hand as H
xml, g = H.build(2, "fractal", H.OBJECTS["cylinder_d60"]())
m = mujoco.MjModel.from_xml_string(xml)
J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
A = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
caps = [gi for gi in range(m.ngeom) if m.geom_type[gi] == mujoco.mjtGeom.mjGEOM_CAPSULE and m.body(m.geom_bodyid[gi]).name.startswith("f")]
def gap(d):
    out = {}
    for seg in ("r1", "r2", "r3"):
        ys = {0: [], 1: []}
        for gi in caps:
            n = m.body(m.geom_bodyid[gi]).name
            if seg in n: ys[int(n[1])].append(d.geom_xpos[gi][1])
        a, b = np.array(ys[0]), np.array(ys[1])
        lo, hi = (a, b) if a.mean() < b.mean() else (b, a)
        out[seg] = round(float(hi.min() - lo.max() - 2 * 0.0015) * 1e3, 1)
    return out
for lbl, Lc, ext in (("tendon paid out to home, springs only (gravity sag)", g["L0"], 0.0),
                     ("extension tendon 20 N (joint stop -40 deg)", m.actuator_ctrlrange[A("flex")][0], H.P["F_ext"]),
                     ("fully closed, no object", g["Lmax"], 0.0)):
    d = mujoco.MjData(m)
    qa = m.jnt_qposadr[J("objj")]; d.qpos[qa] = 1.0                       # object out of the way
    for f in g["fj"]: d.qpos[m.jnt_qposadr[J(f[0])]] = H.P["q_open"]
    d.ctrl[A("flex")] = Lc; d.ctrl[A("ext")] = ext; d.ctrl[A("lift")] = 0.1
    for _ in range(int(1.5 / m.opt.timestep)): mujoco.mj_step(m, d)
    q = [round(float(np.degrees(d.qpos[m.jnt_qposadr[J(j)]])), 1) for j in g["fj"][0]]
    rec = dict(exp="opening", ver="v4b", case=lbl, joint_deg=q, inner_gap_mm_prox_mid_dist=gap(d), tendon_len_mm=round(float(d.ten_length[0]) * 1e3, 2))
    print(rec); H.log(rec)
print("tendon stroke home -> fully closed [mm]:", round((g["Lmax"] - g["L0"]) * 1e3, 1), " at 36 mm/s:", round((g["Lmax"] - g["L0"]) / H.P["v_t"], 2), "s")
