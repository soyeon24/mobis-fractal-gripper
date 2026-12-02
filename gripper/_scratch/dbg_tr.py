import sys, os, math
sys.path.insert(0, os.getcwd())
import numpy as np, mujoco, hand as H
xml, g = H.build(2, "fractal", H.OBJECTS["cylinder_d60"]())
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
aF = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "flex"); m.actuator_forcerange[aF] = [0, 60]
J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
fq = [m.jnt_qposadr[J(j)] for f in g["fj"] for j in f]; rq = [m.jnt_qposadr[J(r)] for r in g["rock"]]
ob = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")
dt = m.opt.timestep; L = 0.0
for f in g["fj"]: d.qpos[m.jnt_qposadr[J(f[0])]] = H.P["q_open"]
for i in range(int(1.6 / dt)):
    t = i * dt
    if t > 0.2: L = min(g["Lmax"], L + H.P["v_t"] * dt)
    d.ctrl[aF] = L; mujoco.mj_step(m, d)
    if i % 600 == 0:
        print(f"t={t:.1f} ten={d.ten_length[0]*1e3:5.1f} F={d.actuator_force[aF]:5.1f} q={np.round(np.degrees(d.qpos[fq]),0)} rock={np.round(np.degrees(d.qpos[rq][:9]),0)} obj z={d.xpos[ob][2]*1e3:.0f}")
for c in range(d.ncon):
    con = d.contact[c]; f6 = np.zeros(6); mujoco.mj_contactForce(m, d, c, f6)
    b1, b2 = m.body(m.geom_bodyid[con.geom1]).name, m.body(m.geom_bodyid[con.geom2]).name
    print("  contact", b1, m.geom_type[con.geom1], "-", b2, m.geom_type[con.geom2], "N=%.2f" % f6[0], "pos", np.round(con.pos*1e3, 0))
H.render(m, d, os.path.join(H.FIGS, "dbg_tr_front.png"), "front")
