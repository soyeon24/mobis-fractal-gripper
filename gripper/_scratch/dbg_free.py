import sys, os, math
sys.path.insert(0, os.getcwd())
import numpy as np, mujoco, hand as H
xml, g = H.build(2, "fractal", None)
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
aF = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "flex"); m.actuator_forcerange[aF] = [0, 60]
J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
fq = [m.jnt_qposadr[J(j)] for j in g["fj"][0]]
for f in g["fj"]: d.qpos[m.jnt_qposadr[J(f[0])]] = H.P["q_open"]
dt = m.opt.timestep; L = 0.0
for i in range(int(1.8 / dt)):
    t = i * dt
    if t > 0.2: L = min(g["Lmax"], L + H.P["v_t"] * dt)
    d.ctrl[aF] = L; mujoco.mj_step(m, d)
    if i % 300 == 0:
        cs = [(m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name) for c in d.contact[:d.ncon]]
        print(f"t={t:.2f} ten={d.ten_length[0]*1e3:5.1f} F={d.actuator_force[aF]:5.1f} q={np.round(np.degrees(d.qpos[fq]),0)} contacts={sorted(set(cs))}")
