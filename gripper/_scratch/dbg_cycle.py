import sys, os, math
sys.path.insert(0, os.getcwd())
import numpy as np, mujoco, hand as H
xml, g = H.build(2, "fractal", H.OBJECTS["cylinder_d60"]())
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
aF = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "flex"); m.actuator_forcerange[aF] = [0, 60]
J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
fq = [m.jnt_qposadr[J(j)] for f in g["fj"] for j in f]
ob = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")
dt = m.opt.timestep; L = 0.0
for i in range(int(5.0 / dt)):
    t = i * dt
    if 0.2 < t < 1.6: L = min(g["Lmax"], L + H.P["v_t"] * dt)
    if t >= 1.6: L = max(0.0, L - H.P["v_t"] * dt)
    d.ctrl[aF] = L
    mujoco.mj_step(m, d)
    if i % 1000 == 0:
        print(f"t={t:.1f} Lcmd={L*1e3:5.1f} ten={d.ten_length[0]*1e3:5.1f} F={d.actuator_force[aF]:5.1f} q(deg)={np.round(np.degrees(d.qpos[fq]),0)} obj z={d.xpos[ob][2]*1e3:.0f} y={d.xpos[ob][1]*1e3:.0f} ncon={d.ncon}")
