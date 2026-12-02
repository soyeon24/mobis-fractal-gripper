import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
import hand as H
xml, g = H.build(2, "fractal", H.OBJECTS["cylinder_d60"]())
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
for f in g["fj"]: d.qpos[m.jnt_qposadr[J(f[0])]] = H.P["q_open"]
aE = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "ext")
fq = [m.jnt_qposadr[J(j)] for f in g["fj"] for j in f]
ob = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")
def rep(lbl):
    mujoco.mj_forward(m, d)
    print(lbl, "q(deg)", np.round(np.degrees(d.qpos[fq]), 1), "obj z", round(d.xpos[ob][2], 4), "ext force", d.actuator_force[aE])
    for c in range(d.ncon):
        b1, b2 = m.geom_bodyid[d.contact[c].geom1], m.geom_bodyid[d.contact[c].geom2]
        if (b1 == ob) != (b2 == ob): print("    contact", m.body(b1).name, m.body(b2).name, "dist", round(d.contact[c].dist, 5))
rep("t=0")
for i in range(int(0.6 / m.opt.timestep)): mujoco.mj_step(m, d)
rep("0.6 s, no ext")
d.ctrl[aE] = H.P["F_ext"]
for i in range(int(1.0 / m.opt.timestep)): mujoco.mj_step(m, d)
rep("ext 20 N for 1 s")
b0 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "f0r3_b"); b1 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "f1r3_b")
print("distal pad centre distance mm", round(abs(d.xpos[b0][1] - d.xpos[b1][1]) * 1e3, 1))
print("MCP range", m.jnt_range[J(g["fj"][0][0])], "tendon ext coef check: ten_length", d.ten_length)
