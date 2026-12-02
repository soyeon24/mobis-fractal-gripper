import sys, os, math
sys.path.insert(0, os.getcwd())
import numpy as np, mujoco, hand as H
for seed in (1, 6, 13, 3):
    o = H.obj_random(seed)
    xml, g = H.build(2, "fractal", o)
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    ob = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")
    gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "og")
    mujoco.mj_forward(m, d)
    mid = m.geom_dataid[gid]; va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    def extent():
        R = d.geom_xmat[gid].reshape(3, 3); V = m.mesh_vert[va:va+vn] @ R.T + d.geom_xpos[gid]
        return V.min(0), V.max(0)
    lo, hi = extent(); print(o["name"], "mass", round(o["mass"], 3), "initial extent mm", np.round(lo*1e3, 1), np.round(hi*1e3, 1))
    for t in (0.2, 0.4, 0.8, 1.5):
        while d.time < t: mujoco.mj_step(m, d)
        lo, hi = extent()
        print(f"   t={t}: extent y [{lo[1]*1e3:.1f},{hi[1]*1e3:.1f}] x [{lo[0]*1e3:.1f},{hi[0]*1e3:.1f}] z [{lo[2]*1e3:.1f},{hi[2]*1e3:.1f}]  speed {np.linalg.norm(d.cvel[ob][3:]):.3f}")
