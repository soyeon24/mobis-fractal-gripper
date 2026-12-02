"""one-off patch: let unknown objects settle first, then align the hand to the object (centre + yaw), like a vision-guided arm."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
p = os.path.join(HERE, "hand.py")
s = open(p, encoding="utf-8").read()


def rep(old, new_):
    global s
    assert old in s, old[:70]
    s = s.replace(old, new_)


rep('''    dt = m.opt.timestep
    T_set, T_lift, T_shake, T_hold = 0.4, lift / 0.10, (1.0 if shake else 0.0), 0.5''', '''    dt = m.opt.timestep
    if align and o["cls"] == "unknown":          # object settles first, then the arm centres the hand on it (vision)
        jl = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "lift")]
        d.qpos[jl] = 0.25; d.ctrl[aL] = 0.25
        for _ in range(int(1.0 / dt)): mujoco.mj_step(m, d)
        gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "og"); mid = m.geom_dataid[gid]
        V = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]] @ d.geom_xmat[gid].reshape(3, 3).T + d.geom_xpos[gid]
        xy = V[:, :2] - V[:, :2].mean(0)
        w_, v_ = np.linalg.eigh(xy.T @ xy); maj = v_[:, 1]; phi = math.atan2(maj[1], maj[0])   # long axis -> x, fingers close across it
        c, s_ = math.cos(-phi), math.sin(-phi); Rz = np.array([[c, -s_], [s_, c]])
        Vr = V[:, :2] @ Rz.T; ctr = (Vr.min(0) + Vr.max(0)) / 2
        qa = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "objj")]
        d.qpos[qa:qa + 2] = Rz @ d.qpos[qa:qa + 2] - ctr
        qz = np.array([math.cos(-phi / 2), 0, 0, math.sin(-phi / 2)]); qn = np.zeros(4)
        mujoco.mju_mulQuat(qn, qz, d.qpos[qa + 3:qa + 7]); d.qpos[qa + 3:qa + 7] = qn
        d.qvel[:] = 0; d.qpos[jl] = 0.0; d.ctrl[:] = 0.0; mujoco.mj_forward(m, d)
        h_obj = float(V[:, 2].max()); rec["settled_height_mm"] = round(h_obj * 1e3, 1)
        rec["settled_size_mm"] = [round(float(x) * 1e3, 1) for x in (Vr.max(0) - Vr.min(0))]
        if mode == "auto": mode = "table_follow" if h_obj < 0.035 else "rigid_wrist"
        rec["mode"] = mode
    T_set, T_lift, T_shake, T_hold = 0.4, lift / 0.10, (1.0 if shake else 0.0), 0.5''')
rep('''lay3="radial", mu_s=None):''', '''lay3="radial", mu_s=None, align=True):''')
open(p, "w", encoding="utf-8").write(s)

p3 = os.path.join(HERE, "run_hand3.py")
r = open(p3, encoding="utf-8").read()
r = r.replace('''print("elapsed"''', '''if which == "H6d":
    print("== H6d. unknown objects, hand aligned to the settled object. strategy by height (auto) / always table-follow ==")
    for md in ("auto", "table_follow", "rigid_wrist"):
        recs = []
        for seed in range(20):
            for nf in (2, 3, 4):
                for pad in ("fractal", "rigid"):
                    recs.append(H.run_grasp(H.obj_random(seed), nf, pad, 60.0, tag="H6d_" + md, mode=md))
        print(" strategy", md); table(recs, lambda r: (r["nf"], r["pad"])); fails(recs)
        if md == "auto": table(recs, lambda r: r["obj"])
print("elapsed"''')
open(p3, "w", encoding="utf-8").write(r)
print("patched")
