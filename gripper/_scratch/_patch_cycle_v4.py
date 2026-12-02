"""one-off patch: H8 cycle test was written for v2 and is wrong for v4 (found from out_H8_v4.txt):
 (1) it started from q=0 instead of the open pose and recorded the 'rest pose' after only 0.2 s (a transient, MCP -7..-24 deg)
 (2) 'reopened' meant |q - q_rest| < 0.05 rad, so fingers that the extension tendon opened FURTHER than rest counted as not reopened.
fix: start at the open pose, settle 0.4 s, reopened = every finger joint at or beyond its rest angle (+0.05 rad)."""
import os
p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_hand2.py")
s = open(p, encoding="utf-8").read()
def rep(a, b):
    global s
    assert a in s, a[:60]; s = s.replace(a, b)
rep('''    q_open = np.array([H.P["q_open"], 0, 0] * nf)
''', '''    q_open = np.array([H.P["q_open"], 0, 0] * nf)
    for f in g["fj"]: d.qpos[m.jnt_qposadr[J(f[0])]] = H.P["q_open"]      # start at the open pose (as run_grasp does)
    aE = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "ext")
''')
rep('if phase == "settle" and t > 0.2:', 'if phase == "settle" and t > 0.4:')
rep('''            if L <= 0 and np.abs(d.qpos[fq] - q_open).max() < 0.05:''', '''            if L <= 0 and (d.qpos[fq] - q_open).max() < 0.05:      # at or beyond the rest opening''')
rep('''            d.qfrc_applied[:] = 0
''', '''            d.qfrc_applied[:] = 0; d.ctrl[aE] = 0.0
''')
open(p, "w", encoding="utf-8").write(s); print("patched")
