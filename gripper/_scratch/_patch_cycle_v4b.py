"""one-off patch 2 for the H8 cycle test (v4): keep the extension tendon pulling while the pads are reset, and call the
hand 'reopened' only when no finger touches the object any more (without the extension tendon the fingers sag onto the
object under gravity: MCP spring 0.04 N m/rad holds only about -7 deg, not the -29 deg reference)."""
import os
p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_hand2.py")
s = open(p, encoding="utf-8").read()
def rep(a, b):
    global s
    assert a in s, a[:60]; s = s.replace(a, b)
rep('''            d.qfrc_applied[:] = 0; d.ctrl[aE] = 0.0
''', '''            d.qfrc_applied[:] = 0
''')
rep('''            if L <= 0 and (d.qpos[fq] - q_open).max() < 0.05:      # at or beyond the rest opening''',
    '''            if L <= 0 and (d.qpos[fq] - q_open).max() < 0.05 and touching() == 0 and t - tp > 0.05:''')
rep('''            elif t - tp > 4.0:
                rec["t_open_s"] = None; rec["fail"] = "fingers did not reopen within 4 s"; break''',
    '''            elif t - tp > 2.0:
                rec["t_open_s"] = None; rec["fingers_on_object_after_open"] = touching()
                rec["fail"] = "fingers still rest on the object 2 s after the tendon was released"; break''')
rep('''    dt = m.opt.timestep; phase = "settle"''', '''    ob = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")

    def touching():
        n = 0
        for c in range(d.ncon):
            b1, b2 = m.geom_bodyid[d.contact[c].geom1], m.geom_bodyid[d.contact[c].geom2]
            if (b1 == ob) != (b2 == ob) and min(b1, b2) != 0: n += 1
        return n
    dt = m.opt.timestep; phase = "settle"''')
open(p, "w", encoding="utf-8").write(s); print("patched")
