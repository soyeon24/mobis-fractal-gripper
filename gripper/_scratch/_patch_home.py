"""one-off patch (bug found with dbg_cycle2.py): the flexor position actuator was commanded from tendon length 0, and
length 0 is the straight finger (q=0), NOT the open pose.  With ctrl=0 the 'motor' therefore kept the tendon taut and
pulled the hand from the open pose (MCP -29 deg) to the zero-length pose (MCP -15, PIP +14, DIP +6 deg) before every
grasp, and the hand could never reopen past it (the extension tendon fought the flexor: 20 N vs up to F).
I had explained that pose as 'gravity sag' in v2/v3 - wrong.  fix: motor home = open pose, L0 = r_MCP * q_open < 0."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
def patch(fn, pairs):
    p = os.path.join(HERE, fn); s = open(p, encoding="utf-8").read()
    for a, b in pairs:
        assert a in s, (fn, a[:60]); s = s.replace(a, b)
    open(p, "w", encoding="utf-8").write(s)
patch("hand.py", [
 ('''    Lmax = sum(P["r_arm"][k] * P["rng"][k][1] for k in range(3))''',
  '''    Lmax = sum(P["r_arm"][k] * P["rng"][k][1] for k in range(3))
    L0 = P["r_arm"][0] * P["q_open"]; Lmin = P["r_arm"][0] * P["rng"][0][0]      # tendon length at the open pose / fully open'''),
 ('''ctrlrange="0 {Lmax:.5f}"/>''', '''ctrlrange="{Lmin:.5f} {Lmax:.5f}"/>'''),
 ('''Lmax=Lmax, zw=zw, nf=nf)''', '''Lmax=Lmax, L0=L0, zw=zw, nf=nf)'''),
 ('''    phase = "settle"; t_ph = 0.0; Lcmd = 0.0; z_cmd = 0.0; t_close = None''',
  '''    phase = "settle"; t_ph = 0.0; Lcmd = g["L0"]; z_cmd = 0.0; t_close = None; d.ctrl[aF] = Lcmd'''),
 ('''    t_close_max = g["Lmax"] / P["v_t"] + 0.6''', '''    t_close_max = (g["Lmax"] - g["L0"]) / P["v_t"] + 0.6'''),
])
patch("run_hand2.py", [
 ('''tp = 0.0; L = 0.0; still = 0;''', '''tp = 0.0; L = g["L0"]; d.ctrl[aF] = L; still = 0;'''),
 ('''            L = max(0.0, L - H.P["v_t"] * dt); d.ctrl[aF] = L''', '''            L = max(g["L0"], L - H.P["v_t"] * dt); d.ctrl[aF] = L'''),
 ('''            if L <= 0 and (d.qpos[fq] - q_open).max() < 0.05 and touching() == 0 and t - tp > 0.05:''',
  '''            if L <= g["L0"] and (d.qpos[fq] - q_open).max() < 0.05 and touching() == 0 and t - tp > 0.05:'''),
])
print("patched")
