"""
Part A (v2). Reset (return-to-neutral) mechanism of one fractal rocker: ball + V cam + tendon.  MuJoCo, planar.

kind "A": user's sketch. V ramp on the fixed housing, slot on the rocker, ball rides the ramp.
          cord "inplane": tendon in the rocking plane (y)   /  "axial": tendon along the hinge axis (x)
kind "B": inverted (ball-detent style). V notch on the rocker back, ball guided in a fixed bore,
          tendon lifts the ball into the notch.
Hinge = arc centre on the contact face (virtual pivot), y: along pad, z: depth, hinge axis x.
v1 failed because <pair> contacts silently used the soft default solref (see LOG.md).
All runs -> results/reset_runs.jsonl
"""
import json, math, os, sys, time
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results"); MODELS = os.path.join(HERE, "models")
RUNLOG = os.path.join(OUT, "reset_runs.jsonl")
SOL = 'solref="6e-5 1" solimp="0.95 0.99 0.0002"'

DEFAULT = dict(kind="B", cord="axial", rho=0.012, r=0.0025, ball_mass=1.0e-4, alpha=30.0, clear=0.00015,
               wall_t=0.0010, mu_cam=0.3, mu_wall=0.3, fl=0.0005, rocker_mass=0.003, a=0.006, wrap0=0.0005,
               anchor_dz=0.0, slack=None, theta_max=20.0, grav=(0.0, 0.0, -9.81), wall_mode="clear")


def rot(y, z, th):
    c, s = math.cos(th), math.sin(th)
    return c * y - s * z, s * y + c * z


def build(p):
    r, al, rho = p["r"], math.radians(p["alpha"]), p["rho"]
    thm = math.radians(p["theta_max"]); t = 0.0015
    travel = rho * math.sin(thm); Ls = travel + r + 0.002
    L = Ls / math.cos(al)
    gx, gy, gz = p["grav"]
    info = dict(travel=travel)
    yin, yout = r + p["clear"], r + p["clear"] + p["wall_t"]
    if p["kind"] == "A":
        h0 = r / math.cos(al); zP = h0 + rho; zb0 = h0
        cam = "".join(
            f'<geom name="cam{nm}" type="box" size="0.004 {L/2:.6f} {t}" pos="0 {s*(L/2*math.cos(al)+t*math.sin(al)):.6f} '
            f'{L/2*math.sin(al)-t*math.cos(al):.6f}" euler="{s*p["alpha"]} 0 0" rgba="0.42 0.35 0.26 1"/>'
            for s, nm in ((1, "R"), (-1, "L")))
        # slot walls ride on the rocker.  lowest wall corner must clear the ramp
        zb_rest = yout * math.tan(al) + 0.00025              # clears the ramp at rest only (v1 choice)
        if p["wall_mode"] == "clear":                        # clears the ramp over the whole stroke
            lo, hi = 0.0, zP
            for _ in range(40):
                zb = (lo + hi) / 2; ok = True
                for k in range(41):
                    th = -thm + 2 * thm * k / 40
                    for yc in (yin, yout, -yin, -yout):
                        y, z = rot(yc, zb - zP, th); z += zP
                        if z < abs(y) * math.tan(al) + 0.0002: ok = False
                if ok: hi = zb
                else: lo = zb
            zb_rest = hi
        wtop = h0 + r + 0.004
        info.update(wall_edge_above_equator_mm=round((zb_rest - h0) * 1e3, 3))
        feasible = zb_rest < h0 + 0.6 * r
        walls = "".join(
            f'<geom name="wall{nm}" type="box" size="0.004 {p["wall_t"]/2:.6f} {(wtop-zb_rest)/2:.6f}" '
            f'pos="0 {s*(yin+yout)/2:.6f} {(wtop+zb_rest)/2-zP:.6f}" rgba="0.81 0.33 0.16 0.6"/>'
            for s, nm in ((1, "R"), (-1, "L")))
        world_extra, rocker_extra = cam, walls
        zc = h0 + r - p["wrap0"]; side = r + 0.002
    else:
        zP = 0.030; zapex = zP - rho; zb0 = zapex - r / math.cos(al)
        cam = "".join(
            f'<geom name="cam{nm}" type="box" size="0.004 {L/2:.6f} {t}" pos="0 {s*(L/2*math.cos(al)+t*math.sin(al)):.6f} '
            f'{-rho-L/2*math.sin(al)+t*math.cos(al):.6f}" euler="{-s*p["alpha"]} 0 0" rgba="0.81 0.33 0.16 0.6"/>'
            for s, nm in ((1, "R"), (-1, "L")))
        ztop = 1e9                                             # fixed bore walls must stay under the swinging notch
        for k in range(41):
            th = -thm + 2 * thm * k / 40
            for yc in (yin, yout, -yin, -yout):
                lo, hi = zb0 - 0.02, zP
                for _ in range(40):
                    z = (lo + hi) / 2
                    y1, z1 = rot(yc, z - zP, -th)
                    if z1 > -rho - abs(y1) * math.tan(al): hi = z
                    else: lo = z
                ztop = min(ztop, lo)
        ztop -= 0.0002
        zbot = zb0 - r - 0.006
        info.update(wall_edge_above_equator_mm=round((ztop - zb0) * 1e3, 3))
        feasible = ztop > zb0 - 0.6 * r
        walls = "".join(
            f'<geom name="wall{nm}" type="box" size="0.004 {p["wall_t"]/2:.6f} {(ztop-zbot)/2:.6f}" '
            f'pos="0 {s*(yin+yout)/2:.6f} {(ztop+zbot)/2:.6f}" rgba="0.42 0.35 0.26 1"/>'
            for s, nm in ((1, "R"), (-1, "L")))
        world_extra, rocker_extra = walls, cam
        zc = zb0 + p["anchor_dz"]; side = -(r + 0.002)
    a = p["a"]
    thread = p["cord"] == "thread"
    if thread: zc = zb0
    if p["kind"] == "B" or p["cord"] in ("axial", "thread"):
        anc = (f'<site name="ancA" pos="{-a:.6f} 0 {zc:.6f}" size="0.0004"/>'
               f'<site name="ancB" pos="{a:.6f} 0 {zc:.6f}" size="0.0004"/>')
        if p["kind"] == "A":
            wrap = f'<geom name="wrapg" type="sphere" size="{r:.6f}" mass="1e-6" rgba="0 0 0 0"/>'
        else:
            wrap = f'<geom name="wrapg" type="cylinder" fromto="0 -0.003 0 0 0.003 0" size="{r:.6f}" mass="1e-6" rgba="0 0 0 0"/>'
    else:
        anc = (f'<site name="ancA" pos="0 {-a:.6f} {zc:.6f}" size="0.0004"/>'
               f'<site name="ancB" pos="0 {a:.6f} {zc:.6f}" size="0.0004"/>')
        wrap = f'<geom name="wrapg" type="cylinder" fromto="-0.003 0 0 0.003 0 0" size="{r:.6f}" mass="1e-6" rgba="0 0 0 0"/>'
    mc, mw = p["mu_cam"], p["mu_wall"]
    wallcam = "".join(f'<pair geom1="wall{w}" geom2="cam{c}" friction="0.3 0.3" {SOL}/>' for w in "RL" for c in "RL")
    xml = f"""
<mujoco model="reset_{p['kind']}">
  <compiler angle="degree"/>
  <option timestep="2e-5" gravity="{gx} {gy} {gz}" cone="elliptic" impratio="5" integrator="implicitfast"/>
  <default><geom condim="3" contype="0" conaffinity="0"/></default>
  <worldbody>
    {world_extra}{anc}
    <body name="rocker" pos="0 0 {zP:.6f}">
      <joint name="rock" type="hinge" axis="1 0 0" range="-{p['theta_max']} {p['theta_max']}" limited="true"
             frictionloss="{p['fl']}" solreffriction="4e-5 1" damping="2e-5" armature="1e-7"/>
      <geom name="plate" type="box" size="0.004 0.010 0.001" pos="0 0 -0.001" mass="{p['rocker_mass']}" rgba="0.81 0.33 0.16 0.6"/>
      {rocker_extra}
    </body>
    <body name="carrier" pos="0 0 {zb0:.6f}">
      <joint name="by" type="slide" axis="0 1 0" damping="1e-4"/>
      <joint name="bz" type="slide" axis="0 0 1" damping="1e-4"/>
      {wrap}
      <site name="side" pos="0 0 {side:.6f}" size="0.0003"/><site name="bc" pos="0 0 0" size="0.0003"/>
      <body name="ball">
        <joint name="broll" type="hinge" axis="1 0 0" damping="1e-9"/>
        <geom name="ball" type="sphere" size="{r:.6f}" mass="{p['ball_mass']}" rgba="0.07 0.53 0.42 1"/>
      </body>
    </body>
  </worldbody>
  <contact>
    <pair geom1="ball" geom2="camR" friction="{mc} {mc}" {SOL}/><pair geom1="ball" geom2="camL" friction="{mc} {mc}" {SOL}/>
    <pair geom1="ball" geom2="wallR" friction="{mw} {mw}" {SOL}/><pair geom1="ball" geom2="wallL" friction="{mw} {mw}" {SOL}/>
    {wallcam}
  </contact>
  <tendon>
    <spatial name="cord" width="0.0003" rgba="0.69 0.45 0.1 1">
      <site site="ancA"/>{'<site site="bc"/>' if thread else '<geom geom="wrapg" sidesite="side"/>'}<site site="ancB"/>
    </spatial>
  </tendon>
  <actuator>
    <motor name="tension" tendon="cord" gear="-1" ctrllimited="true" ctrlrange="0 50"/>
    <motor name="drive" joint="rock" gear="1" ctrllimited="true" ctrlrange="-0.2 0.2"/>
  </actuator>
</mujoco>"""
    info.update(feasible=bool(feasible), zP=zP, zb0=zb0)
    return xml, info


def log(rec):
    with open(RUNLOG, "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, ensure_ascii=False, default=float) + "\n")


def run_reset(theta0=18.0, T=2.0, tag="", **over):
    """cord slack: tilt the rocker to theta0 -> release (does it stay adapted?) -> pull the cord with tension T."""
    p = dict(DEFAULT); p.update(over)
    xml, g = build(p)
    rec = dict(exp="reset", tag=tag, kind=p["kind"], cord=p["cord"], theta0=theta0, T=T,
               over={k: v for k, v in over.items()}, wall_edge_above_equator_mm=g["wall_edge_above_equator_mm"])
    if not g["feasible"]:
        rec.update(ok=False, fail="geometry: guide wall cannot reach the ball equator without hitting the cam")
        log(rec); return rec
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
    jq, jv = m.jnt_qposadr[J("rock")], m.jnt_dofadr[J("rock")]
    by, bz = m.jnt_qposadr[J("by")], m.jnt_qposadr[J("bz")]
    dt = m.opt.timestep; T1, T2, T3, Tr = 0.25, 0.20, 0.50, 0.05
    if p["slack"] is not None:          # a real cord has finite slack: length limit = rest length + slack
        mujoco.mj_forward(m, d)
        m.tendon_limited[0] = 1; m.tendon_range[0] = [0.0, d.ten_length[0] + p["slack"]]
        m.tendon_solref_lim[0] = [1e-4, 1.0]; m.tendon_solimp_lim[0][:3] = [0.95, 0.99, 0.0002]
    th0 = math.radians(theta0)
    tq = 0.0; stay = None; t_reset = None; trace = []; reached = 0.0; lenT = None
    for i in range(int((T1 + T2 + T3) / dt)):
        t = i * dt
        if t < T1:
            tgt = th0 * min(1.0, t / (T1 * 0.7))
            d.ctrl[1] = float(np.clip(0.4 * (tgt - d.qpos[jq]) - 0.0008 * d.qvel[jv], -0.2, 0.2)); d.ctrl[0] = 0.0
            if t > T1 * 0.3: tq = max(tq, abs(d.ctrl[1]))
            reached = math.degrees(d.qpos[jq])
        elif t < T1 + T2:
            d.ctrl[:] = 0.0
        else:
            if stay is None:
                stay = math.degrees(d.qpos[jq]); lenT = d.ten_length[0]
            d.ctrl[0] = T * min(1.0, (t - T1 - T2) / Tr)
            if t_reset is None and abs(math.degrees(d.qpos[jq])) < 1.0: t_reset = t - T1 - T2
        mujoco.mj_step(m, d)
        if i % 2500 == 0: trace.append((round(t, 3), round(math.degrees(d.qpos[jq]), 2)))
        if not np.isfinite(d.qpos).all():
            rec.update(ok=False, fail="numerical instability"); log(rec); return rec
    res = math.degrees(d.qpos[jq])
    out = abs(d.qpos[by]) > g["travel"] + 0.004 or abs(d.qpos[bz]) > 0.008
    rec.update(reached_deg=round(reached, 2), tilt_torque_mNm=round(tq * 1e3, 3), stay_deg=round(stay, 2),
               residual_deg=round(res, 2), t_reset_s=None if t_reset is None else round(t_reset, 3),
               cord_stroke_mm=round((lenT - d.ten_length[0]) * 1e3, 3), ball_escaped=bool(out))
    fail = None
    if abs(reached) < abs(theta0) - 1.5: fail = f"interference: rocker could only tilt {reached:.1f} of {theta0} deg"
    elif out: fail = "ball left its guide"
    elif abs(stay) < abs(theta0) * 0.8: fail = f"rocker did not stay adapted with slack cord ({stay:.1f} deg)"
    elif abs(res) >= 3.0: fail = f"did not recentre (residual {res:.1f} deg)"
    rec["ok"] = fail is None
    if fail: rec["fail"] = fail
    rec["trace"] = trace
    log(rec); return rec


def run_curve(T=0.0, k_spring=0.0, tag="", **over):
    """torque needed to slowly tilt the rocker 0->18 deg while the cord holds tension T (cost of adapting)."""
    p = dict(DEFAULT); p.update(over)
    xml, g = build(p)
    if not g["feasible"]: return None
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "rock"); m.jnt_stiffness[jid] = k_spring
    jq, jv = m.jnt_qposadr[jid], m.jnt_dofadr[jid]
    dt = m.opt.timestep; Tt = 1.2; pts = {}
    for i in range(int(Tt / dt)):
        t = i * dt
        d.ctrl[0] = T * min(1.0, t / 0.1)
        tgt = math.radians(18.0) * min(1.0, max(0.0, (t - 0.15) / (Tt - 0.25)))
        d.ctrl[1] = float(np.clip(0.6 * (tgt - d.qpos[jq]) - 0.001 * d.qvel[jv], -0.2, 0.2))
        mujoco.mj_step(m, d)
        a = math.degrees(d.qpos[jq])
        for mk in (2, 5, 10, 15):
            if mk not in pts and a >= mk: pts[mk] = round(float(d.ctrl[1]) * 1e3, 2)
    rec = dict(exp="curve", tag=tag, kind=p["kind"], cord=p["cord"], T=T, k_spring=k_spring, torque_mNm_at_deg=pts, over=over)
    log(rec); return rec


def show(lbl, r):
    print(f"{lbl:32s} edge={r.get('wall_edge_above_equator_mm')} reach={r.get('reached_deg')} stay={r.get('stay_deg')} "
          f"res={r.get('residual_deg')} t={r.get('t_reset_s')} stroke={r.get('cord_stroke_mm')} ok={r['ok']} {r.get('fail','')}")


if __name__ == "__main__":
    for k, c in (("A", "inplane"), ("A", "axial"), ("B", "axial")):
        p = dict(DEFAULT); p.update(kind=k, cord=c)
        with open(os.path.join(MODELS, f"reset_{k}_{c}.xml"), "w", encoding="utf-8") as f: f.write(build(p)[0])
    t0 = time.time()
    which = sys.argv[1] if len(sys.argv) > 1 else "1"
    if which == "1":
        print("== R1. same test as v1 with contacts fixed. type A (ramp fixed, slot on rocker), walls as in v1 ==")
        for cord in ("inplane", "axial"):
            for T in (0.0, 1.0, 2.0, 5.0):
                show(f"A/{cord} wall=v1 T={T}", run_reset(T=T, kind="A", cord=cord, alpha=25.0, a=0.010, wall_mode="rest", tag="R1"))
        print("== R2. type A, walls shortened so that they clear the ramp over the whole stroke ==")
        for al in (15.0, 25.0, 35.0):
            for cord in ("inplane", "axial"):
                show(f"A/{cord} clear al={al} T=2", run_reset(T=2.0, kind="A", cord=cord, alpha=al, a=0.010, tag="R2"))
        print("== R3. type B (V notch on rocker, ball in fixed bore) ==")
        for al in (20.0, 30.0, 40.0, 50.0):
            for T in (0.0, 0.5, 1.0, 2.0, 5.0):
                show(f"B al={al} T={T}", run_reset(T=T, alpha=al, tag="R3"))
    if which == "2":
        A = dict(kind="A", cord="inplane", alpha=25.0, a=0.010)
        print("== R4. bead threaded on an axial cord (type A) ==")
        for T in (0.5, 1.0, 2.0, 5.0):
            show(f"A/thread T={T}", run_reset(T=T, kind="A", cord="thread", alpha=25.0, a=0.006, tag="R4"))
        print("== R5. type A in-plane: minimum tension ==")
        for T in (0.05, 0.1, 0.2, 0.3, 0.5, 1.0, 2.0, 5.0, 10.0):
            show(f"T={T}", run_reset(T=T, tag="R5", **A))
        print("== R6. ramp angle x friction (T=2) ==")
        for al in (10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0):
            for mu in (0.2, 0.3, 0.45, 0.6):
                B_ = dict(A); B_.update(alpha=al, mu_cam=mu, mu_wall=mu)
                show(f"al={al} mu={mu}", run_reset(T=2.0, tag="R6", **B_))
        print("== R7. joint friction torque (T=1, 2, 5) ==")
        for fl in (0.0005, 0.001, 0.002, 0.005, 0.01):
            for T in (1.0, 2.0, 5.0):
                show(f"fl={fl*1e3}mNm T={T}", run_reset(T=T, fl=fl, tag="R7", **A))
        print("== R8. gravity direction (hand orientation), T=2 ==")
        for nm, gv in (("down", (0, 0, -9.81)), ("up", (0, 0, 9.81)), ("side+", (0, 9.81, 0)), ("side-", (0, -9.81, 0)), ("axis", (9.81, 0, 0))):
            show(f"g={nm}", run_reset(T=2.0, grav=gv, tag="R8", **A))
        print("== R9. start angle, T=2 ==")
        for th in (-18.0, -10.0, -5.0, -2.0, 2.0, 5.0, 10.0, 18.0):
            show(f"theta0={th}", run_reset(theta0=th, T=2.0, tag="R9", **A))
        print("== R10. slot clearance and cord preload geometry (T=2) ==")
        for cl in (0.00005, 0.00015, 0.0003, 0.0005):
            show(f"clear={cl*1e3}mm", run_reset(T=2.0, clear=cl, tag="R10", **A))
        for w in (0.0, 0.0005, 0.001, 0.002):
            show(f"wrap0={w*1e3}mm", run_reset(T=2.0, wrap0=w, tag="R10", **A))
        for a_ in (0.006, 0.008, 0.010, 0.014):
            B_ = dict(A); B_.update(a=a_)
            show(f"anchor half-span={a_*1e3}mm", run_reset(T=2.0, tag="R10", **B_))
        print("== R11. cost of adapting: torque (mNm) to tilt the rocker ==")
        for nm, kw in (("cord slack", dict(T=0.0)), ("cord taut 2N", dict(T=2.0)), ("cord taut 5N", dict(T=5.0)),
                       ("spring k=0.05 Nm/rad", dict(T=0.0, k_spring=0.05))):
            r = run_curve(tag="R11", **kw, **A); print(f"{nm:24s} {r['torque_mNm_at_deg']}")
    if which == "3":
        A = dict(kind="A", cord="inplane", alpha=25.0, a=0.010)
        print("== R8b. gravity direction again, cord slack limited to 1.0 mm ==")
        for nm, gv in (("down", (0, 0, -9.81)), ("up", (0, 0, 9.81)), ("side+", (0, 9.81, 0)), ("side-", (0, -9.81, 0)), ("axis", (9.81, 0, 0))):
            show(f"g={nm} slack=1.0", run_reset(T=2.0, grav=gv, slack=0.001, tag="R8b", **A))
        print("== R12. how much cord slack is needed to adapt? (drive to 18 deg) ==")
        for sl in (0.0, 0.05, 0.1, 0.2, 0.3, 0.45, 0.6, 1.0):
            show(f"slack={sl*1e3}mm", run_reset(T=2.0, slack=sl, tag="R12", **A))
        print("== R13. 10 g shock check: gravity x10 sideways, slack 1.0 mm ==")
        for gv in ((0, 98.1, 0), (0, -98.1, 0), (0, 0, 98.1)):
            show(f"g={gv}", run_reset(T=2.0, grav=gv, slack=0.001, tag="R13", **A))
    print("elapsed", round(time.time() - t0, 1), "s")
