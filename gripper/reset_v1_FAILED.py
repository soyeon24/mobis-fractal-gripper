"""
Part A. Ball + V-ramp + cord reset mechanism for one fractal rocker joint (MuJoCo, planar).

Layout (y: along the pad, z: depth; hinge axis x):
  - housing (fixed, world): V floor = two sloped boxes meeting at the apex (0, 0)
  - rocker: hinge at P = (0, RHO + h0) = arc centre on the contact face. Carries two thin slot walls.
  - ball: planar free body (slide y, slide z, hinge x) between the slot walls, resting on the V floor
  - cord: spatial tendon  anchor A (housing) -> wraps over the ball -> anchor B (housing)
          pulling the cord (tension T) presses the ball into the V -> ball pushes the wall -> rocker recentres

Every run is appended to results/reset_cam_runs.jsonl (failures included).
Usage: python -I reset_cam.py [quick]
"""
import json, math, os, sys, time
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results"); os.makedirs(OUT, exist_ok=True)
MODELS = os.path.join(HERE, "models"); os.makedirs(MODELS, exist_ok=True)
RUNLOG = os.path.join(OUT, "reset_cam_runs.jsonl")

DEFAULT = dict(
    rho=0.012,        # pivot (contact face) -> ball centre at rest [m]
    r=0.0025,         # ball radius (5 mm bead)
    ball_mass=1.0e-4, # 0.1 g plastic/glass bead
    alpha=25.0,       # V slope [deg]
    clear=0.00015,    # slot clearance per side
    wall_t=0.0010,    # slot wall thickness
    mu_floor=0.3,     # ball - V floor
    mu_wall=0.3,      # ball - slot wall
    fl=0.0005,        # rocker joint friction torque [N m] (printed arc slide)
    rocker_mass=0.003,
    a=0.010,          # cord anchor half span
    wrap0=0.0005,     # how far the ball top sticks out above the anchor chord at rest (preload geometry)
    theta_max=20.0,   # rocker stop [deg]
    grav=(0.0, 0.0, -9.81),
    profile="V",      # "V" or "U" (3-facet: shallow centre, steeper outside)
)


def build(p):
    r, al = p["r"], math.radians(p["alpha"])
    h0 = r / math.cos(al)                       # ball centre height above apex at rest (V)
    if p["profile"] == "U":
        h0 = r                                  # flat centre facet
    zP = h0 + p["rho"]                          # pivot height
    travel = p["rho"] * math.sin(math.radians(p["theta_max"]))
    Ls = (travel + r + 0.0015)                  # lateral extent of each slope
    t = 0.0015                                  # floor box half thickness
    floor = []

    def slope(name, y0, z0, ang_deg, length, sgn):
        a = math.radians(ang_deg)
        cy = y0 + sgn * (length / 2) * math.cos(a) + sgn * t * math.sin(a)
        cz = z0 + (length / 2) * math.sin(a) - t * math.cos(a)
        floor.append(f'<geom name="{name}" type="box" size="0.004 {length/2:.6f} {t}" pos="0 {cy:.6f} {cz:.6f}" '
                     f'euler="{sgn*ang_deg} 0 0" rgba="0.42 0.35 0.26 1"/>')

    if p["profile"] == "V":
        for sgn, nm in ((1, "floorR"), (-1, "floorL")):
            slope(nm, 0.0, 0.0, p["alpha"], Ls / math.cos(al), sgn)
        wall_bottom = (r + p["clear"] + p["wall_t"]) * math.tan(al) + 0.00025
    else:
        # U: flat 0..y1, alpha/2 on y1..y2, alpha beyond  (piecewise, slope grows with displacement)
        y1, y2 = 0.0008, 0.0022
        floor.append(f'<geom name="floorC" type="box" size="0.004 {y1:.6f} {t}" pos="0 0 {-t:.6f}" rgba="0.42 0.35 0.26 1"/>')
        a1 = p["alpha"] / 2
        z1 = 0.0; z2 = (y2 - y1) * math.tan(math.radians(a1))
        for sgn, nm in ((1, "R"), (-1, "L")):
            slope("floorM" + nm, sgn * y1, z1, a1, (y2 - y1) / math.cos(math.radians(a1)), sgn)
            slope("floorO" + nm, sgn * y2, z2, p["alpha"], (Ls - y2) / math.cos(al), sgn)
        wall_bottom = z2 + (r + p["clear"] + p["wall_t"] - y2) * math.tan(al) + 0.00035
    feasible = wall_bottom < h0 - 0.0002         # wall must push the ball at/below its equator
    wall_top = h0 + r + 0.004
    wh = (wall_top - wall_bottom) / 2
    wy = r + p["clear"] + p["wall_t"] / 2
    walls = "".join(
        f'<geom name="wall{nm}" type="box" size="0.004 {p["wall_t"]/2:.6f} {wh:.6f}" '
        f'pos="0 {sgn*wy:.6f} {(wall_bottom+wall_top)/2 - zP:.6f}" rgba="0.81 0.33 0.16 0.7"/>'
        for sgn, nm in ((1, "R"), (-1, "L")))
    zc = h0 + r - p["wrap0"]                    # anchor chord height: ball top protrudes by wrap0 at rest
    gx, gy, gz = p["grav"]
    xml = f"""
<mujoco model="reset_cam">
  <compiler angle="degree"/>
  <option timestep="2e-5" gravity="{gx} {gy} {gz}" cone="elliptic" impratio="5" integrator="implicitfast"/>
  <default>
    <geom solref="6e-5 1" solimp="0.95 0.99 0.0002" condim="3" contype="0" conaffinity="0"/>
  </default>
  <worldbody>
    {''.join(floor)}
    <site name="ancA" pos="0 {-p['a']:.6f} {zc:.6f}" size="0.0004"/>
    <site name="ancB" pos="0 {p['a']:.6f} {zc:.6f}" size="0.0004"/>
    <body name="rocker" pos="0 0 {zP:.6f}">
      <joint name="rock" type="hinge" axis="1 0 0" range="-{p['theta_max']} {p['theta_max']}" limited="true"
             frictionloss="{p['fl']}" damping="2e-5" armature="1e-7"/>
      <geom type="box" size="0.004 0.006 0.001" pos="0 0 -0.001" mass="{p['rocker_mass']}" rgba="0.81 0.33 0.16 0.7"/>
      {walls}
    </body>
    <body name="carrier" pos="0 0 {h0:.6f}">
      <joint name="by" type="slide" axis="0 1 0" damping="1e-4"/>
      <joint name="bz" type="slide" axis="0 0 1" damping="1e-4"/>
      <geom name="wrapcyl" type="cylinder" fromto="-0.003 0 0 0.003 0 0" size="{r:.6f}" mass="1e-6" rgba="0 0 0 0"/>
      <site name="side" pos="0 0 {r+0.002:.6f}" size="0.0003"/>
      <body name="ball">
        <joint name="broll" type="hinge" axis="1 0 0" damping="1e-9"/>
        <geom name="ball" type="sphere" size="{r:.6f}" mass="{p['ball_mass']}" rgba="0.07 0.53 0.42 1"/>
      </body>
    </body>
  </worldbody>
  <contact>
    {''.join(f'<pair geom1="ball" geom2="{g}" friction="{p["mu_floor"]} {p["mu_floor"]}"/>' for g in (["floorR","floorL"] if p["profile"]=="V" else ["floorC","floorMR","floorML","floorOR","floorOL"]))}
    <pair geom1="ball" geom2="wallR" friction="{p['mu_wall']} {p['mu_wall']}"/>
    <pair geom1="ball" geom2="wallL" friction="{p['mu_wall']} {p['mu_wall']}"/>
  </contact>
  <tendon>
    <spatial name="cord" width="0.0003" rgba="0.69 0.45 0.1 1">
      <site site="ancA"/><geom geom="wrapcyl" sidesite="side"/><site site="ancB"/>
    </spatial>
  </tendon>
  <actuator>
    <motor name="tension" tendon="cord" gear="-1" ctrllimited="true" ctrlrange="0 50"/>
    <motor name="drive" joint="rock" gear="1" ctrllimited="true" ctrlrange="-0.2 0.2"/>
  </actuator>
</mujoco>"""
    return xml, dict(h0=h0, zP=zP, wall_bottom=wall_bottom, feasible=feasible, travel=travel)


def log(rec):
    with open(RUNLOG, "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, ensure_ascii=False) + "\n")


def run_reset(theta0=18.0, T=2.0, tag="", **over):
    """slack cord: drive rocker to theta0 (records adaptation torque) -> let go (does it stay?) -> pull cord with
    tension T -> residual angle and reset time."""
    p = dict(DEFAULT); p.update(over)
    xml, g = build(p)
    rec = dict(exp="reset", tag=tag, theta0=theta0, T=T, **{k: (list(v) if isinstance(v, tuple) else v) for k, v in over.items()})
    if not g["feasible"]:
        rec.update(ok=False, fail="geometry: slot wall bottom would be above the ball equator (wall hits the slope)")
        log(rec); return rec
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    jq = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "rock")]
    jv = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "rock")]
    bz = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "bz")]
    by = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "by")]
    dt = m.opt.timestep
    T1, T2, T3, Tr = 0.25, 0.20, 0.50, 0.05
    th0 = math.radians(theta0)
    tq_adapt = 0.0; stay = None; t_reset = None; trace = []
    n = int((T1 + T2 + T3) / dt)
    for i in range(n):
        t = i * dt
        if t < T1:                                   # adapt phase (cord slack)
            tgt = th0 * min(1.0, t / (T1 * 0.7))
            u = 0.4 * (tgt - d.qpos[jq]) - 0.0008 * d.qvel[jv]
            d.ctrl[1] = float(np.clip(u, -0.2, 0.2)); d.ctrl[0] = 0.0
            if t > T1 * 0.75: tq_adapt = max(tq_adapt, abs(d.ctrl[1]))
        elif t < T1 + T2:                            # let go, cord still slack
            d.ctrl[1] = 0.0; d.ctrl[0] = 0.0
        else:                                        # pull the cord
            if stay is None: stay = math.degrees(d.qpos[jq])
            d.ctrl[0] = T * min(1.0, (t - T1 - T2) / Tr)
            if t_reset is None and abs(math.degrees(d.qpos[jq])) < 1.0:
                t_reset = t - T1 - T2
        mujoco.mj_step(m, d)
        if i % 500 == 0: trace.append((round(t, 3), round(math.degrees(d.qpos[jq]), 2)))
        if not np.isfinite(d.qpos).all():
            rec.update(ok=False, fail="numerical instability"); log(rec); return rec
    res = math.degrees(d.qpos[jq])
    ball_out = abs(d.qpos[by]) > g["travel"] + 0.004 or d.qpos[bz] > 0.006 or d.qpos[bz] < -0.002
    rec.update(reached_deg=round(max(abs(a) for _, a in trace), 2), adapt_torque_mNm=round(tq_adapt * 1e3, 3),
               stay_deg=round(stay, 2), residual_deg=round(res, 2),
               t_reset_s=None if t_reset is None else round(t_reset, 3), ball_escaped=bool(ball_out),
               ok=bool(abs(res) < 3.0 and not ball_out))
    if not rec["ok"]:
        rec["fail"] = "ball escaped the slot" if ball_out else "residual tilt >= 3 deg (did not recentre)"
    rec["trace"] = trace[::5]
    log(rec); return rec


def run_curve(T=0.0, k_spring=0.0, tag="", **over):
    """quasi-static torque needed to tilt the rocker 0 -> 18 deg with cord tension T (adaptation cost)."""
    p = dict(DEFAULT); p.update(over)
    xml, g = build(p)
    if not g["feasible"]:
        return None
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "rock")
    m.jnt_stiffness[jid] = k_spring
    jq, jv = m.jnt_qposadr[jid], m.jnt_dofadr[jid]
    dt = m.opt.timestep; Ttot = 1.2
    pts = {}
    for i in range(int(Ttot / dt)):
        t = i * dt
        d.ctrl[0] = T * min(1.0, t / 0.1)
        tgt = math.radians(18.0) * max(0.0, (t - 0.15) / (Ttot - 0.2)) if t < Ttot - 0.05 else math.radians(18.0)
        u = 0.6 * (tgt - d.qpos[jq]) - 0.001 * d.qvel[jv]
        d.ctrl[1] = float(np.clip(u, -0.2, 0.2))
        mujoco.mj_step(m, d)
        a = math.degrees(d.qpos[jq])
        for mark in (2, 5, 10, 15):
            if mark not in pts and a >= mark: pts[mark] = round(d.ctrl[1] * 1e3, 2)
    rec = dict(exp="curve", tag=tag, T=T, k_spring=k_spring, torque_mNm_at_deg=pts, **over)
    log(rec); return rec


def save_model():
    xml, _ = build(DEFAULT)
    with open(os.path.join(MODELS, "reset_cam.xml"), "w", encoding="utf-8") as f: f.write(xml)


if __name__ == "__main__":
    save_model()
    t0 = time.time()
    print("== A1. baseline, tension sweep (alpha 25, fl 0.5 mNm, mu 0.3, wrap0 0.5 mm) ==")
    for T in (0.0, 0.5, 1.0, 2.0, 5.0, 10.0):
        r = run_reset(T=T, tag="A1")
        print(f"T={T:5.1f}N  stay={r.get('stay_deg')}  residual={r.get('residual_deg')}  t_reset={r.get('t_reset_s')}  ok={r['ok']}  {r.get('fail','')}")
    print("== A2. slope angle x tension ==")
    for al in (15, 25, 35, 45):
        for T in (1.0, 2.0, 5.0):
            r = run_reset(T=T, alpha=float(al), tag="A2")
            print(f"alpha={al} T={T}: residual={r.get('residual_deg')} t={r.get('t_reset_s')} ok={r['ok']} {r.get('fail','')}")
    print("== A3. preload wrap x tension ==")
    for w in (0.0, 0.0005, 0.0010, 0.0015):
        for T in (1.0, 2.0, 5.0):
            r = run_reset(T=T, wrap0=w, tag="A3")
            print(f"wrap0={w*1e3:.1f}mm T={T}: residual={r.get('residual_deg')} t={r.get('t_reset_s')} ok={r['ok']} {r.get('fail','')}")
    print("== A4. friction (joint fl, ball mu) at T=2 and 5 ==")
    for fl in (0.0005, 0.001, 0.002):
        for mu in (0.2, 0.3, 0.5):
            for T in (2.0, 5.0):
                r = run_reset(T=T, fl=fl, mu_floor=mu, mu_wall=mu, tag="A4")
                print(f"fl={fl*1e3:.1f}mNm mu={mu} T={T}: residual={r.get('residual_deg')} t={r.get('t_reset_s')} ok={r['ok']} {r.get('fail','')}")
    print("== A5. gravity direction, slack cord (does the rocker stay?) and reset with T=2 ==")
    for nm, gv in (("down", (0, 0, -9.81)), ("up", (0, 0, 9.81)), ("side+", (0, 9.81, 0)), ("side-", (0, -9.81, 0))):
        r = run_reset(T=2.0, grav=gv, tag="A5")
        print(f"g={nm}: stay={r.get('stay_deg')} residual={r.get('residual_deg')} ok={r['ok']} {r.get('fail','')}")
    print("== A6. start angle (both signs) T=2 ==")
    for th in (-18, -10, -5, 5, 10, 18):
        r = run_reset(theta0=float(th), T=2.0, tag="A6")
        print(f"theta0={th}: residual={r.get('residual_deg')} t={r.get('t_reset_s')} ok={r['ok']}")
    print("== A7. V vs U profile ==")
    for prof in ("V", "U"):
        for T in (1.0, 2.0, 5.0):
            r = run_reset(T=T, profile=prof, tag="A7")
            print(f"{prof} T={T}: residual={r.get('residual_deg')} t={r.get('t_reset_s')} ok={r['ok']} {r.get('fail','')}")
    print("== A8. adaptation cost: torque to tilt (mNm) ==")
    for nm, kw in (("cord slack", dict(T=0.0)), ("cord taut 2N", dict(T=2.0)), ("cord taut 5N", dict(T=5.0)),
                   ("spring k=0.05 (flexure)", dict(T=0.0, k_spring=0.05)), ("no ball (fl only)", dict(T=0.0, ball_mass=1e-7))):
        r = run_curve(tag="A8", **kw)
        print(f"{nm:26s} {r['torque_mNm_at_deg']}")
    print("elapsed", round(time.time() - t0, 1), "s")
