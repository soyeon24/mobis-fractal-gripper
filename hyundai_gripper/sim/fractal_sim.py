"""
Fractal(whippletree) pad vs flat pad -- parallel-jaw grasp & lift simulation in MuJoCo.

Planar fractal pad (like the Fractal Vise): 3 levels of rockers rotating about the x-axis
(axis perpendicular to closing direction and finger length), 8 contact capsules.
An arc-slide joint is kinematically a hinge about the arc's centre, so it is modelled as a hinge.

Usage:  python -I fractal_sim.py            (runs all experiments, writes results/*.json)
"""
import json, math, os, sys
import numpy as np
import mujoco

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
os.makedirs(OUT, exist_ok=True)

# ---------------- geometry (metres) ----------------
A1, A2, A3 = 0.040, 0.020, 0.010     # rocker spans -> tips at +-5,15,25,35 mm (70 mm pad)
D1, D2, D3, D4 = 0.005, 0.006, 0.006, 0.005  # depth offsets per level (towards object)
TIP_R = 0.003                          # contact capsule radius
PAD_W = 0.010                          # half width of pad along x (20 mm wide finger)
RANGE = {1: 15, 2: 20, 3: 20}          # joint limits (deg)
MASS = {1: 0.005, 2: 0.003, 3: 0.002}  # rocker masses (kg), ~PLA
VP = False   # virtual pivot: hinge axis placed on the contact surface (arc-slide joint whose arc centre lies on the gripping face)


def rocker_xml(level, side, name, k, fl, z=0.0):
    d = {1: D1, 2: D2, 3: D3}[level]
    span = {1: A1, 2: A2, 3: A3}[level]
    s = side
    jy = (sum({1: D1, 2: D2, 3: D3}[l] for l in range(level + 1, 4)) + D4 + TIP_R) if VP else 0.0
    out = [f'<body name="{name}" pos="0 {s*d:.4f} {z:.4f}">',
           f'<joint name="{name}_j" pos="0 {s*jy:.4f} 0" type="hinge" axis="1 0 0" range="-{RANGE[level]} {RANGE[level]}" '
           f'limited="true" stiffness="{k}" damping="0.0004" armature="2e-5" frictionloss="{fl}"/>',
           f'<geom type="box" size="{PAD_W*0.8:.4f} 0.0015 {span/2+0.002:.4f}" mass="{MASS[level]}" '
           f'rgba="{0.3+0.2*level:.1f} 0.4 0.8 1" contype="0" conaffinity="0"/>']
    for i, zc in enumerate((-span / 2, span / 2)):
        if level < 3:
            out += rocker_xml(level + 1, side, f"{name}_{i}", k, fl, zc)
        else:
            out.append(f'<geom name="{name}_t{i}" type="capsule" fromto="-{PAD_W} {s*D4:.4f} {zc:.4f} {PAD_W} {s*D4:.4f} {zc:.4f}" '
                       f'size="{TIP_R}" mass="0.0005" rgba="0.9 0.5 0.1 1" contype="0" conaffinity="0"/>')
    out.append('</body>')
    return out


PAD_DEPTH = D1 + D2 + D3 + D4 + TIP_R   # 25 mm from jaw face to front of tips (neutral)


def object_xml(obj):
    """Returns (body xml, centre height, half-width along y)."""
    if obj == "cyl_lying":       # screw tub lying on its side: R40, 1.2 kg
        R = 0.040
        g = f'<geom name="obj" type="cylinder" fromto="-0.04 0 0 0.04 0 0" size="{R}" mass="1.2" rgba="0.6 0.6 0.6 1"/>'
        return g, R, R
    if obj == "box_upright":     # screw tub as box 80x80x100, 1.2 kg
        g = '<geom name="obj" type="box" size="0.04 0.04 0.05" mass="1.2" rgba="0.6 0.6 0.6 1"/>'
        return g, 0.05, 0.04
    if obj == "box_tilted":      # same box rotated 25 deg about x (non-parallel faces)
        g = '<geom name="obj" type="box" size="0.04 0.035 0.035" euler="25 0 0" mass="1.2" rgba="0.6 0.6 0.6 1"/>'
        # half extent along y of a rotated rectangle
        a, b, th = 0.035, 0.035, math.radians(25)
        hy = a * math.cos(th) + b * math.sin(th)
        hz = a * math.sin(th) + b * math.cos(th)
        return g, hz, hy
    if obj == "sphere":          # R35, 0.5 kg
        R = 0.035
        g = f'<geom name="obj" type="sphere" size="{R}" mass="0.5" rgba="0.6 0.6 0.6 1"/>'
        return g, R, R
    if obj == "battery":         # AA-ish lying: R7.25, 23 g
        R = 0.00725
        g = f'<geom name="obj" type="cylinder" fromto="-0.025 0 0 0.025 0 0" size="{R}" mass="0.023" rgba="0.6 0.6 0.6 1"/>'
        return g, R, R
    raise ValueError(obj)


def build(pad="fractal", obj="cyl_lying", k=0.0, fl=0.0, mu=0.4):
    oxml, zc, hy = object_xml(obj)
    jaw_y0 = hy + PAD_DEPTH + 0.012          # 12 mm opening clearance per side
    hand_z = zc + 0.002
    tips_L, tips_R = [], []

    def pad_xml(side, tag):
        if pad == "fractal":
            xml = rocker_xml(1, side, f"{tag}r", k, fl)
            return xml
        # flat pad: rigid box whose face sits at PAD_DEPTH
        t = 0.004
        return [f'<geom name="{tag}flat" type="box" pos="0 {side*(PAD_DEPTH-t):.4f} 0" '
                f'size="{PAD_W} {t} 0.037" rgba="0.2 0.7 0.3 1" contype="0" conaffinity="0" mass="0.01"/>']

    body = []
    body.append(f'<body name="hand" pos="0 0 {hand_z:.4f}">')
    body.append('<joint name="lift" type="slide" axis="0 0 1" damping="50"/>')
    body.append('<geom type="box" size="0.03 0.08 0.005" pos="0 0 0.08" mass="0.4" contype="0" conaffinity="0" rgba="0.3 0.3 0.3 1"/>')
    for side, tag, ax in ((1, "L", "0 1 0"), (-1, "R", "0 -1 0")):
        body.append(f'<body name="jaw{tag}" pos="0 {-side*jaw_y0:.4f} 0">')
        body.append(f'<joint name="slide{tag}" type="slide" axis="{ax}" damping="20" range="-0.01 0.08" limited="true"/>')
        body.append(f'<geom type="box" size="0.012 0.004 0.045" pos="0 {-side*0.004:.4f} 0" mass="0.08" contype="0" conaffinity="0" rgba="0.4 0.4 0.4 1"/>')
        body += pad_xml(side, tag)
        body.append('</body>')
    body.append('</body>')

    xml = f"""
<mujoco model="fractal_pad">
  <compiler angle="degree"/>
  <option timestep="0.0004" gravity="0 0 -9.81" cone="elliptic" impratio="10" integrator="implicitfast"/>
  <worldbody>
    <geom name="floor" type="plane" size="0.5 0.5 0.01" rgba="0.9 0.9 0.9 1"/>
    {''.join(body)}
    <body name="object" pos="0 0 {zc+0.0005:.4f}">
      <freejoint name="objfree"/>
      {oxml}
    </body>
  </worldbody>
  <actuator>
    <motor name="fL" joint="slideL" gear="1" ctrllimited="true" ctrlrange="0 400"/>
    <motor name="fR" joint="slideR" gear="1" ctrllimited="true" ctrlrange="0 400"/>
    <position name="liftp" joint="lift" kp="30000" kv="0"/>
  </actuator>
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    # collision pairs: object-floor, every contact geom vs object
    return m, xml


def add_pairs(xml, mu):
    """Insert explicit contact pairs (object vs floor, object vs every tip/flat geom)."""
    m = mujoco.MjModel.from_xml_string(xml)
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) for i in range(m.ngeom)]
    contact_geoms = [n for n in names if n and ("_t" in n or "flat" in n)]
    pairs = ['<pair geom1="obj" geom2="floor" friction="0.5 0.5 0.005 0.0001 0.0001" condim="4"/>']
    for n in contact_geoms:
        pairs.append(f'<pair geom1="obj" geom2="{n}" friction="{mu} {mu} 0.005 0.0001 0.0001" condim="4" '
                     f'solref="0.003 1"/>')
    xml = xml.replace("</worldbody>", "</worldbody>\n  <contact>\n    " + "\n    ".join(pairs) + "\n  </contact>")
    return mujoco.MjModel.from_xml_string(xml), xml, contact_geoms


def run(pad, obj, F, k=0.0, fl=0.0, mu=0.4, lift=0.08, record=False):
    _, xml = build(pad, obj, k, fl, mu)
    m, xml, cg = add_pairs(xml, mu)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    oid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "object")
    hid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "hand")
    cg_ids = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n): n for n in cg}
    obj_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "obj")
    z_obj0 = d.xpos[oid][2]
    z_hand0 = d.xpos[hid][2]
    T_close, T_settle, T_lift, T_hold = 0.6, 0.4, 0.8, 0.6
    steps = int((T_close + T_settle + T_lift + T_hold) / m.opt.timestep)
    snap = None
    for i in range(steps):
        t = i * m.opt.timestep
        f = F * min(1.0, t / 0.3)
        d.ctrl[0] = f; d.ctrl[1] = f
        if t < T_close + T_settle:
            d.ctrl[2] = 0.0
        else:
            u = min(1.0, (t - T_close - T_settle) / T_lift)
            d.ctrl[2] = lift * (3 * u * u - 2 * u ** 3)   # smooth lift
        mujoco.mj_step(m, d)
        if record and snap is None and t >= T_close + T_settle + T_lift + 0.3:
            snap = measure(m, d, cg_ids, obj_gid)
        if not np.isfinite(d.qpos).all():
            return {"ok": False, "unstable": True}
    dz_obj = d.xpos[oid][2] - z_obj0
    dz_hand = d.xpos[hid][2] - z_hand0
    slip = dz_hand - dz_obj
    res = {"pad": pad, "obj": obj, "F": F, "dz_obj_mm": dz_obj * 1e3, "slip_mm": slip * 1e3,
           "ok": bool(dz_obj > 0.8 * lift and slip < 0.005)}
    if record:
        res.update(snap or measure(m, d, cg_ids, obj_gid))
    return res


def measure(m, d, cg_ids, obj_gid):
    """Contact count/forces on object, rocker joint angles, and pin (joint reaction) loads."""
    mujoco.mj_rnePostConstraint(m, d)
    f6 = np.zeros(6)
    contacts = []
    for i in range(d.ncon):
        c = d.contact[i]
        g = c.geom1 if c.geom1 != obj_gid else c.geom2
        if (c.geom1 == obj_gid or c.geom2 == obj_gid) and g in cg_ids:
            mujoco.mj_contactForce(m, d, i, f6)
            if f6[0] > 1e-3:
                contacts.append({"geom": cg_ids[g], "normal_N": float(f6[0]),
                                 "fric_N": float(np.hypot(f6[1], f6[2])),
                                 "n_world": [float(v) for v in c.frame[:3]]})
    pins = {}
    ang = {}
    for b in range(m.nbody):
        n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
        if n and (n.startswith("Lr") or n.startswith("Rr")):
            pins[n] = float(np.linalg.norm(d.cfrc_int[b][3:]))
            jid = m.body_jntadr[b]
            ang[n] = float(np.degrees(d.qpos[m.jnt_qposadr[jid]]))
    return {"n_contacts": len(contacts), "n_touching_geoms": len({c["geom"] for c in contacts}), "contacts": contacts, "pin_load_N": pins, "angles_deg": ang,
            "sum_normal_N": float(sum(c["normal_N"] for c in contacts))}


def min_force(pad, obj, mu=0.4, lo=1.0, hi=300.0, iters=11, k=0.0, fl=0.0):
    if not run(pad, obj, hi, k, fl, mu)["ok"]:
        return None
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if run(pad, obj, mid, k, fl, mu)["ok"]:
            hi = mid
        else:
            lo = mid
    return hi


def reset_test(k, fl, init_deg=18.0, T=0.6):
    """Pad hanging (finger pointing down, jaw open, no object): start with every rocker deflected,
    see how far it comes back.  Returns max |angle| (deg) after T seconds."""
    _, xml = build("fractal", "battery", k, fl)
    m, xml, _ = add_pairs(xml, 0.4)
    d = mujoco.MjData(m)
    rng = np.random.default_rng(0)
    hj = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
    for j in hj:
        d.qpos[m.jnt_qposadr[j]] = math.radians(init_deg) * rng.choice([-1, 1])
    # tilt the gravity so the pad is "finger pointing down & sideways" (worst case: gravity along z of pad)
    for i in range(int(T / m.opt.timestep)):
        d.ctrl[:] = 0
        mujoco.mj_step(m, d)
    return max(abs(math.degrees(d.qpos[m.jnt_qposadr[j]])) for j in hj)


if __name__ == "__main__":
    results = {}
    objs = ["cyl_lying", "box_upright", "box_tilted", "sphere", "battery"]
    # 1) minimum grip force to lift, fractal vs flat
    tab = []
    for obj in objs:
        row = {"obj": obj}
        for pad in ("flat", "fractal"):
            row[pad] = min_force(pad, obj)
        tab.append(row)
        print("minF", row, flush=True)
    results["min_force"] = tab
    # 2) detailed snapshot at a fixed 40 N grip (heavy cylinder), fractal and flat
    snaps = {}
    for pad in ("flat", "fractal"):
        for obj in ("cyl_lying", "box_tilted"):
            snaps[f"{pad}_{obj}"] = run(pad, obj, 40.0, record=True)
            s = snaps[f"{pad}_{obj}"]
            print("snap", pad, obj, "ok", s.get("ok"), "contacts", s.get("n_contacts"), "geoms", s.get("n_touching_geoms"),
                  "sumN", round(s.get("sum_normal_N", 0), 1), flush=True)
    results["snap40"] = snaps
    # 3) reset: stiffness sweep with joint friction (printed arc joint)
    rs = []
    for fl in (0.0, 0.0005, 0.001):
        for k in (0.0, 0.002, 0.005, 0.01, 0.02, 0.05):
            rs.append({"k_Nm_per_rad": k, "frictionloss_Nm": fl, "residual_deg": reset_test(k, fl)})
            print("reset", rs[-1], flush=True)
    results["reset"] = rs
    # 4) does the reset stiffness hurt grasping? min force vs k (cylinder)
    kk = []
    for k in (0.0, 0.01, 0.05, 0.2):
        kk.append({"k": k, "minF_cyl": min_force("fractal", "cyl_lying", k=k, fl=0.0005)})
        print("k-effect", kk[-1], flush=True)
    results["k_effect"] = kk
    with open(os.path.join(OUT, "results.json"), "w", encoding="utf-8") as f:
        json.dump(results, f, indent=1, ensure_ascii=False)
    print("done")
