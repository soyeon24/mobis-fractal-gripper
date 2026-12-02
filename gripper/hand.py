"""
Part B. Whole hand: identical tendon-driven underactuated finger modules + fractal (whippletree) contact pads.
  - 2 / 3 / 4 finger layouts built from the same finger module (palm only offers different mounting slots)
  - one flexion tendon shared by all joints of all fingers (ideal whippletree differential), current(force)-limited
  - pads: proximal 2-level (4 contact bars), middle 1-level (2), distal 1-level (2) + nail.  rocker hinge = contact face
  - pad="fractal" (rockers free) or "rigid" (same geometry, rockers locked) as the baseline
World z up, table at z=0, hand comes from above.  Every trial is appended to results/hand_runs.jsonl (failures too).
"""
import json, math, os, sys, time
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results"); MODELS = os.path.join(HERE, "models"); FIGS = os.path.join(HERE, "figures")
RUNLOG = os.path.join(OUT, "hand_runs.jsonl")

P = dict(
    L=(0.045, 0.030, 0.025),       # phalanx lengths
    w=0.034, tb=0.008,             # finger width (= big half-moon diameter + walls), bone thickness
    R1=0.014, r2=0.0062,           # big / small half-moon radius (same cross-section on every phalanx)
    Lpad=(0.036, 0.024, 0.019),    # half-moon length along the finger on proximal / middle / distal
    r_ext=0.006, F_ext=20.0,       # extension tendon moment arm and force (active opening)
    mu_s=0.2,                      # sliding friction of a half-moon in its socket (printed plastic on plastic)
    D=0.080,                       # distance between opposed MCP axes (narrow palm: pads meet the object flat, N1)
    dx=0.022,                      # half spacing of two fingers on the same side
    q_open=-0.50,                  # MCP rest angle: fingers splay outward (-29 deg) and wrap inward
    r_arm=(0.012, 0.009, 0.006),   # tendon moment arms MCP / PIP / DIP
    k=(0.04, 0.10, 0.16),          # return stiffness MCP<PIP<DIP [N m/rad]: finger stays straight until its pads touch (T1)
    rng=((-0.70, 1.57), (0.0, 1.75), (0.0, 1.40)),
    rock_lim=0.26, rock_fl=0.0003,
    F_max=100.0,                   # usable tendon force of the flexion motor [N] (XL430 class, 6 mm spool, ~45 % stall)
    v_t=0.036,                     # tendon speed [m/s] (57 rpm on a 6 mm spool)
    mu=0.5, dt=0.0005,
)
LF = sum(P["L"])


def layout(nf, lay3="radial"):
    """(base x, base y, yaw, collision group, force share).  identical finger modules, only the palm slots differ."""
    D, dx = P["D"], P["dx"]
    if nf == 2: return [(0, D / 2, 0.0, 0, .5), (0, -D / 2, math.pi, 1, .5)]
    if nf == 3 and lay3 == "opposed":      # 2+1 interdigitated (v1): thumb passes between the two fingers
        return [(0, D / 2, 0.0, 0, .5), (dx, -D / 2, math.pi, 1, .25), (-dx, -D / 2, math.pi, 1, .25)]
    if nf == 3:                            # 120 deg radial: all fingertips meet at the centre
        out = []
        for g, az in enumerate((90.0, 210.0, 330.0)):
            a = math.radians(az); out.append((D / 2 * math.cos(a), D / 2 * math.sin(a), a - math.pi / 2, g, 1 / 3))
        return out
    if nf == 4: return [(dx, D / 2, 0.0, 0, .25), (-dx, D / 2, 0.0, 0, .25), (dx, -D / 2, math.pi, 1, .25), (-dx, -D / 2, math.pi, 1, .25)]
    raise ValueError(nf)


BITS = {0: 'contype="1" conaffinity="62"', 1: 'contype="8" conaffinity="55"', 2: 'contype="32" conaffinity="31"'}
OBJ_BITS = 'contype="2" conaffinity="61"'


MESH = {}


def _mesh(name, pts2d, length):
    """extrude a convex (x, y) polygon along z (finger length) -> inline MuJoCo mesh asset."""
    if name not in MESH:
        v = [(x, y, z) for z in (-length / 2, length / 2) for (y, x) in pts2d]
        MESH[name] = f'<mesh name="{name}" vertex="' + " ".join(f"{c:.5f}" for p in v for c in p) + '"/>'
    return name


def halfmoon(R, y0, length, tag):
    """half disc: arc centre at the origin on the contact plane, body on +y, flat face recessed by y0."""
    a0 = math.asin(min(1.0, y0 / R))
    pts = [(R * math.sin(a0 + (math.pi - 2 * a0) * k / 14), R * math.cos(a0 + (math.pi - 2 * a0) * k / 14)) for k in range(15)]
    return _mesh(f"hm_{tag}_{int(R*1e5)}_{int(length*1e4)}", pts, length)


def pad_xml(pre, zc, Lpad, yc, bits, fractal):
    """half-moon fractal pad (Fractal Vise shape), LEFT-RIGHT: one big half-moon in a socket of the phalanx, two small
    half-moons side by side (across the finger width) in sockets of the big one.  all of them rock about the finger's
    long axis (z).  every arc centre lies on the contact plane.  small ones carry two rounded lips (the notch edges)."""
    R1, r2 = P["R1"], P["r2"]; rl = 0.0015; jn = []
    sc = Lpad / 0.036

    def joint(name, R, lim):
        if not fractal: return ""
        jn.append((name, R))
        return (f'<joint name="{name}" type="hinge" axis="0 0 1" range="{-lim} {lim}" frictionloss="{P["rock_fl"]}" '
                f'solreffriction="0.002 1" damping="2e-4" armature="2e-6" solreflimit="0.004 1"/>')

    big = halfmoon(R1, 0.0025, Lpad, "big"); sm = halfmoon(r2, 0.0012, Lpad, "sm")
    x = (f'<body pos="0 {-yc:.5f} {zc:.5f}"><body name="{pre}_b">{joint(pre, R1, P["rock_lim"])}'
         f'<geom type="mesh" mesh="{big}" mass="{0.004*sc:.5f}" rgba="0.62 0.64 0.68 1" {bits}/>')
    for sg, nm in ((-1, "a"), (1, "b")):
        x += (f'<body name="{pre}{nm}_b" pos="{sg*R1/2:.5f} 0 0">{joint(pre+nm, r2, 0.35)}'
              f'<geom type="mesh" mesh="{sm}" mass="{0.0008*sc:.5f}" rgba="0.80 0.82 0.86 1" {bits}/>')
        for s2 in (-1, 1):
            xx = s2 * (r2 - rl); h = Lpad / 2 - rl - 0.001
            x += (f'<geom type="capsule" fromto="{xx:.5f} {rl:.5f} {-h:.5f} {xx:.5f} {rl:.5f} {h:.5f}" '
                  f'size="{rl}" mass="0.0002" rgba="0.25 0.25 0.28 1" {bits}/>')
        x += "</body>"
    return x + "</body></body>", jn


def finger_xml(i, bx, by, yaw, side, fractal, kscale=1.0):
    L1, L2, L3 = P["L"]; w, tb = P["w"], P["tb"]
    bits = BITS[side]; n = f"f{i}"
    yc = [P["R1"] + 0.004] * 3
    pads = [pad_xml(f"{n}r1", -L1 / 2, P["Lpad"][0], yc[0], bits, fractal),
            pad_xml(f"{n}r2", -L2 / 2, P["Lpad"][1], yc[1], bits, fractal),
            pad_xml(f"{n}r3", -L3 / 2 + 0.001, P["Lpad"][2], yc[2], bits, fractal)]
    rock = pads[0][1] + pads[1][1] + pads[2][1]

    def bone(L, y_c):        # phalanx housing: holds the socket, palmar face 2 mm behind the contact plane
        y0, y1 = -y_c + 0.002, tb / 2
        return (f'<geom type="box" size="{w/2:.4f} {(y1-y0)/2:.5f} {L/2-0.0015:.5f}" pos="0 {(y0+y1)/2:.5f} {-L/2:.5f}" mass="0.010" '
                f'rgba="0.30 0.32 0.36 1" {bits}/>')

    def jt(nm, j):
        ref = P["q_open"] if j == 0 else 0.0
        return (f'<joint name="{n}{nm}" type="hinge" axis="-1 0 0" range="{P["rng"][j][0]} {P["rng"][j][1]}" '
                f'stiffness="{P["k"][j]*kscale}" springref="{ref}" damping="0.004" armature="3e-5"/>')

    y3 = yc[2]
    nail = (f'<geom type="box" size="{w/2-0.002:.4f} 0.0006 0.003" pos="0 {-y3+0.0006:.5f} {-L3-0.001:.5f}" mass="0.0005" '
            f'rgba="0.2 0.2 0.22 1" {bits}/>'
            f'<geom type="capsule" fromto="{-w/2+0.004:.4f} {-y3/2:.4f} {-L3:.4f} {w/2-0.004:.4f} {-y3/2:.4f} {-L3:.4f}" '
            f'size="0.004" mass="0.001" rgba="0.30 0.32 0.36 1" {bits}/>')
    x = (f'<body name="{n}" pos="{bx:.4f} {by:.4f} 0" euler="0 0 {yaw:.5f}">'
         f'<body name="{n}p1">{jt("mcp",0)}{bone(L1, yc[0])}{pads[0][0]}'
         f'<body name="{n}p2" pos="0 0 {-L1}">{jt("pip",1)}{bone(L2, yc[1])}{pads[1][0]}'
         f'<body name="{n}p3" pos="0 0 {-L2}">{jt("dip",2)}{bone(L3, yc[2])}{pads[2][0]}{nail}'
         f'</body></body></body></body>')
    return x, [f"{n}mcp", f"{n}pip", f"{n}dip"], rock


def build(nf=2, pad="fractal", obj=None, mu=None, z_wrist=None, split="side", kmatch=True, lay3="radial"):
    mu = P["mu"] if mu is None else mu
    fingers = layout(nf, lay3); fx = ""; fj = []; rock = []
    share = [1.0 / nf if split == "equal" else f[4] for f in fingers]
    for i, (bx, by, yaw, side, _) in enumerate(fingers):
        ks = share[i] / min(share) if (split == "side" and kmatch) else 1.0
        x, j, r = finger_xml(i, bx, by, yaw, side, pad == "fractal", ks); fx += x; fj.append(j); rock += r
    zw = LF + 0.008 if z_wrist is None else z_wrist      # fingertips clear the table by 4 mm even when vertical
    # whippletree shares. "equal": every finger gets F/nf (v1, failed for 2+1 layout). "side": each side gets F/2.
    coef = "".join(f'<joint joint="{j[k]}" coef="{P["r_arm"][k]*share[i]:.6f}"/>' for i, j in enumerate(fj) for k in range(3))
    Lmax = sum(P["r_arm"][k] * P["rng"][k][1] for k in range(3))
    L0 = P["r_arm"][0] * P["q_open"]; Lmin = P["r_arm"][0] * P["rng"][0][0]      # tendon length at the open pose / fully open
    ecoef = "".join(f'<joint joint="{j[k]}" coef="{-P["r_ext"]*share[i]:.6f}"/>' for i, j in enumerate(fj) for k in range(3))
    oxml, oasset = (obj["xml"], obj.get("asset", "")) if obj else ("", "")
    xml = f"""
<mujoco model="hand{nf}_{pad}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{P['dt']}" cone="elliptic" impratio="10" integrator="implicitfast"><flag multiccd="enable"/></option>
  <visual><global offwidth="1280" offheight="960"/><quality shadowsize="2048"/></visual>
  <default>
    <geom condim="4" friction="{mu} 0.003 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
  </default>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.93 0.93 0.93" rgb2="0.86 0.86 0.86" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="6 6"/>{oasset}{"".join(MESH.values())}
  </asset>
  <worldbody>
    <light pos="0.2 -0.3 0.6" dir="-0.3 0.4 -1" diffuse="0.9 0.9 0.9"/><light pos="-0.3 0.3 0.5" dir="0.3 -0.3 -1" diffuse="0.4 0.4 0.4"/>
    <camera name="front" pos="0.38 0.0 0.16" xyaxes="0 1 0 -0.25 0 1"/>
    <camera name="iso" pos="0.30 -0.24 0.24" xyaxes="0.62 0.78 0 -0.35 0.28 0.9"/>
    <camera name="track" mode="targetbody" target="wrist" pos="0.22 -0.20 0.20"/>
    <geom name="table" type="plane" size="0.4 0.4 0.01" material="grid" friction="0.5 0.003 0.0001" contype="4" conaffinity="43"/>
    <body name="wrist" pos="0 0 {zw:.5f}" gravcomp="1">
      <joint name="lift" type="slide" axis="0 0 1" damping="60"/>
      <joint name="sway" type="slide" axis="0 1 0" damping="60"/>
      <geom name="palm" type="box" size="{P['D']/2+0.004:.4f} {P['D']/2+0.008:.4f} 0.006" pos="0 0 0.014" mass="0.4"
            rgba="0.35 0.37 0.42 1" contype="16" conaffinity="2"/>
      {fx}
    </body>
    {oxml}
  </worldbody>
  <tendon><fixed name="flex">{coef}</fixed><fixed name="ext">{ecoef}</fixed></tendon>
  <actuator>
    <position name="flex" tendon="flex" kp="20000" forcerange="0 {P['F_max']}" ctrlrange="{Lmin:.5f} {Lmax:.5f}"/>
    <position name="lift" joint="lift" kp="6000" ctrlrange="-0.05 0.3"/>
    <position name="sway" joint="sway" kp="6000" ctrlrange="-0.1 0.1"/>
    <motor name="ext" tendon="ext" ctrlrange="0 60"/>
  </actuator>
</mujoco>"""
    return xml, dict(fj=fj, rock=[r[0] for r in rock], rock_R=[r[1] for r in rock], Lmax=Lmax, L0=L0, zw=zw, nf=nf)


# ----------------------------------------------------------------------------------------------- objects
def O(name, cls, geoms, mass, z0, brk=None, asset="", extra=""):
    return dict(name=name, cls=cls, mass=mass, brk=brk, asset=asset, z0=z0,
                xml=f'<body name="obj" pos="0 0 {z0:.5f}"><freejoint name="objj"/>{geoms}</body>{extra}')


def obj_cyl(r=0.03, h=0.08, mass=0.3, name="cylinder_d60"):
    return O(name, "rigid", f'<geom name="og" type="cylinder" size="{r} {h/2}" mass="{mass}" rgba="0.2 0.5 0.85 1" {OBJ_BITS}/>', mass, h / 2 + 0.001)


def obj_box(sx=0.05, sy=0.05, sz=0.06, mass=0.25, name="box_50", yaw=0.0):
    return O(name, "rigid", f'<geom name="og" type="box" size="{sx/2} {sy/2} {sz/2}" euler="0 0 {yaw}" mass="{mass}" rgba="0.2 0.5 0.85 1" {OBJ_BITS}/>', mass, sz / 2 + 0.001)


def obj_sphere(r=0.025, mass=0.15, name="sphere_d50", brk=None, cls="rigid"):
    return O(name, cls, f'<geom name="og" type="sphere" size="{r}" mass="{mass}" rgba="0.2 0.5 0.85 1" {OBJ_BITS}/>', mass, r + 0.001, brk)


def obj_battery():
    return O("battery_AA", "rigid", f'<geom name="og" type="cylinder" size="0.007 0.025" euler="0 1.5708 0" mass="0.023" rgba="0.2 0.5 0.85 1" {OBJ_BITS}/>', 0.023, 0.008)


def obj_egg():
    return O("egg", "brittle", f'<geom name="og" type="ellipsoid" size="0.028 0.022 0.022" mass="0.06" rgba="0.95 0.9 0.8 1" {OBJ_BITS}/>', 0.06, 0.023, brk=25.0)


def obj_bulb():
    return obj_sphere(0.03, 0.03, "glass_bulb_d60", brk=10.0, cls="brittle")


def obj_sponge():
    return O("sponge", "soft", f'<geom name="og" type="box" size="0.03 0.0225 0.02" mass="0.015" solref="0.03 1" solmix="50" rgba="0.95 0.8 0.3 1" {OBJ_BITS}/>', 0.015, 0.021)


def obj_wedge():
    v = []
    for x in (-0.025, 0.025):
        v += [(x, -0.030, -0.0275), (x, 0.030, -0.0275), (x, -0.015, 0.0275), (x, 0.015, 0.0275)]
    a = '<mesh name="wedge" vertex="' + " ".join(f"{c:.4f}" for p in v for c in p) + '"/>'
    return O("wedge_taper", "rigid", f'<geom name="og" type="mesh" mesh="wedge" mass="0.2" rgba="0.2 0.5 0.85 1" {OBJ_BITS}/>', 0.2, 0.029, asset=a)


def obj_random(seed):
    rs = np.random.RandomState(seed)
    ax = rs.uniform(0.016, 0.034, 3); pts = rs.normal(size=(14, 3)); pts /= np.linalg.norm(pts, axis=1)[:, None]
    pts *= ax * rs.uniform(0.75, 1.0, (14, 1))
    mass = float(rs.uniform(0.05, 0.30))
    a = f'<mesh name="rnd{seed}" vertex="' + " ".join(f"{c:.5f}" for p in pts for c in p) + '"/>'
    return O(f"random_{seed:02d}", "unknown", f'<geom name="og" type="mesh" mesh="rnd{seed}" mass="{mass:.3f}" rgba="0.55 0.35 0.75 1" {OBJ_BITS}/>',
             mass, float(ax[2]) + 0.004, asset=a)


def obj_cable(nseg=14, seg=0.015, rad=0.004, mass=0.06, kb=0.002):
    """harness proxy: capsule chain along x with elastic ball joints, lying on the table across the closing direction."""
    m1 = mass / nseg; x0 = -nseg * seg / 2
    g = lambda nm: f'<geom name="{nm}" type="capsule" fromto="0 0 0 {seg} 0 0" size="{rad}" mass="{m1:.5f}" rgba="0.1 0.1 0.1 1" {OBJ_BITS}/>'
    x = f'<body name="cab0" pos="{x0:.4f} 0 {rad+0.001:.4f}"><freejoint name="objj"/>{g("cg0")}'
    for i in range(1, nseg):
        nm = "obj" if i == nseg // 2 else f"cab{i}"
        x += f'<body name="{nm}" pos="{seg} 0 0"><joint type="ball" stiffness="{kb}" damping="0.0003"/>{g(f"cg{i}")}'
    x += "</body>" * nseg
    return dict(name="cable_harness_d8", cls="cable", mass=mass, brk=None, asset="", z0=rad + 0.001, xml=x)


OBJECTS = {
    "cylinder_d60": obj_cyl, "box_50": obj_box, "sphere_d50": obj_sphere, "battery_AA": obj_battery,
    "wedge_taper": obj_wedge, "screw_tub_1.2kg": lambda: obj_cyl(0.0375, 0.07, 1.2, "screw_tub_1.2kg"),
    "sponge": obj_sponge, "cable_harness_d8": obj_cable, "egg": obj_egg, "glass_bulb_d60": obj_bulb,
}


def log(rec):
    with open(RUNLOG, "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, ensure_ascii=False, default=float) + "\n")


def render(m, d, path, cam="track"):
    r = mujoco.Renderer(m, 960, 1280); r.update_scene(d, camera=cam)
    from PIL import Image
    Image.fromarray(r.render()).save(path); r.close()


def run_grasp(obj, nf=2, pad="fractal", F=40.0, mu=None, tag="", lift=0.08, shake=True, mode="rigid_wrist", split="side",
              snap=None, quiet=True, save_xml=None, snap_close=None, press_k=100.0, press_d=0.04, kmatch=True, lay3="radial", mu_s=None, align=True):
    """approach(open) -> close with constant tendon tension F -> lift 80 mm -> sway shake -> hold. returns record."""
    o = obj if isinstance(obj, dict) else OBJECTS[obj]()
    xml, g = build(nf, pad, o, mu, split=split, kmatch=kmatch, lay3=lay3)
    rec = dict(exp="grasp", ver="v4b", tag=tag, split=split, kmatch=kmatch, lay3=lay3 if nf == 3 else None, obj=o["name"], cls=o["cls"], mass=o["mass"], nf=nf, pad=pad, F=F,
               mu=P["mu"] if mu is None else mu, mode=mode, press_k=press_k, press_d=press_d)
    try:
        m = mujoco.MjModel.from_xml_string(xml)
    except Exception as e:
        rec.update(ok=False, fail=f"model build error: {e}"[:300]); log(rec); return rec
    if save_xml:
        with open(save_xml, "w", encoding="utf-8") as f: f.write(xml)
    d = mujoco.MjData(m)
    for f in g["fj"]:                            # start in the open rest pose (v1/v2 started with vertical fingers)
        d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f[0])]] = P["q_open"]
    A = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
    aF, aL, aS = A("flex"), A("lift"), A("sway")
    ob = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")
    wr = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "wrist")
    objbodies = {b for b in range(m.nbody) if m.body(b).name == "obj" or m.body(b).name.startswith("cab")}
    hand_geoms = {gi for gi in range(m.ngeom) if m.geom_bodyid[gi] != 0 and m.geom_bodyid[gi] not in objbodies}
    rock_adr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, r)] for r in g["rock"]]
    m.actuator_forcerange[aF] = [0.0, F]
    mu_s = P["mu_s"] if mu_s is None else mu_s; rec["mu_s"] = mu_s
    rock_dof = [m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, r)] for r in g["rock"]]
    rock_body = {m.jnt_bodyid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, r)]: k for k, r in enumerate(g["rock"])}
    geom_rock = {}                               # hand geom -> indices of the half-moons that carry its load
    for gi in hand_geoms:
        b = m.geom_bodyid[gi]; lst = []
        while b > 0:
            if b in rock_body: lst.append(rock_body[b])
            b = m.body_parentid[b]
        if lst: geom_rock[gi] = lst
    rock_R = np.array(g["rock_R"]) if g["rock"] else np.zeros(0)
    fric_max = 0.0
    dt = m.opt.timestep
    if align and o["cls"] == "unknown":          # object settles first, then the arm centres the hand on it (vision)
        jl = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "lift")]
        d.qpos[jl] = 0.25; d.ctrl[aL] = 0.25; d.ctrl[aF] = g["L0"]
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
    T_set, T_lift, T_shake, T_hold = 0.4, lift / 0.10, (1.0 if shake else 0.0), 0.5
    t_close_max = (g["Lmax"] - g["L0"]) / P["v_t"] + 0.6
    lift_dof = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "lift")]
    if mode == "table_follow":                   # compliant wrist: fingertips press on and slide along the table
        m.actuator_gainprm[aL, 0] = press_k; m.actuator_biasprm[aL, 1] = -press_k; m.dof_damping[lift_dof] = 6.0
    phase = "settle"; t_ph = 0.0; Lcmd = g["L0"]; z_cmd = 0.0; t_close = None; d.ctrl[aF] = Lcmd
    peak = 0.0; ncon_hold = 0; z_obj0 = None; z_at_lift = None; rel0 = None; slip = 0.0; still = 0
    rock_max = 0.0; f_hist = []
    nsteps = int((T_set + t_close_max + T_lift + T_shake + T_hold) / dt) + 10
    t_lift0 = None
    for i in range(nsteps):
        t = i * dt
        if phase == "settle":
            if mode == "table_follow": d.ctrl[aL] = -press_d
            if t >= T_set:
                phase = "close"; t_ph = t; z_obj0 = d.xpos[ob][2]; quat0 = d.xquat[ob].copy()
        elif phase == "close":
            Lcmd = min(g["Lmax"], Lcmd + P["v_t"] * dt); d.ctrl[aF] = Lcmd
            v = abs(d.ten_velocity[0])
            still = still + 1 if (d.actuator_force[aF] > 0.95 * F and v < 0.002) or Lcmd >= g["Lmax"] else 0
            if (still > 0.08 / dt and t - t_ph > 0.15) or t - t_ph > t_close_max:
                t_close = t - t_ph; phase = "lift"; t_ph = t
                if snap_close: render(m, d, snap_close, "front")
                if mode == "table_follow":
                    m.actuator_gainprm[aL, 0] = 6000.0; m.actuator_biasprm[aL, 1] = -6000.0; m.dof_damping[lift_dof] = 60.0
                    z_cmd = d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "lift")]]
                z_base = z_cmd
        elif phase == "lift":
            z_cmd = z_base + min(lift, 0.10 * (t - t_ph)); d.ctrl[aL] = z_cmd
            if t - t_ph >= T_lift:
                phase = "shake"; t_ph = t; z_at_lift = d.xpos[ob][2]; rel0 = d.xpos[ob] - d.xpos[wr]
        elif phase == "shake":
            if shake: d.ctrl[aS] = 0.015 * math.sin(2 * math.pi * 2.0 * (t - t_ph))
            if t - t_ph >= T_shake: phase = "hold"; t_ph = t; d.ctrl[aS] = 0.0
        elif phase == "hold":
            if t - t_ph >= T_hold: break
        mujoco.mj_step(m, d)
        if not np.isfinite(d.qpos).all() or np.abs(d.qvel).max() > 1e4:
            rec.update(ok=False, fail=f"numerical instability in phase {phase}"); log(rec); return rec
        if phase != "settle" and i % 2 == 0:
            n_h = 0; load = np.zeros(len(rock_dof))
            for c in range(d.ncon):
                con = d.contact[c]
                g1, g2 = con.geom1, con.geom2
                hg = g1 if g1 in geom_rock else (g2 if g2 in geom_rock else None)
                b1, b2 = m.geom_bodyid[g1], m.geom_bodyid[g2]
                isobj = (b1 in objbodies) != (b2 in objbodies) and (g1 in hand_geoms or g2 in hand_geoms)
                if hg is None and not isobj: continue
                f6 = np.zeros(6); mujoco.mj_contactForce(m, d, c, f6)
                if hg is not None:
                    for k in geom_rock[hg]: load[k] += f6[0]
                if isobj:
                    if f6[0] > 0.01: n_h += 1
                    peak = max(peak, f6[0])
            if rock_dof:                         # half-moon in a socket: friction torque = mu_s * load * arc radius
                tf = P["rock_fl"] + mu_s * rock_R * load
                m.dof_frictionloss[rock_dof] = tf; fric_max = max(fric_max, float(tf.max()))
            if phase == "hold": ncon_hold = n_h
            if rock_adr: rock_max = max(rock_max, float(np.abs(d.qpos[rock_adr]).max()))
        if snap and phase == "hold" and t - t_ph > 0.3 and snap != "done":
            render(m, d, snap); snap = "done"
    zf = d.xpos[ob][2]; rise = zf - (z_obj0 if z_obj0 is not None else 0.0)
    rel = d.xpos[ob] - d.xpos[wr]
    drop = float(np.linalg.norm(rel - rel0)) if rel0 is not None else None
    rec.update(t_close_s=None if t_close is None else round(t_close, 3), rise_mm=round(rise * 1e3, 1),
               rise_after_lift_mm=None if z_at_lift is None else round((z_at_lift - z_obj0) * 1e3, 1),
               shift_in_hand_mm=None if drop is None else round(drop * 1e3, 1), peak_contact_N=round(peak, 2),
               n_contacts_hold=ncon_hold, rocker_max_deg=round(math.degrees(rock_max), 1),
               tendon_force_N=round(float(d.actuator_force[aF]), 1), socket_friction_max_mNm=round(fric_max * 1e3, 1))
    try:                                         # how much the grasp turned the object (deg)
        qi = np.zeros(4); mujoco.mju_negQuat(qi, quat0); qr = np.zeros(4); mujoco.mju_mulQuat(qr, d.xquat[ob], qi)
        rec["obj_rot_deg"] = round(math.degrees(2 * math.acos(min(1.0, abs(qr[0])))), 1)
    except Exception: pass
    fail = None
    lifted = z_at_lift is not None and (z_at_lift - z_obj0) > 0.75 * lift
    if o["brk"] is not None and peak > o["brk"]: fail = f"crushed: peak contact {peak:.1f} N > break limit {o['brk']} N"
    elif not lifted and (z_at_lift is None or (z_at_lift - z_obj0) < 0.01): fail = "not picked up (object stayed on the table)"
    elif not lifted: fail = f"slipped out during lift (rose only {(z_at_lift - z_obj0)*1e3:.0f} mm)"
    elif rise < 0.75 * lift: fail = "dropped during shake/hold"
    elif drop is not None and drop > 0.025: fail = f"slid {drop*1e3:.0f} mm inside the hand during shake (unstable hold)"
    rec["ok"] = fail is None
    if fail: rec["fail"] = fail
    log(rec)
    if not quiet: show(rec)
    return rec


def show(r):
    print(f"{r['obj']:18s} nf={r['nf']} {r['pad']:7s} F={r['F']:5.1f} mu={r['mu']} {r.get('mode',''):12s} "
          f"close={r.get('t_close_s')} rise={r.get('rise_mm')} shift={r.get('shift_in_hand_mm')} peak={r.get('peak_contact_N')} "
          f"ncon={r.get('n_contacts_hold')} rock={r.get('rocker_max_deg')} ok={r['ok']} {r.get('fail','')}")


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "smoke"
    t0 = time.time()
    if which == "smoke":
        for nf in (2, 3, 4):
            xml, g = build(nf, "fractal", OBJECTS["cylinder_d60"]())
            with open(os.path.join(MODELS, f"hand_{nf}finger_fractal.xml"), "w", encoding="utf-8") as f: f.write(xml)
            m = mujoco.MjModel.from_xml_string(xml)
            print(f"nf={nf}: nq={m.nq} nv={m.nv} ngeom={m.ngeom} rockers={len(g['rock'])} Lmax={g['Lmax']*1e3:.1f}mm wrist z={g['zw']*1e3:.1f}mm")
        for pad in ("fractal", "rigid"):
            run_grasp("cylinder_d60", 2, pad, 40.0, tag="smoke", quiet=False, snap=os.path.join(FIGS, f"smoke_{pad}.png"))
    print("elapsed", round(time.time() - t0, 1), "s")
