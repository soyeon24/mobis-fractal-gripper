"""one-off patch (user correction): half-moons sit side by side across the finger WIDTH and rock left-right about the
finger's long axis.  (v2 had them along the finger length.)  + extension tendon for active opening, stiffer return springs."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
p = os.path.join(HERE, "hand.py")
s = open(p, encoding="utf-8").read()


def rep(old, new_):
    global s
    assert old in s, old[:70]
    s = s.replace(old, new_)


i0 = s.index("MESH = {}"); i1 = s.index("def finger_xml(")
s = s[:i0] + r'''MESH = {}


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


''' + s[i1:]

rep('''    yc = [R + 0.004 for R in P["R1"]]
    pads = [pad_xml(f"{n}r1", -L1 / 2, P["R1"][0], P["r2"][0], yc[0], bits, fractal),
            pad_xml(f"{n}r2", -L2 / 2, P["R1"][1], P["r2"][1], yc[1], bits, fractal),
            pad_xml(f"{n}r3", -L3 / 2 + 0.001, P["R1"][2], P["r2"][2], yc[2], bits, fractal)]''',
    '''    yc = [P["R1"] + 0.004] * 3
    pads = [pad_xml(f"{n}r1", -L1 / 2, P["Lpad"][0], yc[0], bits, fractal),
            pad_xml(f"{n}r2", -L2 / 2, P["Lpad"][1], yc[1], bits, fractal),
            pad_xml(f"{n}r3", -L3 / 2 + 0.001, P["Lpad"][2], yc[2], bits, fractal)]''')
rep('''    w=0.018, tb=0.008,             # finger width, bone thickness''', '''    w=0.034, tb=0.008,             # finger width (= big half-moon diameter + walls), bone thickness''')
rep('''    R1=(0.016, 0.012, 0.010),      # big half-moon radius per phalanx (= pad half length = pad depth)
    r2=(0.0070, 0.0052, 0.0043),   # small half-moon radius''', '''    R1=0.014, r2=0.0062,           # big / small half-moon radius (same cross-section on every phalanx)
    Lpad=(0.036, 0.024, 0.019),    # half-moon length along the finger on proximal / middle / distal
    r_ext=0.006, F_ext=20.0,       # extension tendon moment arm and force (active opening)''')
rep('''    dx=0.020,                      # half spacing of two fingers on the same side''', '''    dx=0.022,                      # half spacing of two fingers on the same side''')
rep('''    k=(0.02, 0.03, 0.04),          # extension return stiffness [N m/rad]''', '''    k=(0.04, 0.06, 0.08),          # extension return stiffness [N m/rad] (x2: v2 fingers sagged 5 deg under gravity)''')
rep('''    Lmax = sum(P["r_arm"][k] * P["rng"][k][1] for k in range(3))''', '''    Lmax = sum(P["r_arm"][k] * P["rng"][k][1] for k in range(3))
    ecoef = "".join(f'<joint joint="{j[k]}" coef="{-P["r_ext"]*share[i]:.6f}"/>' for i, j in enumerate(fj) for k in range(3))''')
rep('''  <tendon><fixed name="flex">{coef}</fixed></tendon>''', '''  <tendon><fixed name="flex">{coef}</fixed><fixed name="ext">{ecoef}</fixed></tendon>''')
rep('''    <position name="sway" joint="sway" kp="6000" ctrlrange="-0.1 0.1"/>''', '''    <position name="sway" joint="sway" kp="6000" ctrlrange="-0.1 0.1"/>
    <motor name="ext" tendon="ext" ctrlrange="0 60"/>''')
open(p, "w", encoding="utf-8").write(s)

p2 = os.path.join(HERE, "run_hand2.py")
r = open(p2, encoding="utf-8").read()
a = '''            L = max(0.0, L - H.P["v_t"] * dt); d.ctrl[aF] = L'''
b = '''            L = max(0.0, L - H.P["v_t"] * dt); d.ctrl[aF] = L
            if ext: d.ctrl[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "ext")] = H.P["F_ext"]'''
assert a in r; r = r.replace(a, b)
r = r.replace('''def cycle(nf, reset_torque=0.00135, F=60.0, obj="cylinder_d60", tag="H8"):''', '''def cycle(nf, reset_torque=0.00135, F=60.0, obj="cylinder_d60", tag="H8", ext=True):''')
r = r.replace('''rec = dict(exp="cycle", tag=tag, nf=nf, obj=obj, F=F, reset_torque_mNm=reset_torque * 1e3)''', '''rec = dict(exp="cycle", tag=tag, nf=nf, obj=obj, F=F, reset_torque_mNm=reset_torque * 1e3, extension_tendon=ext)''')
a = '''            for rt in (0.0, 0.00135):
                r = cycle(nf, rt, obj=obj)'''
b = '''            for rt, ext in ((0.00135, False), (0.0, True), (0.00135, True)):
                r = cycle(nf, rt, obj=obj, ext=ext)'''
assert a in r; r = r.replace(a, b)
r = r.replace('"f0r3_b"', '"f0r3_b"')
open(p2, "w", encoding="utf-8").write(r)
print("patched")
