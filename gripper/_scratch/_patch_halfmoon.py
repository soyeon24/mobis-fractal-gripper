"""one-off patch: bar pads -> nested half-moon pads (Fractal Vise shape) + load dependent socket friction."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
s = open(os.path.join(HERE, "hand.py"), encoding="utf-8").read()
i0 = s.index("def pad_xml("); i1 = s.index("def build(")
new = r'''MESH = {}


def _mesh(name, pts2d, w):
    """extrude a convex (y, z) polygon along x -> inline MuJoCo mesh asset."""
    if name not in MESH:
        v = [(x, y, z) for x in (-w / 2, w / 2) for (y, z) in pts2d]
        MESH[name] = f'<mesh name="{name}" vertex="' + " ".join(f"{c:.5f}" for p in v for c in p) + '"/>'
    return name


def halfmoon(R, y0, w, tag):
    """half disc (arc centre at origin on the contact plane, body on +y), flat face recessed by y0."""
    a0 = math.asin(min(1.0, y0 / R))
    pts = [(R * math.sin(a0 + (math.pi - 2 * a0) * k / 14), R * math.cos(a0 + (math.pi - 2 * a0) * k / 14)) for k in range(15)]
    return _mesh(f"hm_{tag}_{int(R*1e5)}", pts, w)


def pad_xml(pre, zc, R1, r2, yc, bits, fractal):
    """half-moon fractal pad (Fractal Vise shape): one big half-moon in a socket of the phalanx, two small half-moons
    in sockets of the big one. every arc centre lies on the contact plane. small ones carry two rounded lips (notch)."""
    w = P["w"]; rl = 0.0015; jn = []

    def joint(name, R, lim):
        if not fractal: return ""
        jn.append((name, R))
        return (f'<joint name="{name}" type="hinge" axis="1 0 0" range="{-lim} {lim}" frictionloss="{P["rock_fl"]}" '
                f'solreffriction="0.002 1" damping="2e-4" armature="2e-6" solreflimit="0.004 1"/>')

    big = halfmoon(R1, 0.0025, w - 0.002, "big"); sm = halfmoon(r2, 0.0012, w - 0.002, "sm")
    x = (f'<body pos="0 {-yc:.5f} {zc:.5f}"><body name="{pre}_b">{joint(pre, R1, P["rock_lim"])}'
         f'<geom type="mesh" mesh="{big}" mass="0.0035" rgba="0.62 0.64 0.68 1" {bits}/>')
    for sg, nm in ((-1, "a"), (1, "b")):
        x += (f'<body name="{pre}{nm}_b" pos="0 0 {sg*R1/2:.5f}">{joint(pre+nm, r2, 0.35)}'
              f'<geom type="mesh" mesh="{sm}" mass="0.0008" rgba="0.80 0.82 0.86 1" {bits}/>')
        for s2 in (-1, 1):
            z = s2 * (r2 - rl)
            x += (f'<geom type="capsule" fromto="{-w/2+rl+0.001:.5f} {rl:.5f} {z:.5f} {w/2-rl-0.001:.5f} {rl:.5f} {z:.5f}" '
                  f'size="{rl}" mass="0.0002" rgba="0.25 0.25 0.28 1" {bits}/>')
        x += "</body>"
    return x + "</body></body>", jn


def finger_xml(i, bx, by, yaw, side, fractal, kscale=1.0):
    L1, L2, L3 = P["L"]; w, tb = P["w"], P["tb"]
    bits = BITS[side]; n = f"f{i}"
    yc = [R + 0.004 for R in P["R1"]]
    pads = [pad_xml(f"{n}r1", -L1 / 2, P["R1"][0], P["r2"][0], yc[0], bits, fractal),
            pad_xml(f"{n}r2", -L2 / 2, P["R1"][1], P["r2"][1], yc[1], bits, fractal),
            pad_xml(f"{n}r3", -L3 / 2 + 0.001, P["R1"][2], P["r2"][2], yc[2], bits, fractal)]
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


'''
s = s[:i0] + new + s[i1:]


def rep(old, new_):
    global s
    assert old in s, old[:60]
    s = s.replace(old, new_)


rep('''    yc=0.012,                      # joint axis -> contact face
    rt=0.0025,                     # contact bar radius
    D=0.100,                       # distance between opposed MCP axes''', '''    R1=(0.016, 0.012, 0.010),      # big half-moon radius per phalanx (= pad half length = pad depth)
    r2=(0.0070, 0.0052, 0.0043),   # small half-moon radius
    mu_s=0.2,                      # sliding friction of a half-moon in its socket (printed plastic on plastic)
    D=0.110,                       # distance between opposed MCP axes''')
rep("rock_lim=0.26, rock_fl=0.0005,", "rock_lim=0.26, rock_fl=0.0003,")
rep('''<material name="grid" texture="grid" texrepeat="6 6"/>{oasset}''',
    '''<material name="grid" texture="grid" texrepeat="6 6"/>{oasset}{"".join(MESH.values())}''')
rep('''<option timestep="{P['dt']}" cone="elliptic" impratio="10" integrator="implicitfast"/>''',
    '''<option timestep="{P['dt']}" cone="elliptic" impratio="10" integrator="implicitfast"><flag multiccd="enable"/></option>''')
rep('''    return xml, dict(fj=fj, rock=rock, Lmax=Lmax, zw=zw, nf=nf)''',
    '''    return xml, dict(fj=fj, rock=[r[0] for r in rock], rock_R=[r[1] for r in rock], Lmax=Lmax, zw=zw, nf=nf)''')
rep('''press_k=100.0, press_d=0.04, kmatch=True, lay3="radial"):''',
    '''press_k=100.0, press_d=0.04, kmatch=True, lay3="radial", mu_s=None):''')
rep('''    m.actuator_forcerange[aF] = [0.0, F]''', '''    m.actuator_forcerange[aF] = [0.0, F]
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
    fric_max = 0.0''')
rep('''        if phase != "settle" and i % 4 == 0:
            n_h = 0
            for c in range(d.ncon):
                con = d.contact[c]
                b1, b2 = m.geom_bodyid[con.geom1], m.geom_bodyid[con.geom2]
                if (b1 in objbodies) != (b2 in objbodies) and (con.geom1 in hand_geoms or con.geom2 in hand_geoms):
                    f6 = np.zeros(6); mujoco.mj_contactForce(m, d, c, f6)
                    if f6[0] > 0.01: n_h += 1
                    peak = max(peak, f6[0])''', '''        if phase != "settle" and i % 2 == 0:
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
                m.dof_frictionloss[rock_dof] = tf; fric_max = max(fric_max, float(tf.max()))''')
rep('''               tendon_force_N=round(float(d.actuator_force[aF]), 1))''',
    '''               tendon_force_N=round(float(d.actuator_force[aF]), 1), socket_friction_max_mNm=round(fric_max * 1e3, 1))''')
rep('''<camera name="iso" pos="0.30 -0.24 0.24" xyaxes="0.62 0.78 0 -0.35 0.28 0.9"/>''',
    '''<camera name="iso" pos="0.30 -0.24 0.24" xyaxes="0.62 0.78 0 -0.35 0.28 0.9"/>
    <camera name="track" mode="targetbody" target="wrist" pos="0.22 -0.20 0.20"/>''')
open(os.path.join(HERE, "hand.py"), "w", encoding="utf-8").write(s)
print("patched")
