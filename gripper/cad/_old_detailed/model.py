"""
골판지 간이 그리퍼(손 + 팔) 조립 모델.  geom.py의 부품 정의를 써서 PARTS / PLACED / LINES를 채운다.
자세(관절 각도)는 POSE에서 바꾼다.
"""
from __future__ import annotations
import math
import numpy as np
from geom import *  # noqa

C_BOARD = "#C9A47C"
C_BOARD2 = "#B88E62"
C_PAD = "#E0C39A"
C_PADM = "#A8794B"
C_PET = "#9FD3E6"
C_WOOD = "#E9D3A7"
C_BASE = "#B5A089"

POSE = dict(
    mcp=18, pip=22, dip=15,          # 손가락 굽힘
    t_mcp=20, t_ip=15,               # 엄지 굽힘
    wrist=15, elbow=80, shoulder=-45, yaw=0,
    pad_tilt=True,                   # 패드 시소를 살짝 기울여 적응 모습 표시
)

LINES: list = []   # (pts(n,3), color, lw, label)   실/고무줄
ANCH: dict = {}    # 도면 주석용 기준점 (world)


def W(M, p):
    return (M @ np.array([*p, 1.0]))[:3]


# ============================================================ 패드 모듈
def pad_module(prefix, name, levels, Lb, frame, tilts=None, place_it=True):
    """프랙탈 패드 모듈.  frame: 모듈 프레임(원점=받침 윗면 가운데, x=u, y=v(바깥), z=w(폭))."""
    c = cradle_depth(levels)
    Lc = levels[0]["L"] + 4
    grp = f"패드 모듈 {prefix}"
    # 바닥판 (고무줄 걸이 홈 포함)
    nb = [[-Lb / 2, -FW / 2], [Lb / 2, -FW / 2], [Lb / 2, FW / 2]]
    for uc in (Lb / 2 - 6, -(Lb / 2 - 6)):
        nb += [[uc + 1.5, FW / 2], [uc + 1.5, FW / 2 - 2], [uc - 1.5, FW / 2 - 2], [uc - 1.5, FW / 2]]
    nb += [[-Lb / 2, FW / 2]]
    # 아래쪽 홈도 대칭으로
    lower = [[-Lb / 2, -FW / 2]]
    for uc in (-(Lb / 2 - 6), Lb / 2 - 6):
        lower += [[uc - 1.5, -FW / 2], [uc - 1.5, -FW / 2 + 2], [uc + 1.5, -FW / 2 + 2], [uc + 1.5, -FW / 2]]
    lower += [[Lb / 2, -FW / 2]]
    base_outline = lower + nb[2:]
    add_part(Part(f"{prefix}-0", f"{name} 바닥판", np.array(base_outline), group=grp, flute="u",
                  note="양옆 홈에 고무줄을 걸어 손가락에 고정(교체 가능)"))
    add_part(Part(f"{prefix}-C", f"{name} 받침(바깥 겹)", cradle_profile(Lc, c, levels[0]), group=grp, flute="u"))
    add_part(Part(f"{prefix}-Cm", f"{name} 받침(가운데 겹, 홈 깊음)", cradle_profile(Lc, c, levels[0], tongue=True),
                  group=grp, flute="u"))
    kids = child_positions(levels)
    for i, p in enumerate(levels):
        ch = [(u, levels[i + 1]) for u in kids[i]] if i + 1 < len(levels) else []
        add_part(Part(f"{prefix}-{i + 1}", f"{name} {i + 1}단 시소(바깥 겹)", rocker_profile(p, ch), group=grp, flute="u",
                      note=f"접촉면 길이 {p['L']:.0f}, 원호 R{p['R']:.1f}, 회전 ±{lvl_theta(p):.0f}°"))
        add_part(Part(f"{prefix}-{i + 1}m", f"{name} {i + 1}단 시소(가운데 겹, 혀)", rocker_profile(p, ch, tongue=True),
                      group=grp, flute="u"))
    if not place_it:
        return c
    # 배치
    place(f"{prefix}-0", frame, "X,Z,Y", -c - T, -c, C_BOARD2)
    for k, (w0, w1, mid) in enumerate([(-1.5 * T, -0.5 * T, False), (-0.5 * T, 0.5 * T, True), (0.5 * T, 1.5 * T, False)]):
        place(f"{prefix}-C" + ("m" if mid else ""), frame, "X,Y,Z", w0, w1, C_BOARD)

    def rec(i, F, tilt_path):
        p = levels[i]
        ang = 0.0
        if tilts is not None:
            ang = tilts[i][tilt_path] if isinstance(tilts[i], (list, tuple)) else tilts[i]
        Fi = F @ Tm(0, lvl_H(p), 0) @ Rz(ang)
        for w0, w1, mid in [(-1.5 * T, -0.5 * T, False), (-0.5 * T, 0.5 * T, True), (0.5 * T, 1.5 * T, False)]:
            place(f"{prefix}-{i + 1}" + ("m" if mid else ""), Fi, "X,Y,Z", w0, w1, C_PADM if mid else C_PAD)
        if i + 1 < len(levels):
            for j, uc in enumerate(kids[i]):
                rec(i + 1, Fi @ Tm(uc, 0, 0), tilt_path * 2 + j)
    rec(0, frame, 0)
    return c


# ============================================================ 손가락
def finger(Fr, label, phal_keys, angles, is_thumb=False):
    """Fr: 손가락 프레임(원점=첫마디 시작점의 손등 면, Y+ 손등, Z+ 손가락 방향)."""
    lens = [PHAL[k] for k in phal_keys]
    overlap = 35.0 if is_thumb else 12.0
    total = overlap + sum(lens)
    code = "F01T" if is_thumb else "F01"
    p = add_part(Part(code, "엄지 등판(경첩)" if is_thumb else "손가락 등판(경첩)", rect(-FW / 2, -overlap, FW / 2, sum(lens)),
                      group="손가락", flute="u",
                      note="골이 가로(손가락 폭 방향)로 가게 재단. 관절선은 자를 대고 눌러 접기"))
    # 관절 접는 선
    zz = 0.0
    p.folds = []
    for L in lens[:-1]:
        zz += L
        p.folds.append(((-FW / 2, zz), (FW / 2, zz)))
    p.folds.append(((-FW / 2, 0), (FW / 2, 0)))
    p.extra_qty += 1

    base = Fr
    tendon = []
    for k, (key, L) in enumerate(zip(phal_keys, lens)):
        ang = angles[k]
        Mph = base @ Tm(0, T / 2, 0) @ Rx(ang) @ Tm(0, -T / 2, 0)
        base = Mph @ Tm(0, 0, L)
        last = k == len(lens) - 1
        b0, b1 = 4.0, (L if last else L - 4.0)
        a0, a1 = 8.0, (L if last else L - 8.0)
        # 등판 조각(3D 표시용)
        seg = add_part(Part(f"_bs{L:.0f}{'T' if is_thumb else ''}{k}", "등판 조각", rect(-FW / 2, (-overlap if k == 0 else 0), FW / 2, L), template=False))
        place(seg.code, Mph, "X,Z,Y", 0, T, C_BOARD)
        bcode = {"P": "F02", "M": "F04", "D": "F06"}[key]
        acode = {"P": "F03", "M": "F05", "D": "F07"}[key]
        bname = {"P": "첫마디", "M": "중간마디", "D": "끝마디"}[key]
        add_part(Part(bcode, f"{bname} B겹", rect(-FW / 2, b0, FW / 2, b1), group="손가락", flute="u",
                      note="관절 쪽 끝을 4mm 짧게(계단식 V홈)"))
        add_part(Part(acode, f"{bname} A겹(홈 양쪽 띠)", rect(CH / 2, a0, FW / 2, a1), group="손가락", flute="v",
                      note=f"한 마디에 2장(가운데 {CH:.0f}mm 텐던 홈)"))
        place(bcode, Mph, "X,Z,Y", -T, 0, C_BOARD2)
        place(acode, Mph, "X,Z,Y", -2 * T, -T, C_BOARD)
        place(acode, Mph @ Rz(180) @ Tm(0, 0, 0), "X,Z,Y", -2 * T, -T, C_BOARD) if False else \
            place(acode, Mph @ np.diag([-1, 1, 1, 1]), "X,Z,Y", -2 * T, -T, C_BOARD)
        # 패드 모듈
        zc = (a0 + a1) / 2
        lv = PAD_M2 if key == "P" else PAD_M1
        pref = "M2" if key == "P" else "M1"
        c = cradle_depth(lv)
        Mm = Mph @ Tm(0, -(3 * T + c), zc) @ np.array([[0, 0, 1, 0], [0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1.]])
        Lb = (a1 - a0)
        tl = None
        if POSE["pad_tilt"]:
            tl = [6, [-10, 8]] if key == "P" else [5]
        pad_module(pref, "첫마디 2단 패드" if key == "P" else "1단 패드", lv, Lb, Mm, tl)
        if last:
            add_part(Part("F08", "손톱 (페트병 조각)", rect(-FW / 2 + 2, -14, FW / 2 - 2, 4), material="PET 0.3t", flute=None,
                          group="손가락", note="끝마디 A겹 앞면에 붙이고 끝에서 4mm 튀어나오게"))
            place("F08", Mph @ Tm(0, 0, L), "X,Z,Y", -2 * T - 0.4, -2 * T, C_PET)
        # 텐던 경로 점 (홈 중심 Y=-1.5T)
        tendon.append(W(Mph, (0, -1.5 * T, 0.0 if k == 0 else 0.0)))
        tendon.append(W(Mph, (0, -1.5 * T, L - 1)))
        # 신전 고무줄(손등)
        if k > 0:
            pass
    return tendon, Mph


# ============================================================ 손
def build_hand(H):
    """H: 손 프레임 -> 월드."""
    # --- 손바닥 3겹
    def palm_outline(top, notches=False, notch_bot=None):
        pts = [[-PALM_W / 2, 0], [-TAB_W / 2, 0], [-TAB_W / 2, -TAB_L]]
        if notch_bot:
            pts += [[-CH / 2, -TAB_L], [-CH / 2, notch_bot], [CH / 2, notch_bot], [CH / 2, -TAB_L]]
        pts += [[TAB_W / 2, -TAB_L], [TAB_W / 2, 0], [PALM_W / 2, 0], [PALM_W / 2, top]]
        for xc in sorted(FINGER_X, reverse=True):
            if notches:
                pts += [[xc + CH / 2, top], [xc + CH / 2, 73.0], [xc - CH / 2, 73.0], [xc - CH / 2, top]]
        pts += [[-PALM_W / 2, top]]
        return np.array(pts)

    hole_r = 2.0
    add_part(Part("H01", "손바닥 1겹(손등 쪽)", palm_outline(PALM_H), group="손바닥", flute="v",
                  holes=[(xc, 75.0, hole_r) for xc in FINGER_X] + [(0.0, -5.0, hole_r), (0.0, WRIST_Z, 1.6)],
                  note="Ø4 구멍: 손가락 실이 손등으로 나오는 곳 / 손목 쪽 실 입구"))
    add_part(Part("H02", "손바닥 2겹(가운데, 실 홈)", palm_outline(PALM_H - 4, True, -2.0), group="손바닥", flute="v",
                  note="손목 탭 가운데 홈 = 손목 축을 지나는 실 길 (관절을 굽혀도 실 길이 불변)"))
    add_part(Part("H03", "손바닥 3겹(손바닥 쪽)", palm_outline(PALM_H - 8, True), group="손바닥", flute="v",
                  holes=[(0.0, -5.0, hole_r)], note="Ø4 구멍: 엄지 실 입구"))
    place("H01", H, "X,Z,Y", -T, 0, C_BOARD)
    place("H02", H, "X,Z,Y", -2 * T, -T, C_BOARD2)
    place("H03", H, "X,Z,Y", -3 * T, -2 * T, C_BOARD)

    # --- 엄지 뿌리 블록 6겹 (가운데 2겹은 실 홈 때문에 두 조각)
    add_part(Part("H04", "엄지 뿌리 블록", rect(-42, 5, -26, 40), group="손바닥", flute="v", note="6겹 중 바깥 4겹"))
    add_part(Part("H05", "엄지 뿌리 블록 띠(좁은 쪽)", rect(-42, 5, -38.5, 40), group="손바닥", flute="v", note="가운데 2겹: 실 홈 양쪽"))
    add_part(Part("H06", "엄지 뿌리 블록 띠(넓은 쪽)", rect(-33.5, 5, -26, 40), group="손바닥", flute="v", note="가운데 2겹: 실 홈 양쪽"))
    for k in range(6):
        y1 = -3 * T - k * T
        y0 = y1 - T
        if k in (2, 3):
            place("H05", H, "X,Z,Y", y0, y1, C_BOARD2)
            place("H06", H, "X,Z,Y", y0, y1, C_BOARD2)
        else:
            place("H04", H, "X,Z,Y", y0, y1, C_BOARD if k % 2 == 0 else C_BOARD2)

    # --- 손바닥 패드 (3단)
    cP = cradle_depth(PAD_PALM)
    Mpalm = H @ Tm(0, -(4 * T + cP), 45) @ np.array([[0, 0, 1, 0], [0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1.]])
    tilts = [4, [-8, 6], [10, -6, 8, -10]] if POSE["pad_tilt"] else None
    pad_module("MP", "손바닥 3단 패드", PAD_PALM, 64.0, Mpalm, tilts)
    ANCH["palm_pad"] = W(Mpalm, (0, 30, 0))

    # --- 손가락 3개
    tend = []
    for i, xc in enumerate(FINGER_X):
        Fr = H @ Tm(xc, 0, PALM_H)
        tdn, Mend = finger(Fr, ["검지", "중지", "약지"][i], ["P", "M", "D"], [POSE["mcp"], POSE["pip"], POSE["dip"]])
        ANCH[f"tip{i}"] = W(Mend, (0, -2 * T, PHAL["D"]))
        # 손바닥 경로: 손가락 실 -> H02 홈 -> H01 구멍(손등) -> 손등 빨대 -> 손목 구멍
        route = tdn[::-1] + [W(H, (xc, -1.5 * T, PALM_H - 6)), W(H, (xc, -1.5 * T, 75)), W(H, (xc, T + 2.5, 75)),
                             W(H, (xc * 0.3, T + 2.5, 12)), W(H, (0, T + 2.5, -5)), W(H, (0, -1.5 * T, -5)),
                             W(H, (0, -1.5 * T, -TAB_L))]
        tend.append(route)
        LINES.append((np.array(route), "#D23C3C", 1.2, "텐던(치실)"))
        # 손등 빨대
        LINES.append((np.array([W(H, (xc, T + 2.5, 73)), W(H, (xc * 0.3, T + 2.5, 12))]), "#3C8DD2", 3.0, "빨대"))
    # --- 엄지 (손가락 X -> 손 +Y, 손가락 Y -> 손 -X)
    Th = H @ Tm(-42, -24, 40) @ np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])
    tdn, Mend = finger(Th, "엄지", ["P", "D"], [POSE["t_mcp"], POSE["t_ip"]], is_thumb=True)
    ANCH["thumb_tip"] = W(Mend, (0, -2 * T, PHAL["D"]))
    route = tdn[::-1] + [W(H, (-36, -24, 40)), W(H, (-36, -24, 5)), W(H, (-36, -3 * T - 2.5, 3)),
                         W(H, (0, -3 * T - 2.5, -5)), W(H, (0, -1.5 * T, -5)), W(H, (0, -1.5 * T, -TAB_L))]
    LINES.append((np.array(route), "#D23C3C", 1.2, "텐던(치실)"))
    LINES.append((np.array([W(H, (-34, -3 * T - 2.5, 3)), W(H, (-3, -3 * T - 2.5, -3))]), "#3C8DD2", 3.0, "빨대"))
    return tend


# ============================================================ 팔
def tube(prefix, name, outer, length, frame, z0, holes_side=(), holes_top=(), slots_top=()):
    """사각 튜브: 3D는 벽 4장, 템플릿은 전개도 1장."""
    a = outer / 2
    gl = 15.0
    w_tot = 4 * outer + gl
    net = rect(0, 0, w_tot, length)
    folds = [((outer * k, 0), (outer * k, length)) for k in range(1, 5)]
    holes = []
    # 면 순서: [윗면][옆면 +x][아랫면][옆면 -x][풀칠]
    for z, r in holes_side:
        holes += [(outer * 1.5, z, r), (outer * 3.5, z, r)]
    for z, r in holes_top:
        holes += [(outer * 0.5, z, r), (outer * 2.5, z, r)]
    add_part(Part(prefix, f"{name} 전개도", net, holes=holes, folds=folds, group="팔", flute="u",
                  note=f"{outer:.0f}×{outer:.0f} 사각 튜브, 길이 {length:.0f}. 점선을 눌러 접고 풀칠 날개({gl:.0f})로 붙임",
                  extra_qty=1))
    add_part(Part(f"_{prefix}h", "튜브 벽(가로)", rect(-a, z0, a, z0 + length), template=False))
    add_part(Part(f"_{prefix}v", "튜브 벽(세로)", rect(-a + T, z0, a - T, z0 + length), template=False))
    place(f"_{prefix}h", frame, "X,Z,Y", a - T, a, C_BOARD)
    place(f"_{prefix}h", frame, "X,Z,Y", -a, -a + T, C_BOARD)
    place(f"_{prefix}v", frame @ np.array([[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]]), "X,Z,Y", a - T, a, C_BOARD2)
    place(f"_{prefix}v", frame @ np.array([[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]]), "X,Z,Y", -a, -a + T, C_BOARD2)


def build_arm():
    # --- 받침 상자 200×200×90
    BX, BZ = 200.0, 90.0
    add_part(Part("A05", "받침 상자 (전개도는 도면 참조)", rect(0, 0, 10, 10), group="팔", template=False, extra_qty=1,
                  note="200×200×90 상자. 안에 물 담은 페트병을 넣어 무게추"))
    add_part(Part("_bxh", "", rect(-BX / 2, -BX / 2, BX / 2, BX / 2), template=False))
    add_part(Part("_bxs", "", rect(-BX / 2, 0, BX / 2, BZ), template=False))
    add_part(Part("_bxs2", "", rect(-BX / 2 + T, 0, BX / 2 - T, BZ), template=False))
    I = np.eye(4)
    place("_bxh", I, "X,Y,Z", 0, T, C_BASE)
    place("_bxh", I, "X,Y,Z", BZ - T, BZ, C_BASE)
    place("_bxs", I, "X,Z,Y", BX / 2 - T, BX / 2, C_BASE)
    place("_bxs", I, "X,Z,Y", -BX / 2, -BX / 2 + T, C_BASE)
    place("_bxs2", I @ Rz(90), "X,Z,Y", BX / 2 - T, BX / 2, "#A8937C")
    place("_bxs2", I @ Rz(90), "X,Z,Y", -BX / 2, -BX / 2 + T, "#A8937C")
    add_part(Part("A06", "상자 속 축 보강판", np.vstack([rect(-50, -50, 50, 50)]), holes=[(0, 0, 3.0)], group="팔", flute="u",
                  note="상자 윗면 안쪽에 2겹 붙여 세로 축을 잡아 줌"))
    place("A06", I, "X,Y,Z", BZ - 3 * T, BZ - 2 * T, C_BOARD)
    place("A06", I, "X,Y,Z", BZ - 2 * T, BZ - T, C_BOARD2)

    # --- 회전판 Ø140 (2겹)
    disc = circle_poly(0, 0, 70, 6)
    add_part(Part("A04", "회전판 Ø140", disc, holes=[(0, 0, 3.0)], group="팔", flute="u", note="가운데 Ø6 = 세로 축(나무젓가락)"))
    yaw = POSE["yaw"]
    D = Rz(yaw)
    place("A04", D, "X,Y,Z", BZ, BZ + T, C_BOARD)
    place("A04", D, "X,Y,Z", BZ + T, BZ + 2 * T, C_BOARD2)
    LINES.append((np.array([[0, 0, BZ - 3 * T], [0, 0, BZ + 2 * T + 8]]), "#C49A5A", 5.0, "나무젓가락 축"))

    # --- 어깨 요크 (한쪽 2겹 × 양쪽)
    yk = [[-30, 0], [30, 0], [30, 80]] + arc(0, 80, 30, 0, 180, 6).tolist()[1:] + [[-30, 80]]
    add_part(Part("A03", "어깨 기둥(요크)", np.array(yk), holes=[(0, 80, 3.0)], group="팔", flute="v",
                  note="한쪽 2겹씩 양쪽. 위 구멍 Ø6 = 어깨 축. 아래는 회전판에 글루건/테이프"))
    z_yk = BZ + 2 * T
    for s in (+1, -1):
        for k in range(2):
            x0 = s * (20.5 + k * T)
            x1 = s * (20.5 + (k + 1) * T)
            place("A03", D @ Tm(0, 0, z_yk) @ np.array([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1.]]),
                  "X,Y,Z", min(x0, x1), max(x0, x1), C_BOARD if k == 0 else C_BOARD2)
    SH = z_yk + 80
    ANCH["shoulder"] = np.array([0, 0, SH])

    # --- 상박 / 하박
    O = np.array([[-1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1.]])  # x->-X, y->Z(위), z->Y(앞)
    U = D @ Tm(0, 0, SH) @ O @ Rx(POSE["shoulder"])
    tube("A02", "상박", 40.0, 200.0, U, -20.0, holes_side=[(20.0, 3.0), (180.0, 3.0)])
    Fm = U @ Tm(0, 0, 160) @ Rx(POSE["elbow"])
    tube("A01", "하박", 30.0, 220.0, Fm, -15.0, holes_side=[(15.0, 3.0), (210.0, 1.6)],
         holes_top=[(100.0, 2.0)])
    ANCH["elbow"] = W(U, (0, 0, 160))
    ANCH["wrist"] = W(Fm, (0, 0, 195))
    # 축 표시
    for M_, z_, L_ in ((U, 0, 64), (U, 160, 50), (Fm, 195, 36)):
        LINES.append((np.array([W(M_, (-L_ / 2, 0, z_)), W(M_, (L_ / 2, 0, z_))]), "#C49A5A", 4.0, "축"))
    # 중력 보상 고무줄
    LINES.append((np.array([W(D @ Tm(0, 0, z_yk), (0, -25, 100)), W(U, (0, 20, 70))]), "#2E9E5B", 2.0, "고무줄(중력 보상)"))
    LINES.append((np.array([W(U, (0, 20, 120)), W(Fm, (0, 15, 40))]), "#2E9E5B", 2.0, "고무줄(중력 보상)"))

    # --- 손잡이(그립) 6겹 + 방아쇠 3겹 + 축받이
    grip = [[18, -15], [62, -15], [60, -38], [52, -118], [26, -118], [22, -108], [30, -38]]
    add_part(Part("A07", "손잡이(그립)", np.array(grip), holes=[(39, -112, 2.0)], group="팔", flute="v",
                  note="6겹. 아래 구멍 = 방아쇠 잠금 고무줄 고리"))
    for k in range(6):
        place("A07", Fm, "Z,Y,X", -12 + k * T, -12 + (k + 1) * T, C_BOARD if k % 2 == 0 else C_BOARD2)
    piv = np.array([82.0, -26.0])
    lev = [[-7, 6], [7, 6], [9, -40], [12, -70], [12, -92], [-6, -98], [-9, -60], [-7, -20]]
    lev = (np.array(lev) + piv).tolist()
    add_part(Part("A08", "방아쇠 레버", np.array(lev),
                  holes=[(piv[0], piv[1], 1.6), (piv[0] + 2, piv[1] - 50, 1.5), (piv[0] + 3, piv[1] - 82, 7.0)],
                  group="팔", flute="v", note="3겹. 위 구멍=축(꼬치), 가운데=실 연결(축에서 50), 아래 Ø14=손가락 고리"))
    Rl = Tm(0, piv[1], piv[0]) @ Rx(-8) @ Tm(0, -piv[1], -piv[0])
    for k in range(3):
        place("A08", Fm @ Rl, "Z,Y,X", -6 + k * T, -6 + (k + 1) * T, C_PAD if k != 1 else C_PADM)
    ch = [[70, -15], [94, -15], [94, -24], [88, -34], [76, -34], [70, -24]]
    add_part(Part("A09", "방아쇠 축받이", np.array(ch), holes=[(82, -26, 1.6)], group="팔", flute="v",
                  note="레버 양옆에 1겹씩, 하박 아랫면에 붙임"))
    place("A09", Fm, "Z,Y,X", 6, 6 + T, C_BOARD2)
    place("A09", Fm, "Z,Y,X", -6 - T, -6, C_BOARD2)
    ANCH["trigger"] = W(Fm @ Rl, (0, piv[1] - 82, piv[0] + 3))

    # --- 휘플트리 + 힘 눈금 (하박 윗면)
    def bar(code, name, L, holes, note):
        add_part(Part(code, name, rect(-L / 2, -6, L / 2, 6) if True else None,
                      holes=[(x, 0, 1.2) for x in holes], group="휘플트리", flute="u", note=note))
    bar("A10", "휘플트리 메인 막대", 60, [-26, 0, 26], "가운데=당김, 왼쪽=엄지, 오른쪽=막대A 가운데 구멍 (1:1)")
    bar("A11", "휘플트리 막대 A", 48, [-21, 7, 21], "축 구멍이 B쪽으로 치우침(검지:중지+약지 = 1:2 → 손가락당 같은 힘)")
    bar("A12", "휘플트리 막대 B", 30, [-12, 0, 12], "중지와 약지 (1:1)")
    scale = rect(-14, 0, 14, 40)
    sp = add_part(Part("A13", "힘 눈금판", scale, group="휘플트리", flute="u",
                       note="고무줄 옆에 붙이고 물병 무게로 보정(100g ≈ 1N)"))
    sp.marks = [((-14 + 3, y), (-14 + (10 if i % 2 == 0 else 7), y)) for i, y in enumerate(np.arange(4, 40, 3.5))]
    sp.texts = [(-14 + 11, 4 + 7 * i, f"{i}") for i in range(6)]
    yt = 15.0
    top = Fm @ np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1.]])  # (x, z) 평면, 두께 +y

    def place_bar(code, z, x):
        for k in range(2):
            place(code, Fm @ Tm(x, 0, z), "X,Z,Y", yt + k * T, yt + (k + 1) * T, C_PAD if k == 0 else C_PADM)
    # 막대는 하박 축을 가로질러 놓임: 막대 길이 방향 = 하박 x
    # (막대 윤곽 u=x, v는 하박 z 방향 폭 12)
    place_bar("A12", 170, 6)
    place_bar("A11", 150, 0)
    place_bar("A10", 128, -6)
    place("A13", Fm @ Tm(0, 0, 78), "X,Z,Y", yt, yt + T, C_BOARD2)
    ANCH["whiffle"] = W(Fm, (0, yt + 2 * T, 150))
    ANCH["scale"] = W(Fm, (0, yt + T, 98))
    # 실/고무줄
    LINES.append((np.array([W(Fm, (-6, yt + T, 128)), W(Fm, (-6, yt + T, 110))]), "#D23C3C", 1.2, "텐던(치실)"))
    LINES.append((np.array([W(Fm, (-6, yt + T, 110)), W(Fm, (0, yt + T, 86))]), "#2E9E5B", 2.5, "직렬 고무줄(힘 제한)"))
    LINES.append((np.array([W(Fm, (0, yt + T, 86)), W(Fm, (0, 15, 100)),
                            W(Fm, (0, -15, 100)), W(Fm @ Rl, (0, piv[1] - 50, piv[0] + 2))]), "#D23C3C", 1.2, "텐던(치실)"))
    # 하박 안 텐던 다발 (손목 -> 하박 윗면 슬롯)
    LINES.append((np.array([W(Fm, (0, 0, 205)), W(Fm, (0, 6, 190)), W(Fm, (0, yt, 182)), W(Fm, (0, yt + T, 172))]),
                  "#D23C3C", 1.2, "텐던(치실)"))
    # 손
    H = Fm @ Tm(0, 0, 195) @ Rx(POSE["wrist"]) @ Tm(0, 6, 15)
    return H


def build_all():
    PARTS.clear(); PLACED.clear(); LINES.clear(); ANCH.clear()
    H = build_arm()
    build_hand(H)
    # 템플릿 전용 부품
    build_extras()
    return H


def build_hand_alone():
    """손만 손 프레임(단위 행렬)에 배치 - 손 도면/확대 렌더용."""
    PARTS.clear(); PLACED.clear(); LINES.clear(); ANCH.clear()
    build_hand(np.eye(4))
    build_extras()


def build_extras():
    """3D 조립에는 안 넣었지만 재단하는 부품: 비교용 평판 패드, 2지 집게."""
    c = cradle_depth(PAD_M2)
    hgt = c + lvl_H(PAD_M2[0]) + lvl_H(PAD_M2[1])
    add_part(Part("MF-0", "비교용 평판 패드 바닥판", rect(-17, -FW / 2, 17, FW / 2), group="비교·시험", flute="u", extra_qty=2,
                  note="M2 패드와 같은 크기·높이. 영상의 '평판 vs 프랙탈' 비교용"))
    add_part(Part("MF-1", "비교용 평판 패드 몸통", rect(-15, -c, 15, hgt - c), group="비교·시험", flute="u", extra_qty=6,
                  note="3겹을 붙여 폭 12. 모듈 2개분"))
    add_part(Part("T01", "2지 집게 팔", rect(0, -FW / 2, 170, FW / 2), group="비교·시험", flute="u", extra_qty=6,
                  note="3겹씩 2개. 끝에 패드 모듈을 고무줄로 묶음"))
    add_part(Part("T02", "2지 집게 경첩 띠", rect(0, -FW / 2, 70, FW / 2), group="비교·시험", flute="u", extra_qty=1,
                  folds=[((35, -FW / 2), (35, FW / 2))], note="두 팔의 뒤끝을 이어 붙이고 가운데를 접음"))


if __name__ == "__main__":
    build_all()
    print(len(PARTS), "parts,", len(PLACED), "placements")
    for c, p in PARTS.items():
        if p.template:
            print(f"{c:6s} x{qty(c):3d}  {p.name}")
