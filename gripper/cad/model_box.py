"""
[상자 버전] 택배 상자 + 일상 재료로 하루 안에 만들 수 있는 간이 그리퍼.

  손   : 손 모양 판 1장(손가락·엄지 포함) + 손바닥 보강판 1장. 접는 선(관절) + 빨대 + 치실
  패드 : 손바닥 3단 프랙탈 패드 1개 (16조각, 그중 8개는 직사각형)
  팔   : 택배 상자(받침, 어깨 축) + 상박 튜브 + 하박 튜브, 나무젓가락 축 2개
  구동 : 실 4가닥 -> 휘플트리 막대 3개 -> 당김 고리 (손 구동)

단위 mm.  손(H) 프레임: X 가로(엄지 -X), Z 손가락 방향, Y 손등(+)/손바닥(-)
"""
from __future__ import annotations
import math
import numpy as np
import geom
from geom import (Part, add_part, place, PARTS, PLACED, Tm, Rx, Ry, Rz, rect, arc, clean, circle_poly,
                  rocker_profile, cradle_profile, lvl_H, lvl_theta, child_positions, qty)

T = geom.T
geom.CLR = 0.8                      # 칼로 자르는 오차를 감안한 원호 간극

C1, C2, C3 = "#C9A47C", "#B88E62", "#E0C39A"
C_DARK = "#A8794B"
C_BOX = "#B5A089"

# ---------------------------------------------------------------- 치수
PALM_W, PALM_H = 90.0, 95.0
TAB_W, TAB_L = 22.0, 30.0
FXS = (-27.0, 0.0, 27.0)            # 검지·중지·약지 중심
FW = 22.0                           # 손가락 폭
PH = (50.0, 35.0, 28.0)             # 첫·중간·끝마디 (접는 선 사이 길이)
TH_ROOT = (-45.0, 18.0, 48.0)       # 엄지 뿌리 선: X, Z0, Z1 (손바닥 왼쪽 모서리 = 엄지 접는 선)
TH_ANG = 50.0                       # 엄지 방향: +Z에서 -X 쪽으로 50°
TH_LEN = (45.0, 35.0)               # 엄지 첫마디, 끝마디
STRAW_R = 2.75                      # 빨대 반지름 (Ø5.5)
HOLE_Z = PALM_H - 9                 # 손가락 텐던이 손등으로 넘어가는 구멍 높이
TH_HOLE = (-37.0, 33.0)             # 엄지 텐던 구멍 (손바닥 왼쪽, 패드 바깥)

PAD = [dict(L=56, D=7.0, g=4.0, R=14.0), dict(L=26, D=5.0, g=3.5, R=10.0), dict(L=11, D=3.5, g=2.0, R=6.5)]
PAD_C = 10.0                        # 받침 높이
PAD_Z = 45.0                        # 손바닥에서 패드 중심 Z

FINGER_PADS = True                  # False = v1 (손바닥 패드만)
FPAD = PAD[1:]                      # 손가락 첫마디 패드 = 손바닥 패드 위 2단과 같은 부품 (P2, P3)
FPAD_C = 8.0                        # 손가락 받침 높이
FPAD_TUN = 3.0                      # 받침 가운데 겹 아래 실 터널 높이
FPAD_L = FPAD[0]["L"] + 4           # 손가락 받침 길이 (30)
FPAD_TILTS = [[-6, [9, -7]], [5, [-8, 10]], [-4, [7, -9]], [7, [-10, 6]]]

BOX = (200.0, 250.0, 150.0)         # 택배 상자 X, Y, Z (가지고 있는 상자에 맞춰 바꿈)
SH_Y, SH_Z = -60.0, 125.0           # 어깨 축 위치 (상자 안)
UA = dict(outer=40.0, length=220.0, hole0=20.0, hole1=200.0)     # 상박
FA = dict(outer=30.0, length=230.0, hole0=15.0)                  # 하박 (손목 쪽 끝 = 215)

POSE = dict(mcp=25, pip=30, dip=20, th_fold=55, th_ip=20, shoulder=-70, elbow=100, pad_tilt=True)

LINES: list = []
ANCH: dict = {}


def W(M, p):
    return (M @ np.array([*p, 1.0]))[:3]


def thumb_axes():
    a = math.radians(TH_ANG)
    u = np.array([-math.sin(a), 0, math.cos(a)])       # 엄지 방향 (손 XZ 평면)
    n = np.array([math.cos(a), 0, math.sin(a)])        # 엄지 폭 방향
    return u, n


def hand_outline():
    """손 판 전체 윤곽 (X, Z).  손가락 끝은 둥글게."""
    x0, x1 = -PALM_W / 2, PALM_W / 2
    L = sum(PH)
    pts = [[x0, 0], [-TAB_W / 2, 0], [-TAB_W / 2, -TAB_L], [TAB_W / 2, -TAB_L], [TAB_W / 2, 0], [x1, 0], [x1, PALM_H]]
    for xc in sorted(FXS, reverse=True):
        r = FW / 2
        pts += [[xc + r, PALM_H], [xc + r, PALM_H + L - r]]
        pts += arc(xc, PALM_H + L - r, r, 0, 180, 15).tolist()[1:-1]
        pts += [[xc - r, PALM_H + L - r], [xc - r, PALM_H]]
    pts += [[x0, PALM_H]]
    # 엄지 (왼쪽 모서리에서 뻗어 나감)
    X, z0, z1 = TH_ROOT
    u, n = thumb_axes()
    A = np.array([X, z0]); B = np.array([X, z1]); Cc = (A + B) / 2
    u2, n2 = u[[0, 2]], n[[0, 2]]
    half = abs((B - Cc) @ n2)
    tip = Cc + u2 * sum(TH_LEN)
    r = half
    tipc = tip - u2 * r
    ang0 = math.degrees(math.atan2(n2[1], n2[0]))
    tip_arc = arc(tipc[0], tipc[1], r, ang0, ang0 + 180, 15)
    pts += [B.tolist()]
    # B -> 엄지 위쪽 모서리 -> 끝 원호 -> 아래쪽 모서리 -> A
    pts += [(tipc + n2 * half).tolist()] + tip_arc.tolist()[1:-1] + [(tipc - n2 * half).tolist(), A.tolist()]
    return clean(np.array(pts))


def thumb_local_polys():
    """엄지 마디 조각 (엄지 로컬 s=길이방향, q=폭방향). 원점 = 뿌리 선 가운데."""
    X, z0, z1 = TH_ROOT
    u, n = thumb_axes()
    A = np.array([X, 0, z0]); B = np.array([X, 0, z1]); Cc = (A + B) / 2
    sA, qA = (A - Cc) @ u, (A - Cc) @ n
    sB, qB = (B - Cc) @ u, (B - Cc) @ n
    h = abs(qB)
    s1 = TH_LEN[0]
    seg1 = np.array([[sA, qA], [s1, -h], [s1, h], [sB, qB]])
    r = h
    tipc = sum(TH_LEN) - r
    seg2 = [[s1, -h], [tipc, -h]] + arc(tipc, 0, r, -90, 90, 15).tolist()[1:-1] + [[tipc, h], [s1, h]]
    return seg1, np.array(seg2)


# ================================================================== 손
def build_hand(H):
    p = add_part(Part("H1", "손 판 (손가락·엄지 포함)", hand_outline(), group="손", flute="u",
                      note="골 방향 = 가로(접는 선과 나란히) → 관절이 잘 접힘. 점선을 볼펜으로 눌러 긋고 손바닥 쪽으로 접기. 예비 1장", extra_qty=1))
    L = sum(PH)
    folds = []
    for xc in FXS:
        z = PALM_H
        for k in range(3):
            folds.append(((xc - FW / 2, z), (xc + FW / 2, z)))
            z += PH[k]
    X, z0, z1 = TH_ROOT
    folds.append(((X, z0), (X, z1)))
    u, n = thumb_axes()
    Cc = np.array([X, (z0 + z1) / 2]); u2, n2 = u[[0, 2]], n[[0, 2]]
    h = abs((np.array([X, z1]) - Cc) @ n2)
    c1 = Cc + u2 * TH_LEN[0]
    folds.append((tuple(c1 - n2 * h), tuple(c1 + n2 * h)))
    p.folds = folds
    # 빨대 표시선: 손 판(H1) = 손바닥 쪽 손가락 마디, 보강판(H2) = 손등 쪽 실 길
    marks = []

    def box_marks(c, a, b, hu, hw):
        P = [c + a * su * hu + b * sw * hw for su, sw in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        return [(tuple(P[i]), tuple(P[(i + 1) % 4])) for i in range(4)]
    for xc in FXS:
        z = PALM_H
        for k in range(3):
            if k == 0 and FINGER_PADS:
                marks += box_marks(np.array([xc, z + PH[0] / 2]), np.array([0, 1.0]), np.array([1.0, 0]), FPAD_L / 2, 1.5 * T)
            else:
                marks.append(((xc, z + 5), (xc, z + PH[k] - 5)))
            z += PH[k]
    s1 = Cc + u2 * 5; s2 = Cc + u2 * (TH_LEN[0] - 5); s3 = Cc + u2 * (TH_LEN[0] + 5); s4 = Cc + u2 * (sum(TH_LEN) - 8)
    if FINGER_PADS:
        marks += box_marks(Cc + u2 * TH_LEN[0] / 2, u2, n2, FPAD_L / 2, 1.5 * T)
    else:
        marks.append((tuple(s1), tuple(s2)))
    marks.append((tuple(s3), tuple(s4)))
    p.marks = marks
    holes = [(xc, HOLE_Z, 2.0) for xc in FXS] + [(TH_HOLE[0], TH_HOLE[1], 2.0)]
    p.holes = holes
    p2 = add_part(Part("H2", "손바닥 보강판 (손등 쪽)", np.array([[-PALM_W / 2, 0], [-TAB_W / 2, 0], [-TAB_W / 2, -TAB_L],
                                                           [TAB_W / 2, -TAB_L], [TAB_W / 2, 0], [PALM_W / 2, 0],
                                                           [PALM_W / 2, PALM_H - 2], [-PALM_W / 2, PALM_H - 2]]),
                       group="손", flute="v", holes=holes,
                       note="1장. 손 판 손등 쪽에 붙임(골 방향 엇갈리게). 구멍은 손 판과 겹쳐 함께 뚫기. 선 = 손등 빨대 자리"))
    p2.marks = [((xc, HOLE_Z - 4), (xc * 0.2, 4)) for xc in FXS] + [((TH_HOLE[0] + 3, TH_HOLE[1] - 2), (-6, 4))]
    # --- 3D: 손바닥(손 판의 손바닥 부분) + 보강판
    palm_poly = np.array([[-PALM_W / 2, 0], [-TAB_W / 2, 0], [-TAB_W / 2, -TAB_L], [TAB_W / 2, -TAB_L], [TAB_W / 2, 0],
                          [PALM_W / 2, 0], [PALM_W / 2, PALM_H], [-PALM_W / 2, PALM_H]])
    add_part(Part("_palm", "", palm_poly, template=False))
    place("_palm", H, "X,Z,Y", -T, 0, C1)
    place("H2", H, "X,Z,Y", 0, T, C2)
    # --- 손가락
    for i, xc in enumerate(FXS):
        base = H @ Tm(xc, 0, PALM_H)
        angs = (POSE["mcp"], POSE["pip"], POSE["dip"])
        pts_t = []
        FP = None
        for k in range(3):
            M = base @ Rx(angs[k])
            Lk = PH[k]
            if k < 2:
                poly = rect(-FW / 2, 0, FW / 2, Lk)
            else:
                r = FW / 2
                poly = np.array([[-r, 0], [r, 0], [r, Lk - r]] + arc(0, Lk - r, r, 0, 180, 15).tolist()[1:-1] + [[-r, Lk - r]])
            code = f"_f{k}"
            add_part(Part(code, "", poly, template=False))
            place(code, M, "X,Z,Y", -T, 0, C1)
            # 빨대 + 실
            y_s = -T - STRAW_R
            if k == 0 and FINGER_PADS:          # 첫마디: 빨대 대신 패드 받침 아래 터널로 실이 지나감
                yt = -T - FPAD_TUN / 2
                pts_t += [W(M, (0, yt, 3)), W(M, (0, yt, Lk - 3))]
                FP = M @ Tm(0, -T - FPAD_C, Lk / 2) @ S_PAD
            else:
                LINES.append((np.array([W(M, (0, y_s, 5)), W(M, (0, y_s, Lk - 5))]), "#3C8DD2", 4.0, "빨대"))
                pts_t += [W(M, (0, y_s, 3)), W(M, (0, y_s, Lk - 3))]
            # 손등 고무줄
            base = M @ Tm(0, 0, Lk)
        ANCH[f"tip{i}"] = W(base, (0, -T, 0))
        if FP is not None:
            FP_FRAMES.append(FP)
            ANCH[f"fpad{i}"] = W(FP, (0, 14, 0))
        yb = T + STRAW_R
        route = pts_t[::-1] + [W(H, (xc, -T - 1, PALM_H + 1)), W(H, (xc, -T - 1, HOLE_Z)), W(H, (xc, yb, HOLE_Z)),
                               W(H, (xc * 0.2, yb, 4)), W(H, (0, yb, -TAB_L))]
        LINES.append((np.array(route), "#D23C3C", 1.1, "텐던(치실)"))
        LINES.append((np.array([W(H, (xc, yb, HOLE_Z - 4)), W(H, (xc * 0.2, yb, 4))]), "#3C8DD2", 4.0, "빨대"))
        # 손등 고무줄: 손등(손바닥 위쪽) ~ 각 마디 손등 ~ 손끝
        dors = [W(H, (xc, T + 1, PALM_H - 25))]
        bb = H @ Tm(xc, 0, PALM_H)
        for k in range(3):
            Mk = bb @ Rx(angs[k])
            dors.append(W(Mk, (0, 1, 0)))
            bb = Mk @ Tm(0, 0, PH[k])
        dors.append(W(bb, (0, 1, -6)))
        LINES.append((np.array(dors), "#2E9E5B", 2.0, "고무줄"))
    # --- 엄지: 손바닥 왼쪽 모서리(뿌리 선)를 축으로 손바닥 앞으로 접힘
    X, z0, z1 = TH_ROOT
    u, n = thumb_axes()
    Lf = np.eye(4); Lf[:3, 0] = u; Lf[:3, 1] = [0, 1, 0]; Lf[:3, 2] = n
    Th = H @ Tm(X, 0, (z0 + z1) / 2) @ Rz(POSE["th_fold"]) @ Tm(-X, 0, -(z0 + z1) / 2) @ Tm(X, 0, (z0 + z1) / 2) @ Lf
    seg1, seg2 = thumb_local_polys()
    add_part(Part("_t1", "", seg1, template=False)); add_part(Part("_t2", "", seg2, template=False))
    place("_t1", Th, "X,Z,Y", -T, 0, C1)
    M2 = Th @ Tm(TH_LEN[0], 0, 0) @ Rz(-POSE["th_ip"]) @ Tm(-TH_LEN[0], 0, 0)
    place("_t2", M2, "X,Z,Y", -T, 0, C1)
    y_s = -T - STRAW_R
    if FINGER_PADS:
        FP_FRAMES.append(Th @ Tm(TH_LEN[0] / 2, -T - FPAD_C, 0) @ np.array([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1.]]))
        ANCH["fpad_th"] = W(FP_FRAMES[-1], (0, 14, 0))
        y_t1 = -T - FPAD_TUN / 2
    else:
        LINES.append((np.array([W(Th, (5, y_s, 0)), W(Th, (TH_LEN[0] - 5, y_s, 0))]), "#3C8DD2", 4.0, "빨대"))
        y_t1 = y_s
    LINES.append((np.array([W(M2, (TH_LEN[0] + 5, y_s, 0)), W(M2, (sum(TH_LEN) - 8, y_s, 0))]), "#3C8DD2", 4.0, "빨대"))
    yb = T + STRAW_R
    LINES.append((np.array([W(H, (TH_HOLE[0] + 3, yb, TH_HOLE[1] - 2)), W(H, (-6, yb, 4))]), "#3C8DD2", 4.0, "빨대"))
    LINES.append((np.array([W(M2, (sum(TH_LEN) - 4, y_s, 0)), W(M2, (TH_LEN[0] + 2, y_s, 0)), W(Th, (TH_LEN[0] - 2, y_t1, 0)),
                            W(Th, (3, y_t1, 0)), W(H, (TH_HOLE[0], -T - 1, TH_HOLE[1])), W(H, (TH_HOLE[0], yb, TH_HOLE[1])),
                            W(H, (-6, yb, 4)), W(H, (0, yb, -TAB_L))]), "#D23C3C", 1.1, "텐던(치실)"))
    ANCH["thumb_tip"] = W(M2, (sum(TH_LEN), -T, 0))
    ANCH["palm"] = W(H, (0, -T, 45))
    build_pad(H)
    if FINGER_PADS:
        build_finger_pads()


# ================================================================== 프랙탈 패드
S_PAD = np.array([[0, 0, 1, 0], [0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1.]])   # 패드 u -> 손 Z, v -> 손바닥 바깥(-Y)
FP_FRAMES: list = []


def place_stack(F, levels, codes, tilts):
    """받침 윗면 프레임 F 위에 시소 단을 재귀 배치. codes[i] = i단 가운데 겹, codes[i]+'s' = 바깥 겹."""
    kids = child_positions(levels)

    def rec(i, Fr, path):
        p = levels[i]
        a = 0.0 if tilts is None else (tilts[i][path] if isinstance(tilts[i], (list, tuple)) else tilts[i])
        Fi = Fr @ Tm(0, lvl_H(p), 0) @ Rz(a)
        leaf = i == len(levels) - 1
        place(codes[i], Fi, "X,Y,Z", -T / 2, T / 2, C_DARK if not leaf else C3)
        if not leaf:
            place(codes[i] + "s", Fi, "X,Y,Z", -1.5 * T, -T / 2, C3)
            place(codes[i] + "s", Fi, "X,Y,Z", T / 2, 1.5 * T, C3)
            for j, uc in enumerate(kids[i]):
                rec(i + 1, Fi @ Tm(uc, 0, 0), path * 2 + j)
    rec(0, F, 0)


def cheek_profile(Lc, c, nd=2.5):
    """받침 바깥 겹: 직사각형 + 위쪽 고무줄 걸이 홈 2개."""
    return np.array([[-Lc / 2, -c], [Lc / 2, -c], [Lc / 2, 0], [Lc / 2 - 4, 0], [Lc / 2 - 4, -nd], [Lc / 2 - 7, -nd],
                     [Lc / 2 - 7, 0], [-Lc / 2 + 7, 0], [-Lc / 2 + 7, -nd], [-Lc / 2 + 4, -nd], [-Lc / 2 + 4, 0], [-Lc / 2, 0]])


def build_finger_pads():
    grp = "손가락 첫마디 패드"
    add_part(Part("F0", "손가락 받침 가운데 겹", cradle_profile(FPAD_L, FPAD_C - FPAD_TUN, FPAD[0]), group=grp, flute="u",
                  note=f"바깥 겹보다 {FPAD_TUN:.0f} 낮음 -> 아래로 실이 지나감"))
    add_part(Part("F0s", "손가락 받침 바깥 겹", cheek_profile(FPAD_L, FPAD_C, 2.0), group=grp, flute="u",
                  note="손가락 표시선 양쪽에 세워 붙임"))
    for i, F in enumerate(FP_FRAMES):
        place("F0", F @ Tm(0, 0, 0), "X,Y,Z", -T / 2, T / 2, C2)
        place("F0s", F, "X,Y,Z", -1.5 * T, -T / 2, C1)
        place("F0s", F, "X,Y,Z", T / 2, 1.5 * T, C1)
        tl = FPAD_TILTS[i % len(FPAD_TILTS)] if POSE["pad_tilt"] else None
        place_stack(F, FPAD, ["P2", "P3"], tl)


def build_pad(H, place_it=True, tilts=None):
    grp = "손바닥 프랙탈 패드"
    Lc = PAD[0]["L"] + 4
    hold = cradle_profile(Lc, PAD_C, PAD[0])
    # 받침: 가운데 겹(홈) + 바깥 2겹(고무줄 걸이 홈이 있는 직사각형)
    cheek = cheek_profile(Lc, PAD_C)
    add_part(Part("P0", "받침 가운데 겹 (원호 홈)", hold, group=grp, flute="u", note="1장"))
    add_part(Part("P0s", "받침 바깥 겹", cheek, group=grp, flute="u", note="2장. 위 작은 홈 = 고무줄 걸이"))
    kids = child_positions(PAD)
    for i, p in enumerate(PAD):
        ch = [(u_, PAD[i + 1]) for u_ in kids[i]] if i + 1 < len(PAD) else []
        leaf = i == len(PAD) - 1
        add_part(Part(f"P{i + 1}", f"{i + 1}단 시소" + ("" if leaf else " 가운데 겹"), rocker_profile(p, ch), group=grp, flute="u",
                      note=f"원호 R{p['R']:.1f} · 회전 ±{lvl_theta(p):.0f}°" + ("" if not FINGER_PADS else " · 손가락 패드와 공용")))
        if not leaf:
            add_part(Part(f"P{i + 1}s", f"{i + 1}단 시소 바깥 겹", rect(-p["L"] / 2, -p["D"], p["L"] / 2, 0), group=grp, flute="u",
                          note="직사각형. 가운데 겹 양옆에 붙여 자식 시소를 옆에서 잡아 줌"))
    if not place_it:
        return
    Mm = H @ Tm(0, -T - PAD_C, PAD_Z) @ S_PAD
    ANCH["pad_frame"] = Mm
    place("P0", Mm, "X,Y,Z", -T / 2, T / 2, C2)
    place("P0s", Mm, "X,Y,Z", -1.5 * T, -T / 2, C1)
    place("P0s", Mm, "X,Y,Z", T / 2, 1.5 * T, C1)
    if tilts is None and POSE["pad_tilt"]:
        tilts = [4, [-8, 6], [10, -6, 8, -10]]

    place_stack(Mm, PAD, [f"P{i + 1}" for i in range(len(PAD))], tilts)
    # 비교용 평판 패드 (같은 받침 크기·높이) - 템플릿 전용
    hgt = PAD_C + sum(lvl_H(q) for q in PAD)
    add_part(Part("P9", "비교용 평판 패드", rect(-Lc / 2, -PAD_C, Lc / 2, hgt - PAD_C), group=grp, flute="u", extra_qty=3,
                  note="3장을 겹쳐 붙임. 프랙탈 패드와 바꿔 끼워 '평판 vs 프랙탈' 비교"))


# ================================================================== 팔
def tube(code, name, outer, length, frame, z0, holes_side=(), slots_top=()):
    a = outer / 2
    gl = 15.0
    net = rect(0, 0, 4 * outer + gl, length)
    folds = [((outer * k, 0), (outer * k, length)) for k in range(1, 5)]
    holes = []
    for z, r in holes_side:
        holes += [(outer * 1.5, z - z0, r), (outer * 3.5, z - z0, r)]
    p = add_part(Part(code, f"{name} 전개도", net, holes=holes, folds=folds, group="팔", flute="u", extra_qty=1,
                      note=f"{outer:.0f}□ 튜브, 길이 {length:.0f}. 점선을 접고 풀칠 날개({gl:.0f})를 안쪽으로 붙임"))
    marks = []
    for z, w in slots_top:
        zz = z - z0
        marks += [((outer * 0.5 - w / 2, zz - 3), (outer * 0.5 + w / 2, zz - 3)), ((outer * 0.5 + w / 2, zz - 3), (outer * 0.5 + w / 2, zz + 3)),
                  ((outer * 0.5 + w / 2, zz + 3), (outer * 0.5 - w / 2, zz + 3)), ((outer * 0.5 - w / 2, zz + 3), (outer * 0.5 - w / 2, zz - 3))]
    p.marks = marks
    add_part(Part(f"_{code}h", "", rect(-a, z0, a, z0 + length), template=False))
    add_part(Part(f"_{code}v", "", rect(-a + T, z0, a - T, z0 + length), template=False))
    S = np.array([[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])
    place(f"_{code}h", frame, "X,Z,Y", a - T, a, C1)
    place(f"_{code}h", frame, "X,Z,Y", -a, -a + T, C1)
    place(f"_{code}v", frame @ S, "X,Z,Y", a - T, a, C2)
    place(f"_{code}v", frame @ S, "X,Z,Y", -a, -a + T, C2)


def build_arm():
    bx, by, bz = BOX
    add_part(Part("_bxt", "", rect(-bx / 2, -by / 2, bx / 2, by / 2), template=False))
    add_part(Part("_bxs", "", rect(-bx / 2, T, bx / 2, bz - T), template=False))
    add_part(Part("_bxe", "", rect(-by / 2 + T, T, by / 2 - T, bz - T), template=False))
    I = np.eye(4)
    place("_bxt", I, "X,Y,Z", 0, T, C_BOX)
    # 윗면은 어깨 구멍(슬롯) 주변을 비워서 그림: 슬롯 앞뒤 두 조각
    add_part(Part("_bxt1", "", rect(-bx / 2, SH_Y + 30, bx / 2, by / 2), template=False))
    add_part(Part("_bxt2", "", rect(-bx / 2, -by / 2, bx / 2, SH_Y - 30), template=False))
    add_part(Part("_bxt3", "", rect(-bx / 2, SH_Y - 30, -24, SH_Y + 30), template=False))
    add_part(Part("_bxt4", "", rect(24, SH_Y - 30, bx / 2, SH_Y + 30), template=False))
    for c in ("_bxt1", "_bxt2", "_bxt3", "_bxt4"):
        place(c, I, "X,Y,Z", bz - T, bz, "#C2AE96")
    place("_bxs", I, "X,Z,Y", by / 2 - T, by / 2, C_BOX)
    place("_bxs", I, "X,Z,Y", -by / 2, -by / 2 + T, C_BOX)
    place("_bxe", I @ np.array([[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]]), "X,Z,Y", bx / 2 - T, bx / 2, "#A8937C")
    place("_bxe", I @ np.array([[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]]), "X,Z,Y", -bx / 2, -bx / 2 + T, "#A8937C")
    add_part(Part("BOX", "택배 상자 (받침·어깨)", rect(0, 0, 10, 10), group="팔", template=False, extra_qty=1,
                  note=f"약 {bx:.0f}×{by:.0f}×{bz:.0f}. 윗면에 45×60 구멍, 옆면 양쪽에 Ø6 축 구멍. 안에 물병(무게추)"))
    ANCH["shoulder"] = np.array([0, SH_Y, SH_Z])
    LINES.append((np.array([[-bx / 2 - 6, SH_Y, SH_Z], [bx / 2 + 6, SH_Y, SH_Z]]), "#C49A5A", 5.0, "나무젓가락 축"))
    O = np.array([[-1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1.]])   # z->앞(+Y), y->위(+Z)
    U = Tm(0, SH_Y, SH_Z) @ O @ Rx(POSE["shoulder"])
    tube("A1", "상박", UA["outer"], UA["length"], U, -UA["hole0"], holes_side=[(0.0, 3.0), (UA["hole1"] - UA["hole0"], 3.0)])
    el = UA["hole1"] - UA["hole0"]
    F = U @ Tm(0, 0, el) @ Rx(POSE["elbow"])
    tube("A2", "하박", FA["outer"], FA["length"], F, -FA["hole0"], holes_side=[(0.0, 3.0)],
         slots_top=[(150.0, 8.0), (35.0, 3.0)])
    ANCH["elbow"] = W(U, (0, 0, el))
    LINES.append((np.array([W(U, (-30, 0, el)), W(U, (30, 0, el))]), "#C49A5A", 5.0, "나무젓가락 축"))
    wr = FA["length"] - FA["hole0"]
    ANCH["wrist"] = W(F, (0, 0, wr))
    H = F @ Tm(0, 0, wr)
    # 휘플트리 + 당김 고리 (하박 윗면)
    yt = FA["outer"] / 2
    def bar(code, name, L, hx, note):
        add_part(Part(code, name, rect(-L / 2, -5, L / 2, 5), holes=[(x, 0, 1.2) for x in hx], group="손 구동", flute="u", note=note))
    bar("W1", "휘플트리 메인 막대", 60, [-26, 0, 26], "엄지 : (검지+중지+약지) = 1:1")
    bar("W2", "휘플트리 막대 A", 48, [-21, 7, 21], "당김 구멍을 치우치게 → 검지 : (중지+약지) = 1:2")
    bar("W3", "휘플트리 막대 B", 30, [-12, 0, 12], "중지 : 약지 = 1:1")
    ring = np.vstack([circle_poly(0, 0, 20, 10)])
    add_part(Part("W4", "당김 고리", ring, holes=[(0, 0, 11.0), (0, 16, 1.2)], group="손 구동", flute="u", extra_qty=0,
                  note="2장 겹침. 손가락을 넣어 당김. 하박 끝 V홈에 실을 끼우면 잡은 채로 고정"))
    for code, z, x in (("W3", 120, 6), ("W2", 100, 0), ("W1", 78, -6)):
        place(code, F @ Tm(x, 0, z), "X,Z,Y", yt, yt + T, C3)
    place("W4", F @ Tm(0, 0, 50), "X,Z,Y", yt, yt + T, C2)
    place("W4", F @ Tm(0, 0, 50), "X,Z,Y", yt + T, yt + 2 * T, C1)
    ANCH["whiffle"] = W(F, (0, yt + T, 100))
    ANCH["ring"] = W(F, (0, yt + 2 * T, 50))
    LINES.append((np.array([W(F, (0, 0, wr)), W(F, (0, 0, 160)), W(F, (0, yt, 150)), W(F, (6, yt + T, 125))]), "#D23C3C", 1.1, "텐던(치실)"))
    LINES.append((np.array([W(F, (-6, yt + T, 78)), W(F, (0, yt + T, 66))]), "#D23C3C", 1.1, "텐던(치실)"))
    return H


def build_all(pose=None):
    if pose:
        POSE.update(pose)
    PARTS.clear(); PLACED.clear(); LINES.clear(); ANCH.clear(); FP_FRAMES.clear()
    H = build_arm()
    build_hand(H)
    return H


def build_hand_alone(pose=None):
    if pose:
        POSE.update(pose)
    PARTS.clear(); PLACED.clear(); LINES.clear(); ANCH.clear(); FP_FRAMES.clear()
    build_hand(np.eye(4))


if __name__ == "__main__":
    build_all()
    n = 0
    for c, p in PARTS.items():
        if p.template or c == "BOX":
            print(f"{c:5s} x{qty(c):2d}  {p.name}")
            n += qty(c)
    print("total pieces:", n)
