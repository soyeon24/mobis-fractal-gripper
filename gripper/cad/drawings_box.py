"""
[상자 버전] A3 설계 도면 5장 (PDF + 시트별 PNG).
python drawings_box.py  ->  out/도면_상자그리퍼_A3.pdf, out/sheets/DWG-0x.png
"""
from __future__ import annotations
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle, Circle, Polygon, Arc
import geom, model_box as mb, zrender as zr
from geom import T, lvl_H, lvl_theta, child_positions
from render import view_matrix, view_basis
from sheetkit import (new_sheet, dim, mdim, leader, note_box, view_label, draw_outline, draw_part, tf,
                      SHEETS, OUT, INK, DIMC, A3)

FOLD_C = "#7a3e9d"
GSM = 0.055          # 골판지 무게 g/cm² (B골 약 550 g/m²)
POSE0 = dict(mb.POSE)
BUILD_POSE = {**POSE0, **dict(mcp=10, pip=12, dip=8, th_fold=40, th_ip=10)}


# ------------------------------------------------------------------ 3D 이미지를 도면에 붙이기
def put3d(ax, R, x0, y0, sc, lines=None, filter_fn=None, ppm=None, fit=None):
    """z버퍼 렌더를 (x0,y0) 왼쪽 아래에 척도 sc로 붙임. fit=(w,h) 주면 그 상자에 맞춰 sc 자동.
    반환: P(p)->도면 좌표, (w,h)."""
    if fit is not None:
        img, ext = zr.zrender(R, 2.0, lines, filter_fn)
        sc = min(fit[0] / (ext[1] - ext[0]), fit[1] / (ext[3] - ext[2]))
    ppm = ppm or max(2.5, 11.0 * sc)
    img, ext = zr.zrender(R, ppm, lines, filter_fn)
    pid_alpha = (img.sum(-1) < 2.999).astype(float)          # 흰 배경은 투명
    rgba = np.dstack([img, pid_alpha])
    w, h = (ext[1] - ext[0]) * sc, (ext[3] - ext[2]) * sc
    xl, yl = ax.get_xlim(), ax.get_ylim()
    ax.imshow(rgba, extent=(x0, x0 + w, y0, y0 + h), origin="upper", interpolation="lanczos", zorder=1)
    ax.set_xlim(*xl); ax.set_ylim(*yl)

    def P(p):
        q = R @ np.asarray(p, float)
        return np.array([x0 + (q[0] - ext[0]) * sc, y0 + (q[1] - ext[2]) * sc])
    return P, (w, h), sc


def flute_arrow(ax, code, origin, sc, rot=0.0, at=None, L=8.0):
    p = geom.PARTS[code]
    if not p.flute:
        return
    x0, y0, x1, y1 = p.bbox
    c = np.array(at if at is not None else ((x0 + x1) / 2, y0 + (y1 - y0) * 0.22))
    d = np.array([1.0, 0]) if p.flute == "u" else np.array([0, 1.0])
    A_, B_ = tf(c - d * L / 2, origin, sc, rot), tf(c + d * L / 2, origin, sc, rot)
    ax.annotate("", A_, B_, arrowprops=dict(arrowstyle="<->", lw=0.4, color="#2b6e3f", mutation_scale=4), zorder=6)
    m = (A_ + B_) / 2
    ax.text(m[0] + (1.2 if p.flute == "v" else 0), m[1] + (1.2 if p.flute == "u" else 0), "골", fontsize=4.2,
            color="#2b6e3f", zorder=6)


def legend_lines(ax, x, y):
    ax.plot([x, x + 8], [y, y], ls=(0, (3, 2)), lw=0.6, color=FOLD_C); ax.text(x + 10, y, "접는 선 (볼펜으로 눌러 긋기)", fontsize=5.5, va="center")
    ax.plot([x, x + 8], [y - 4, y - 4], lw=0.5, color=INK); ax.text(x + 10, y - 4, "빨대 붙일 자리", fontsize=5.5, va="center")
    ax.annotate("", (x, y - 8), (x + 8, y - 8), arrowprops=dict(arrowstyle="<->", lw=0.4, color="#2b6e3f", mutation_scale=4))
    ax.text(x + 10, y - 8, "골판지 골 방향", fontsize=5.5, va="center")
    ax.add_patch(Circle((x + 4, y - 12), 1.3, fc="white", ec=INK, lw=0.4)); ax.text(x + 10, y - 12, "구멍 (송곳)", fontsize=5.5, va="center")


def parts_rows():
    rows = []
    for c, p in geom.PARTS.items():
        if not (p.template or c == "BOX"):
            continue
        q = geom.qty(c)
        x0, y0, x1, y1 = p.bbox
        size = f"{x1 - x0:.0f}×{y1 - y0:.0f}" if c != "BOX" else "×".join(f"{v:.0f}" for v in mb.BOX)
        rows.append((c, p.name, q, size, p.group, p))
    return rows


def weight_estimate():
    g = 0.0
    for c, name, q, size, grp, p in parts_rows():
        if c == "BOX":
            bx, by, bz = mb.BOX
            g += 2 * (bx * by + bx * bz + by * bz) / 100 * GSM
        else:
            g += p.area_cm2 * q * GSM
    extras = 2 * 4.0 + 8 * 0.5 + 2.0 + 6 * 0.4 + 6.0   # 젓가락2, 빨대 8조각, 치실, 고무줄, 풀·테이프
    return g, extras


# ================================================================== DWG-01
def sheet01():
    mb.build_all(dict(POSE0))
    fig, ax = new_sheet("DWG-01", "전체 조립도 · 부품표 · 사양", "약 1:2.2 (3D 투상)")
    R = view_matrix(40, 16)
    P, (w, h), sc = put3d(ax, R, 30, 108, 0.0, lines=mb.LINES, fit=(200, 160))
    A = dict(mb.ANCH)
    leader(ax, P(A["elbow"]), (40, 264), "팔꿈치 축 (나무젓가락)")
    leader(ax, P(A["shoulder"]), (18, 228), "어깨 축 (나무젓가락)\n위아래로 회전")
    leader(ax, P(A["ring"]), (128, 272), "당김 고리 (손가락을 걸어 당김)")
    leader(ax, P(A["whiffle"]), (158, 254), "휘플트리 막대 3개 (힘 나눔)")
    leader(ax, P(A["wrist"]), (200, 222), "손목 (고정)\n실 4가닥이 하박 안으로")
    leader(ax, P(A["tip1"]), (214, 150), "손 판 1장\n손가락 3 + 엄지")
    leader(ax, P((80, -125, 60)), (18, 112), "택배 상자 (받침)\n안에 물병 무게추")
    mb.build_hand_alone(dict(BUILD_POSE))
    P2, (w2, h2), _ = put3d(ax, view_matrix(-115, 25), 45, 40, 0, lines=mb.LINES, fit=(55, 62))
    A2 = mb.ANCH
    leader(ax, P2(A2["palm"]), (92, 70), "손바닥 3단 프랙탈 패드 (DWG-03)")
    if mb.FINGER_PADS:
        leader(ax, P2(A2["fpad2"]), (92, 92), "손가락·엄지 첫마디 패드 (DWG-06)")
    leader(ax, P2(A2["thumb_tip"]), (20, 76), "엄지\n(마주 봄)")
    ax.text(45 + w2 / 2, 35, "손바닥 쪽", fontsize=6.5, weight="bold", ha="center")
    mb.build_all(dict(POSE0))
    # ---- 부품표
    x0, ytop = 246, 283
    ax.text(x0, ytop, "부품표 (택배 상자 골판지에서 자름)", fontsize=8.5, weight="bold", va="center")
    cols = [x0, x0 + 10, x0 + 70, x0 + 80, x0 + 101]
    yy = ytop - 6
    for cx, t in zip(cols, ("번호", "이름", "수량", "크기(mm)", "메모")):
        ax.text(cx, yy, t, fontsize=5.6, weight="bold", va="center")
    ax.plot([x0, 412], [yy - 1.8, yy - 1.8], lw=0.4, color=INK)
    yy -= 4.6
    grp_prev = None
    total = 0
    for c, name, q, size, grp, p in parts_rows():
        if grp != grp_prev:
            ax.text(x0, yy, f"[{grp}]", fontsize=5.4, color="#7a3e00", weight="bold", va="center"); yy -= 3.3
            grp_prev = grp
        memo = {"H1": "관절=접는 선", "H2": "구멍 Ø4 ×4", "P0": "원호 홈", "P1": "R14", "P2": "R10", "P3": "R6.5",
                "P9": "비교 시험용", "A1": "40□ 튜브", "A2": "30□ 튜브", "W4": "2장 겹침", "BOX": "구멍만 뚫음"}.get(c, "")
        ax.text(cols[0], yy, c, fontsize=5.2, va="center"); ax.text(cols[1], yy, name[:22], fontsize=5.2, va="center")
        ax.text(cols[2], yy, str(q), fontsize=5.2, va="center"); ax.text(cols[3], yy, size, fontsize=5.2, va="center")
        ax.text(cols[4], yy, memo, fontsize=5.0, va="center")
        total += q if c != "BOX" else 0
        yy -= 3.15
    ax.plot([x0, 412], [yy + 1.4, yy + 1.4], lw=0.4, color=INK)
    ax.text(x0, yy - 1.5, f"재단 부품 합계 {total}장 (예비 포함) + 택배 상자 1개", fontsize=5.6, va="center", weight="bold")
    # ---- 사양
    g, ex = weight_estimate()
    spec = [
        "형태: 핸드형 4손가락 (검지·중지·약지 + 마주 보는 엄지) + 2관절 팔",
        "관절: 손가락 3×3 + 엄지 2 = 11 (접는 선 관절) / 팔 2 (젓가락 축)",
        "구동: 손가락 1개로 당김 고리 → 휘플트리 → 실 4가닥 (전부 손 구동)",
        "      엄지 1/2 · 검지 1/6 · 중지 1/6 · 약지 1/6 로 힘이 나뉨",
        "복원: 손등 고무줄 + 패드 시소 고무줄 / 팔 자세는 축 마찰로 유지",
        ("패드: 손바닥 3단(접촉 4곳) + 손가락·엄지 첫마디 2단 4개(2곳씩) = 12곳" if mb.FINGER_PADS
         else "패드: 손바닥 3단 프랙탈(휘플트리형) 시소 7개 → 접촉점 4곳"),
        f"크기: 상자 {mb.BOX[0]:.0f}×{mb.BOX[1]:.0f}×{mb.BOX[2]:.0f} + 팔 길이 약 450 / 손 90×240",
        f"무게(추정): 골판지 약 {g:.0f} g + 빨대·젓가락·실 약 {ex:.0f} g = 약 {g + ex:.0f} g",
        "          (물병 무게추 제외, 상자 실측 무게로 고칠 것)",
        "재료: 택배 상자, 빨대, 치실, 고무줄, 나무젓가락, 목공풀·테이프",
        "금지 항목 없음: 모터·3D 출력·완제품·경첩·기어·스프링 안 씀",
    ]
    note_box(ax, x0, yy - 6, 166, spec, title="사양", fs=5.5, lh=3.6)
    legend_lines(ax, 150, 62)


# ================================================================== DWG-02 손 판
def sheet02():
    mb.build_hand_alone(dict(BUILD_POSE))
    fig, ax = new_sheet("DWG-02", "손 판 H1 · 손바닥 보강판 H2 (실제 크기)", "1:1")
    o = np.array([136.0, 58.0])
    draw_part(ax, "H1", o, 1.0, fc="#EAD7BD", label=False)
    ax.text(*(o + (-8, 50)), "H1 손 판", fontsize=8, weight="bold", ha="center", color="#5a2d0c")
    flute_arrow(ax, "H1", o, 1.0, at=(10, 20), L=12)
    X, z0, z1 = mb.TH_ROOT
    zt = mb.PALM_H + sum(mb.PH)
    # 치수
    dim(ax, o + (-45, 0), o + (45, 0), -38, "90")
    dim(ax, o + (45, 0), o + (45, 95), -11, "95")
    z = mb.PALM_H
    for k, L in enumerate(mb.PH):
        dim(ax, o + (38, z), o + (38, z + L), -7, f"{L:.0f}")
        z += L
    dim(ax, o + (-27, zt + 3), o + (0, zt + 3), 2, "27")
    dim(ax, o + (0, zt + 3), o + (27, zt + 3), 2, "27")
    dim(ax, o + (16, mb.PALM_H + 25), o + (38, mb.PALM_H + 25), 0, "22", fs=5.2)
    dim(ax, o + (11, 0), o + (11, -mb.TAB_L), 8, "30")
    dim(ax, o + (-11, -mb.TAB_L), o + (11, -mb.TAB_L), -5, "22")
    dim(ax, o + (X, z0), o + (X, z1), 6, f"{z1 - z0:.0f}", fs=5.2)
    dim(ax, o + (X, 0), o + (X, z0), 6, f"{z0:.0f}", fs=5.2)
    u, n = mb.thumb_axes(); u2, n2 = u[[0, 2]], n[[0, 2]]
    Cc = np.array([X, (z0 + z1) / 2]); h = (z1 - z0) / 2 / abs(n2[1]) * 0 + 15
    c1 = Cc + u2 * mb.TH_LEN[0]; c2 = Cc + u2 * sum(mb.TH_LEN)
    dim(ax, o + Cc, o + c1, h + 7, f"{mb.TH_LEN[0]:.0f}")
    dim(ax, o + c1, o + c2, h + 7, f"{mb.TH_LEN[1]:.0f}")
    # 엄지 각도
    ax.plot(*np.array([o + Cc, o + Cc + (0, 30)]).T, lw=0.3, color=DIMC, ls=(0, (2, 2)))
    ax.add_patch(Arc(o + Cc, 44, 44, theta1=90, theta2=90 + mb.TH_ANG, lw=0.4, color=DIMC))
    ax.text(*(o + Cc + (-9, 25)), f"{mb.TH_ANG:.0f}°", fontsize=6, color=DIMC)
    leader(ax, o + (27, mb.HOLE_Z), (196, 160), f"Ø4 구멍 ×3 (손바닥 아래에서 {mb.HOLE_Z:.0f})\n실이 손등으로 넘어감", fs=5.5)
    leader(ax, o + mb.TH_HOLE, o + (-75, -20), "엄지 실 구멍 Ø4", fs=5.5, ha="right")
    leader(ax, o + (X, 40), o + (-90, 12), "엄지 뿌리 접는 선\n(골과 직각 → 세게 눌러 긋기)", fs=5.5, ha="right")
    leader(ax, o + (0, 45), o + (-18, 64), "패드 자리 (DWG-03)", fs=5.5, ha="right")
    ax.add_patch(Rectangle(o + (-mb.PAD[0]["L"] / 2 * 0 - 6, mb.PAD_Z - 30), 12, 60, fill=False, ls=(0, (1, 1.5)), lw=0.8, ec="#a33", zorder=4))
    # H2
    o2 = np.array([249.0, 58.0])
    draw_part(ax, "H2", o2, 1.0, fc="#E3CDAF", label=False, mirror=True)
    ax.text(*(o2 + (0, 60)), "H2 보강판 (손등 쪽에서 본 모양 · 엄지 구멍이 오른쪽)", fontsize=6.5, weight="bold", ha="center", color="#5a2d0c")
    flute_arrow(ax, "H2", o2, 1.0, at=(-30, 20), L=12)
    dim(ax, o2 + (-45, mb.PALM_H - 2), o2 + (45, mb.PALM_H - 2), 4, "90")
    dim(ax, o2 + (45, 0), o2 + (45, mb.PALM_H - 2), -5, f"{mb.PALM_H - 2:.0f}")
    ax.text(*(o2 + (0, -40)), "H1과 겹쳐 구멍을 같이 뚫음", fontsize=5.3, ha="center")
    # 3D 손바닥 쪽
    R1 = view_matrix(-115, 25)
    P1, (w1, h1), s1 = put3d(ax, R1, 200, 168, 0, lines=mb.LINES, fit=(86, 94))
    view_label(ax, 200 + w1 / 2, 268, "손바닥 쪽 (살짝 쥔 상태)", fs=6.5)
    R2 = view_matrix(65, 20)
    P2, (w2, h2), s2 = put3d(ax, R2, 300, 170, 0, lines=mb.LINES, fit=(60, 92))
    view_label(ax, 300 + w2 / 2, 268, "손등 쪽", fs=6.5)
    leader(ax, P2(mb.W(np.eye(4), (0, T + 3, 40))), (372, 205), "손등 빨대\n→ 손목 탭으로 모음", fs=5.3)
    leader(ax, P2(mb.W(np.eye(4) @ geom.Tm(27, 0, 95) @ geom.Rx(10) @ geom.Tm(0, 0, 40), (0, 1, 0))), (372, 240),
           "고무줄 (손등)\n손가락을 펴 줌", fs=5.3)
    notes = [
        "1  H1 윤곽을 커터로 자름. 골 방향 = 가로 (화살표).",
        "2  점선(관절)을 다 쓴 볼펜으로 세게 눌러 긋고",
        "   손바닥 쪽으로 여러 번 접었다 폄 → 부드러운 관절.",
        "3  H2를 손등 쪽에 목공풀로 붙임 (손가락 부분은 안 붙임).",
        "4  두 장을 겹친 채 Ø4 구멍 4개를 송곳으로 뚫음.",
        "5  빨대 자르기: 마디마다 (마디 길이 - 10) mm",
        ("   중간·끝마디 6개 + 엄지 끝마디 1개 (첫마디는 패드 터널)," if mb.FINGER_PADS
         else "   손바닥 쪽 손가락 마디 9개 + 엄지 2개,"),
        "   손등 쪽 4개 (구멍 → 손목 탭).  글루건/테이프로 붙임.",
        "6  치실을 손끝에서 매듭 + 테이프로 고정 → 마디 빨대",
        "   → 관절 아래 구멍 → 손등 빨대 → 탭 아래로.",
        "7  손등에 고무줄: 손끝 ~ 손바닥 손등 (테이프로 고정).",
        "   고무줄이 세면 손가락이 안 굽음 → 얇은 것 사용.",
        "8  엄지는 뿌리 선을 따라 손바닥 앞쪽으로 40~55° 접어",
        "   글루건 한 점으로 각도 고정 (마주 보는 엄지).",
    ]
    note_box(ax, 302, 162, 110, notes, title="만드는 순서 (손)", fs=5.1, lh=3.5)
    legend_lines(ax, 306, 104)


# ================================================================== DWG-03 프랙탈 패드
def pad_profile(ax, origin, sc, tilts=None, color_leaf="#E0C39A", holder="P0", levels=None, codes=None):
    levels = levels or mb.PAD
    codes = codes or [f"P{i + 1}" for i in range(len(levels))]
    draw_part(ax, holder, origin, sc, fc="#E9D9C2", label=False)
    kids = child_positions(levels)
    Rm = lambda d: np.array([[math.cos(math.radians(d)), -math.sin(math.radians(d))],
                             [math.sin(math.radians(d)), math.cos(math.radians(d))]])
    leaves = []

    def rec(i, o, ang, path):
        p = levels[i]
        a = 0 if tilts is None else (tilts[i][path] if isinstance(tilts[i], (list, tuple)) else tilts[i])
        ang2 = ang + a
        centre = o + Rm(ang) @ np.array([0, lvl_H(p)])
        Q = (Rm(ang2) @ geom.PARTS[codes[i]].outline.T).T + centre
        leaf = i == len(levels) - 1
        ax.add_patch(Polygon(Q * sc + origin, closed=True, fc=color_leaf if leaf else "#C9A47C", ec=INK, lw=0.5, zorder=3 + i))
        ax.plot(*(centre * sc + origin), marker="+", color="#c0392b", ms=4.5, mew=0.7, zorder=10)
        if leaf:
            leaves.append((centre, ang2))
        else:
            for j, uc in enumerate(kids[i]):
                rec(i + 1, centre + Rm(ang2) @ np.array([uc, 0]), ang2, path * 2 + j)
    rec(0, np.array([0.0, 0.0]), 0.0, 0)
    return leaves


def sheet03():
    mb.build_hand_alone(dict(BUILD_POSE))
    fig, ax = new_sheet("DWG-03", "손바닥 3단 프랙탈 패드 (2배 확대)", "2:1")
    sc = 2.0
    Lc = mb.PAD[0]["L"] + 4
    # 정면(가운데 겹) - 평상시
    o1 = np.array([80.0, 205.0])
    pad_profile(ax, o1, sc)
    view_label(ax, o1[0], 278, "A. 평상시 (가운데 겹 단면)")
    dim(ax, o1 + (-Lc, -mb.PAD_C * sc), o1 + (Lc, -mb.PAD_C * sc), -6, f"{Lc:.0f}")
    hgt = mb.PAD_C + sum(lvl_H(q) for q in mb.PAD)
    dim(ax, o1 + (Lc, -mb.PAD_C * sc), o1 + (Lc, (hgt - mb.PAD_C) * sc), -6, f"{hgt:.1f}")
    yy = 0
    for i, p in enumerate(mb.PAD):
        dim(ax, o1 + (-Lc, yy * sc), o1 + (-Lc, (yy + lvl_H(p)) * sc), 4 + 0 * i, f"{lvl_H(p):.1f}", fs=5)
        yy += lvl_H(p)
    ax.text(o1[0], 270, "빨간 + = 원호 중심 = 위 시소 접촉면의 가운데", fontsize=5.6, ha="center", color="#c0392b")
    # 기울어진 물체에 맞춤
    o2 = np.array([235.0, 205.0])
    tilts = [7, [-9, 8], [12, -8, 10, -12]]
    leaves = pad_profile(ax, o2, sc, tilts=tilts)
    view_label(ax, o2[0], 278, "B. 굴곡 있는 물체에 맞춰 각자 회전")
    # 물체 윤곽(대략) 그리기: 잎 접촉점 위를 지나는 곡선
    pts = []
    Rm = lambda d: np.array([[math.cos(math.radians(d)), -math.sin(math.radians(d))], [math.sin(math.radians(d)), math.cos(math.radians(d))]])
    for c, a in leaves:
        L3 = mb.PAD[2]["L"]
        pts += [c + Rm(a) @ np.array([-L3 / 2, 0]), c + Rm(a) @ np.array([L3 / 2, 0])]
    pts = np.array(sorted(pts, key=lambda q: q[0]))
    ax.plot(*(pts * sc + o2).T, color="#2c7fb8", lw=1.0, ls=(0, (4, 2)), zorder=20)
    ax.text(*(pts[-1] * sc + o2 + (3, 3)), "물체 표면", fontsize=5.5, color="#2c7fb8")
    # 부품 (2:1) - 두 줄
    rows = [(132, [("P0", "#E9D9C2"), ("P0s", "#E9D9C2"), ("P1", "#C9A47C")]),
            (98, [("P1s", "#E0C39A"), ("P2", "#C9A47C"), ("P2s", "#E0C39A"), ("P3", "#E0C39A")])]
    for y_row, items in rows:
        x = 22
        for code, fc in items:
            p = geom.PARTS[code]
            x0, y0, x1, y1 = p.bbox
            org = np.array([x - x0 * sc, y_row - y0 * sc])
            draw_part(ax, code, org, sc, fc=fc, label=False)
            ax.text(x + (x1 - x0) * sc / 2, y_row - 4.5, f"{code} ×{geom.qty(code)}  {p.name}", fontsize=5.6, ha="center",
                    weight="bold", color="#5a2d0c")
            mdim(ax, (x, y_row + (y1 - y0) * sc), (x + (x1 - x0) * sc, y_row + (y1 - y0) * sc), 3, sc, fs=5)
            x += (x1 - x0) * sc + 12
    view_label(ax, 350, 178, "C. 자를 부품 (2:1)", fs=7)
    if mb.FINGER_PADS:
        ax.text(305, 128, "P2·P2s·P3 수량은 손가락 패드(DWG-06)와\n같이 쓰는 전체 수량", fontsize=5.3, va="top",
                color="#8a3b12", linespacing=1.5)
    ax.text(350, 171, "실제 크기는 A4 템플릿 사용", fontsize=5.3, ha="center")
    ax.text(305, 118, "P1s·P2s = 가운데 겹과 같은 길이의\n직사각형. 가운데 겹 양옆에 붙여\n위 시소의 원호가 옆으로 빠지지 않게 함.",
            fontsize=5.3, va="top", linespacing=1.5)
    # 3D
    R3 = view_matrix(-60, 28)
    P3, (w3, h3), s3 = put3d(ax, R3, 318, 182, 0, filter_fn=lambda c: c.startswith("P"), fit=(80, 78))
    view_label(ax, 318 + w3 / 2, 278, "D. 조립 모습", fs=7)
    # 수치표
    tx, ty = 22, 84
    ax.text(tx, ty, "단별 치수 (mm)", fontsize=6.5, weight="bold")
    hdr = ["단", "길이 L", "몸통 D", "틈 g", "원호 R", "H=D+g", "홈 깊이", "회전 한계", "자식 위치"]
    cx = [tx, tx + 8, tx + 22, tx + 36, tx + 48, tx + 62, tx + 78, tx + 96, tx + 116]
    for c_, t_ in zip(cx, hdr):
        ax.text(c_, ty - 5, t_, fontsize=5.3, weight="bold")
    for i, p in enumerate(mb.PAD):
        r = [f"{i + 1}", f"{p['L']}", f"{p['D']}", f"{p['g']}", f"{p['R']}", f"{lvl_H(p):.1f}", f"{p['R'] - lvl_H(p):.1f}",
             f"±{lvl_theta(p):.0f}°", f"±{p['L'] / 4:.1f}" if i < 2 else "-"]
        for c_, t_ in zip(cx, r):
            ax.text(c_, ty - 9.5 - 4.2 * i, t_, fontsize=5.3)
    ax.text(tx, ty - 25, f"원호 홈 반지름 = 시소 원호 R + {geom.CLR} (칼 오차 여유).  받침 높이 {mb.PAD_C:.0f}.", fontsize=5.3)
    ax.text(tx, ty - 29.5, "회전 한계: (L/2)·sinθ - D(1-cosθ) ≤ g - 0.5 (모서리가 아래 시소에 닿기 전)", fontsize=5.3)
    rules = [
        "원리: 원호 중심이 접촉면 가운데에 있어서, 가운데를 누르는 힘은 시소를 돌리지 않고",
        "  양쪽 자식이 받는 힘이 같아질 때까지만 기울어짐 → 접촉점 4곳에 1/4씩 나뉨.",
        "  평판 패드는 굴곡·기울어진 면에 1~2곳만 닿아 미끄러지거나 한 점에 힘이 몰림.",
        "조립: ① P1, P2 가운데 겹 양옆에 바깥 겹(P1s, P2s)을 목공풀로 붙임",
        "  ② 받침 P0 양옆에 P0s 2장을 붙이고, 손바닥 가운데 패드 자리에 세로로 붙임",
        "  ③ 아래에서 위 순서로 끼움: P1 → P2 ×2 → P3 ×4 (원호를 홈에 얹기)",
        "  ④ 얇은 고무줄을 P0s 작은 홈에 걸고 맨 위 시소들 위로 느슨하게 넘겨 복원",
        "작은 조각(P2, P3)은 상자 모서리 두 겹 부분에서 자르고 잘린 면에 풀을 발라 굳힘.",
        "비교 시험: P9 3장을 붙인 평판 패드로 바꿔 끼워 같은 물체를 잡아 봄 (영상에 사용).",
    ]
    note_box(ax, 165, 88, 245, rules, title="원리 · 조립", fs=5.4, lh=3.6)


# ================================================================== DWG-04 팔
def sheet04():
    mb.build_all(dict(POSE0))
    fig, ax = new_sheet("DWG-04", "팔 (택배 상자 · 상박 · 하박)", "옆모습 1:3 / 전개도 1:2 / 상자 1:5")
    R = view_basis((0, 1, 0), (0, 0, 1))   # +X 쪽에서 본 옆모습
    sc = 1 / 3
    P, (w, h), _ = put3d(ax, R, 14, 146, sc, lines=mb.LINES)
    view_label(ax, 18 + w / 2, 278, "A. 옆모습 (1:3)")
    A = mb.ANCH
    leader(ax, P(A["shoulder"]), P(A["shoulder"]) + [20, -30], f"어깨 축: 상자 뒤에서 {mb.BOX[1] / 2 + mb.SH_Y:.0f}, 높이 {mb.SH_Z:.0f}", fs=5.5)
    leader(ax, P(A["elbow"]), P(A["elbow"]) + [16, 8], f"팔꿈치 축 (상박 구멍 간격 {mb.UA['hole1'] - mb.UA['hole0']:.0f})", fs=5.5)
    leader(ax, P(A["wrist"]), P(A["wrist"]) + [30, 22], f"손목: 하박 끝에 손 탭을 끼워 붙임\n(팔꿈치 축에서 {mb.FA['length'] - mb.FA['hole0']:.0f})", fs=5.5)
    # 전개도 1:2
    s2 = 0.5
    for code, ox, oy in (("A1", 205, 150), ("A2", 318, 150)):
        p = geom.PARTS[code]
        x0, y0, x1, y1 = p.bbox
        org = np.array([ox, oy])
        draw_part(ax, code, org, s2, fc="#EAD7BD", label=False)
        flute_arrow(ax, code, org, s2, at=((x1 - x0) * 0.5, (y1 - y0) * 0.5), L=20)
        outer = mb.UA["outer"] if code == "A1" else mb.FA["outer"]
        for k in range(4):
            mdim(ax, org + (outer * k * s2, (y1) * s2), org + (outer * (k + 1) * s2, y1 * s2), 3, s2, fs=4.6)
        mdim(ax, org + (outer * 4 * s2, y1 * s2), org + (x1 * s2, y1 * s2), 3, s2, fs=4.6)
        mdim(ax, org + (x1 * s2, 0), org + (x1 * s2, y1 * s2), -4, s2, fs=5)
        ax.text(org[0] + x1 * s2 / 2, oy - 6, f"{code} {p.name} ×{geom.qty(code)}", fontsize=6.3, ha="center", weight="bold", color="#5a2d0c")
        ax.text(org[0] + (x1 - 15) * s2 + 1, oy + y1 * s2 / 2, "풀칠\n날개", fontsize=4.5, ha="left", va="center")
        for cx, cy, r in p.holes:
            leader(ax, org + (cx * s2, cy * s2), org + (cx * s2 + 14, cy * s2 + 8), f"Ø{2 * r:.0f}", fs=4.8)
    ax.text(318 + 0.5 * 15, 150 + (150 + 15) * 0.5 + 6, "실 나가는 홈 8", fontsize=4.6)
    ax.text(318 + 0.5 * 15, 150 + (35 + 15) * 0.5 + 6, "실 잠금 V홈 3", fontsize=4.6)
    view_label(ax, 300, 280, "B. 상박·하박 전개도 (1:2)")
    # 상자 가공 1:5
    s5 = 0.2
    bx, by, bz = mb.BOX
    ox, oy = 30, 52
    ax.add_patch(Rectangle((ox, oy), bx * s5, by * s5, fc="#E3D5C3", ec=INK, lw=0.5))
    sy = oy + (by / 2 + mb.SH_Y) * s5
    ax.add_patch(Rectangle((ox + (bx / 2 - 22.5) * s5, sy - 30 * s5), 45 * s5, 60 * s5, fc="white", ec=INK, lw=0.5))
    dim(ax, (ox, oy), (ox + bx * s5, oy), -4, f"{bx:.0f}", fs=5)
    dim(ax, (ox + bx * s5, oy), (ox + bx * s5, oy + by * s5), -4, f"{by:.0f}", fs=5)
    leader(ax, (ox + bx * s5 / 2, sy), (ox + bx * s5 + 14, sy + 20), "윗면 구멍 45×60\n(상박이 지나감)", fs=5)
    view_label(ax, ox + bx * s5 / 2, oy + by * s5 + 8, "C. 상자 윗면 (1:5)", fs=6.5)
    ox2 = 100
    ax.add_patch(Rectangle((ox2, oy), by * s5, bz * s5, fc="#E3D5C3", ec=INK, lw=0.5))
    hx, hz = ox2 + (by / 2 + mb.SH_Y) * s5, oy + mb.SH_Z * s5
    ax.add_patch(Circle((hx, hz), 1.2, fc="white", ec=INK, lw=0.5))
    dim(ax, (ox2, oy), (hx, oy), -4, f"{by / 2 + mb.SH_Y:.0f}", fs=5)
    dim(ax, (ox2 + by * s5, oy), (ox2 + by * s5, hz), -4, f"{mb.SH_Z:.0f}", fs=5)
    leader(ax, (hx, hz), (hx + 10, hz + 14), "Ø6 축 구멍 (양쪽 옆면)", fs=5)
    view_label(ax, ox2 + by * s5 / 2, oy + by * s5 + 8, "D. 상자 옆면 (1:5)", fs=6.5)
    notes = [
        "1  A1·A2 전개도를 자르고 점선 4줄을 볼펜으로 긋고 접어",
        "   풀칠 날개를 안쪽에 붙여 사각 튜브로 만듦 (고무줄로 묶어 말림).",
        "2  튜브 끝에서 Ø6 구멍을 마주 보는 두 면에 같이 뚫음.",
        "3  상자 윗면 45×60 구멍, 옆면 Ø6 구멍. 상박을 넣고 젓가락 축을 꽂음.",
        "4  팔꿈치: 하박을 상박 끝 사이에 끼우고 젓가락 축 (구멍 빡빡하게",
        "   → 마찰로 각도 유지. 헐거우면 축에 종이를 감아 굵게).",
        "5  손 판의 탭(22×30)을 하박 끝에 끼워 목공풀로 고정 = 손목.",
        "6  실 4가닥을 하박 안으로 넣어 윗면 홈(8)으로 꺼내 휘플트리에 묶음.",
        "7  상자 안 뒤쪽에 물 채운 페트병 (넘어짐 방지).",
        "※ 상자 크기는 가진 상자에 맞춰 바꿔도 됨: 축 높이 = 상자 높이 - 25 정도.",
    ]
    note_box(ax, 175, 136, 236, notes, title="만드는 순서 (팔)", fs=5.4, lh=3.6)


# ================================================================== DWG-05 구동·재료·영상
def sheet05():
    mb.build_all(dict(POSE0))
    fig, ax = new_sheet("DWG-05", "손 구동 (휘플트리) · 재료 · 영상 계획", "부품 1:1 / 계통도 축척 없음")
    # 부품 1:1
    x = 22; yc = 250
    for code in ("W1", "W2", "W3", "W4"):
        p = geom.PARTS[code]
        x0, y0, x1, y1 = p.bbox
        if code == "W4":
            org = np.array([x - x0, 242.0])
        else:
            org = np.array([x - x0, yc])
        draw_part(ax, code, org, 1.0, fc="#EAD7BD", label=False)
        ytop = org[1] + y1
        mdim(ax, (x, ytop), (x + (x1 - x0), ytop), 3, 1.0, fs=5)
        if code != "W4":
            hx = [h_[0] for h_ in p.holes]
            for a_, b_ in zip(hx[:-1], hx[1:]):
                dim(ax, org + (a_, 0), org + (b_, 0), -9, f"{b_ - a_:.0f}", fs=4.8)
            ly = yc - 18
        else:
            ly = org[1] + y0 - 5
        ax.text(x + (x1 - x0) / 2, ly, f"{code} ×{geom.qty(code)}  {p.name}", fontsize=5.6, ha="center", weight="bold", color="#5a2d0c")
        x += (x1 - x0) + 16
    view_label(ax, 130, 271, "A. 휘플트리 막대 · 당김 고리 (1:1, 구멍 Ø2.4)")
    # 계통도
    def node(xy, t):
        ax.text(xy[0], xy[1], t, fontsize=6, ha="center", va="center",
                bbox=dict(fc="white", ec="#333", lw=0.6, boxstyle="round,pad=0.35"), zorder=5)
    def bar(xa, xb, y, t):
        ax.plot([xa, xb], [y, y], color="#8a6236", lw=3, solid_capstyle="butt", zorder=3)
        ax.text(xb + 3, y, t, fontsize=5.5, va="center")
    def rope(p, q):
        ax.plot([p[0], q[0]], [p[1], q[1]], color="#D23C3C", lw=1.0, zorder=2)
    yN = 192
    ring = (135, 114); bar(85, 185, 130, "W1  1 : 1"); rope(ring, (135, 130)); node(ring, "당김 고리 W4  (F)")
    rope((85, 130), (85, yN)); node((85, yN), "엄지  F/2")
    rope((185, 130), (185, 150)); bar(146, 205, 150, "W2  2 : 1")
    rope((146, 150), (146, yN)); node((146, yN), "검지  F/6")
    rope((205, 150), (205, 170)); bar(188, 222, 170, "W3  1 : 1")
    rope((188, 170), (188, yN)); node((188, yN), "중지  F/6")
    rope((222, 170), (222, yN)); node((222, yN), "약지  F/6")
    view_label(ax, 140, 212, "B. 실 계통도: 고리 하나를 당기면 4손가락이 나눠 받음")
    ax.text(22, 104, "한 손가락이 물체에 먼저 닿아 멈춰도 막대가 기울어 나머지 손가락이 계속 감김 (언더액추에이션).\n"
            "엄지 혼자 나머지 셋과 맞서므로 엄지에 F/2. 당긴 채로 실을 하박 V홈에 끼우면 잡은 상태로 고정.",
            fontsize=5.4, va="top", linespacing=1.6)
    # 재료표
    g, ex = weight_estimate()
    mats = [
        "택배 상자 (중간 크기 1개 + 골판지 판 A4 약 6장 분량)",
        "빨대 Ø5~6  4개 → 마디 길이 - 10 으로 잘라 약 15조각",
        "치실 약 2.5 m (4가닥: 엄지 0.6, 손가락 각 0.6)",
        "얇은 고무줄 6~8개 (손등 3 + 엄지 1 + 패드 1 + 예비)",
        "나무젓가락 2개 (어깨·팔꿈치 축)",
        "목공풀, 글루건(있으면), 투명 테이프, 500 mL 페트병 (무게추)",
        "도구: 커터칼, 쇠자, 다 쓴 볼펜(접는 선), 송곳, 가위, 연필",
        f"예상 무게: 약 {g + ex:.0f} g (물병 제외)",
    ]
    note_box(ax, 262, 278, 150, mats, title="재료 · 도구", fs=5.4, lh=3.6)
    steps = [
        "1  템플릿 A4를 '실제 크기'로 인쇄 → 100 mm 눈금자 확인",
        "2  상자에 템플릿을 대고 골 방향을 맞춰 자름 (DWG-01 부품표)",
        "3  손: DWG-02 순서 (관절 접기 → 보강판 → 빨대 → 치실 → 고무줄)",
        "4  패드: DWG-03 순서로 만들어 손바닥 가운데에 붙임",
        "5  팔: DWG-04 순서 (튜브 → 상자 구멍 → 젓가락 축 → 손목)",
        "6  휘플트리: 실 길이를 손가락을 편 상태에서 맞춰 묶음",
        "7  시험: 고리를 당겨 4손가락이 같이 감기는지, 엄지가 맞닿는지",
        "8  안 맞으면 실 길이·고무줄 세기·엄지 접는 각도만 조정",
    ]
    note_box(ax, 262, 236, 150, steps, title="조립 순서 (총 4~6시간)", fs=5.4, lh=3.6)
    video = [
        "0:00-0:30  팀원 음성 설명: 손 모양 4손가락 + 2관절 팔 + 프랙탈 패드",
        "0:30-0:50  구조: 손 판 접는 관절, 실·휘플트리, 패드 시소가 움직이는 모습",
        "0:50-1:20  강체: 기울어진 상자 → 평판 패드는 미끄러짐, 프랙탈 패드는 잡음",
        ("1:20-1:45  유연체: 스펀지·비닐봉지 (손가락이 감싸고 첫마디 패드가 굴곡 따라 기움)" if mb.FINGER_PADS
         else "1:20-1:45  유연체: 스펀지·비닐봉지 (손가락이 형상을 감쌈)"),
        "1:45-2:10  케이블: 묶인 충전 케이블 다발 감아 들기",
        "2:10-2:40  취성: 감자칩·달걀 (힘이 4곳으로 나뉘어 안 깨짐)",
        "2:40-2:55  팔로 집어서 옮겨 놓기 (어깨·팔꿈치 사용)",
        "※ 규정: 3분 이내, 4종 물성 중 2종 이상 성공 장면. 다른 물체 추가 가능.",
    ]
    note_box(ax, 22, 92, 232, video, title="영상 계획 (3분 이내, 휴대폰 촬영)", fs=5.4, lh=3.6)
    check = [
        "[O] 주재료 골판지(택배 상자) + 일상 재료 (빨대·치실·고무줄·젓가락)",
        "[O] 손으로 구동 (당김 고리 1개) · 모터 없음",
        "[O] 3D 출력물·완제품·경첩·기어·스프링 없음",
        "    관절 = 접는 선, 축 = 나무젓가락, 복원 = 고무줄",
        "[가산] 핸드형: 손가락 4개(엄지 마주 봄), 관절 11개",
        "[가산] 팔 구조: 어깨·팔꿈치 2관절 + 고정 손목",
        "[추가] 손바닥 프랙탈 패드 ↔ 평판 패드 비교 장면",
    ]
    note_box(ax, 262, 190, 150, check, title="규정 · 가산점 확인", fs=5.4, lh=3.6)


# ================================================================== DWG-06 손가락 패드
def sheet06():
    mb.build_hand_alone(dict(BUILD_POSE))
    fig, ax = new_sheet("DWG-06", "손가락·엄지 첫마디 패드 (2배 확대)", "2:1 / 3D 투상")
    sc = 2.0
    c, tun, Lf = mb.FPAD_C, mb.FPAD_TUN, mb.FPAD_L
    L0 = mb.PH[0]

    def finger_profile(o, tilts, title):
        # 손가락 첫마디 판(단면) + 바깥 겹(뒤, 점선) + 가운데 겹 + 시소 2단
        ax.add_patch(Polygon(np.array([[-L0 / 2, -c - T], [L0 / 2, -c - T], [L0 / 2, -c], [-L0 / 2, -c]]) * sc + o,
                             closed=True, fc="#C9A47C", ec=INK, lw=0.5, zorder=2))
        ch = geom.PARTS["F0s"].outline
        ax.add_patch(Polygon(ch * sc + o, closed=True, fc="#F3E9DA", ec="#6b5a46", lw=0.6, ls=(0, (3, 2)), zorder=1.5))
        leaves = pad_profile(ax, o, sc, tilts=tilts, holder="F0", levels=mb.FPAD, codes=["P2", "P3"])
        ax.plot([o[0] - (L0 / 2 + 6) * sc, o[0] + (L0 / 2 + 6) * sc], [o[1] + (-c + tun / 2) * sc] * 2, color="#D23C3C", lw=1.0, zorder=7)
        for xx, t_ in ((-L0 / 2, "MCP 접는 선"), (L0 / 2, "PIP 접는 선")):
            ax.plot([o[0] + xx * sc] * 2, [o[1] + (-c - T - 3) * sc, o[1] + (-c + 2) * sc], ls=(0, (3, 2)), lw=0.6, color=FOLD_C)
            ax.text(o[0] + xx * sc, o[1] + (-c - T - 5) * sc, t_, fontsize=5.2, ha="center", color=FOLD_C)
        view_label(ax, o[0], o[1] + 34 * sc, title)
        return leaves

    o1 = np.array([85.0, 196.0])
    finger_profile(o1, None, "A. 평상시 (가운데 겹 단면)")
    dim(ax, o1 + (-Lf / 2 * sc, -c * sc), o1 + (Lf / 2 * sc, -c * sc), -14, f"{Lf:.0f}")
    dim(ax, o1 + (-L0 / 2 * sc, (-c - T) * sc), o1 + (L0 / 2 * sc, (-c - T) * sc), -22, f"첫마디 {L0:.0f}")
    hgt = c + sum(lvl_H(q) for q in mb.FPAD)
    dim(ax, o1 + (Lf / 2 * sc, -c * sc), o1 + (Lf / 2 * sc, (hgt - c) * sc), -12, f"{hgt:.1f}")
    dim(ax, o1 + (-Lf / 2 * sc, -c * sc), o1 + (-Lf / 2 * sc, 0), 6, f"{c:.0f}", fs=5)
    leader(ax, o1 + (-20, (-c + tun / 2) * sc), (18, 242), f"실 터널 {T:.0f}×{tun:.0f} (치실만 지나감, 빨대 없음)", fs=5.5)
    leader(ax, o1 + (-Lf / 2 * sc + 3, -c * sc + 3), (18, 250), "바깥 겹 F0s (점선, 손가락 판에 붙음)", fs=5.5)
    leader(ax, o1 + (-14, -4), (18, 258), f"가운데 겹 F0 (바깥 겹보다 {tun:.0f} 높게 붙음)", fs=5.5)

    o2 = np.array([235.0, 196.0])
    leaves = finger_profile(o2, [-8, [12, -9]], "B. 굴곡에 맞춰 기운 모습")
    Rm = lambda d: np.array([[math.cos(math.radians(d)), -math.sin(math.radians(d))], [math.sin(math.radians(d)), math.cos(math.radians(d))]])
    pts = []
    L3 = mb.FPAD[-1]["L"]
    for cc, a in leaves:
        pts += [cc + Rm(a) @ np.array([-L3 / 2, 0]), cc + Rm(a) @ np.array([L3 / 2, 0])]
    pts = np.array(sorted(pts, key=lambda q: q[0]))
    ax.plot(*(pts * sc + o2).T, color="#2c7fb8", lw=1.0, ls=(0, (4, 2)), zorder=20)
    ax.text(*(pts[-1] * sc + o2 + (3, 3)), "물체 표면", fontsize=5.5, color="#2c7fb8")

    # 3D: 쥔 손
    mb.build_hand_alone({**POSE0, **dict(mcp=38, pip=42, dip=28, th_fold=58, th_ip=25)})
    P3d, (w3, h3), _ = put3d(ax, view_matrix(-70, 12), 318, 150, 0, lines=mb.LINES, fit=(88, 118))
    view_label(ax, 318 + w3 / 2, 278, "C. 쥔 모습", fs=7)

    # 부품 2:1
    x = 22; y_row = 104
    for code, fc in (("F0", "#E9D9C2"), ("F0s", "#E9D9C2")):
        p = geom.PARTS[code]
        x0, y0, x1, y1 = p.bbox
        org = np.array([x - x0 * sc, y_row - y0 * sc])
        draw_part(ax, code, org, sc, fc=fc, label=False)
        ax.text(x + (x1 - x0) * sc / 2, y_row - 4.5, f"{code} ×{geom.qty(code)}  {p.name}", fontsize=5.6, ha="center",
                weight="bold", color="#5a2d0c")
        mdim(ax, (x, y_row + (y1 - y0) * sc), (x + (x1 - x0) * sc, y_row + (y1 - y0) * sc), 3, sc, fs=5)
        mdim(ax, (x + (x1 - x0) * sc, y_row), (x + (x1 - x0) * sc, y_row + (y1 - y0) * sc), -4, sc, fs=5)
        x += (x1 - x0) * sc + 18
    view_label(ax, 80, 136, "D. 새로 자를 부품 (2:1)", fs=7)
    ax.text(22, 88, f"시소는 손바닥 패드와 같은 부품: P2 ×{geom.qty('P2')}, P2s ×{geom.qty('P2s')}, P3 ×{geom.qty('P3')} "
                    "(전체 수량, 모양은 DWG-03)", fontsize=5.6, va="center")
    notes = [
        "왜 첫마디에만: 패드 높이가 약 22 mm라 중간·끝마디에도 달면 관절을 굽힐 때 패드끼리 부딪힘.",
        "  끝마디는 얇게 남겨 바닥의 케이블을 떠 잡고 작은 물체를 손끝으로 집음.",
        "같은 모듈: 손가락 패드 = 손바닥 패드의 위 2단(P2 + P3 ×2). 접촉점은 손바닥 4 + 첫마디 2×4 = 12곳.",
        "실 길: 첫마디에서는 빨대 대신 받침 아래 터널로 치실이 지나감 (가운데 겹이 3 mm 떠 있음).",
        "만드는 순서",
        "  ① 손 판 첫마디의 표시선(사각형) 양쪽 긴 변에 F0s 2장을 세워 목공풀로 붙임 (안쪽 간격 4)",
        "  ② 치실을 먼저 통과시킨 뒤, F0를 두 장 사이 위쪽에 끼워 붙임 (아래 3 mm는 비움)",
        "  ③ P2 가운데 겹 양옆에 P2s를 붙이고 홈에 얹음 → P3 2개를 P2 위 홈에 얹음",
        "  ④ 얇은 고무줄을 F0s 위 작은 홈에 걸고 P3 위로 느슨하게 넘김 (복원)",
        "엄지는 첫마디 가운데, 엄지 방향으로 같은 방법으로 붙임.",
    ]
    note_box(ax, 176, 126, 236, notes, title="손가락 패드 설명", fs=5.3, lh=3.6)


# ================================================================== main
def main(palm_only=False):
    global OUT
    mb.FINGER_PADS = not palm_only
    if palm_only:
        OUT = os.path.join(OUT, "v1_손바닥패드만")
        os.makedirs(os.path.join(OUT, "sheets"), exist_ok=True)
    sheets = [sheet01, sheet02, sheet03, sheet04, sheet05] + ([] if palm_only else [sheet06])
    for f in sheets:
        f()
    pdf_path = os.path.join(OUT, "도면_상자그리퍼_A3.pdf")
    with PdfPages(pdf_path) as pdf:
        for no, title, fig in SHEETS:
            pdf.savefig(fig)
            fig.savefig(os.path.join(OUT, "sheets", f"{no}.png"), dpi=130)
            plt.close(fig)
    print("saved", pdf_path, len(SHEETS))


if __name__ == "__main__":
    main(palm_only="--palm-only" in sys.argv)
