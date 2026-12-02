"""
A3 도면 시트 생성 (PDF + 시트별 PNG).
python drawings.py  ->  out/도면_골판지그리퍼.pdf, out/sheets/DWG-xx.png
"""
from __future__ import annotations
import math, os, sys, datetime
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle, Circle, Polygon, FancyBboxPatch
import model, geom
from geom import T, CLR, TONGUE, FW, CH, PHAL, FINGER_X, PALM_W, PALM_H, TAB_W, TAB_L, PAD_PALM, PAD_M2, PAD_M1
from geom import lvl_H, lvl_theta, cradle_depth, child_positions
from render import draw_faces, view_basis, view_matrix, project

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(os.path.join(OUT, "sheets"), exist_ok=True)
A3 = (420.0, 297.0)
TODAY = "2026-12-02"
PROJ = "2027 MOBIS Robotics Challenge 예선 · 간이 그리퍼(골판지)"
INK = "#1f1a14"
DIMC = "#1b4f8a"
SHEETS = []


# ================================================================== 공통 도구
def new_sheet(no, title, scale_text):
    fig = plt.figure(figsize=(A3[0] / 25.4, A3[1] / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A3[0]); ax.set_ylim(0, A3[1]); ax.set_aspect("equal"); ax.axis("off")
    ax.add_patch(Rectangle((8, 8), A3[0] - 16, A3[1] - 16, fill=False, lw=0.8, ec=INK))
    # 표제란
    x0, y0, w, h = A3[0] - 8 - 150, 8, 150, 30
    ax.add_patch(Rectangle((x0, y0), w, h, fill=False, lw=0.6, ec=INK))
    for yy in (y0 + 10, y0 + 20):
        ax.plot([x0, x0 + w], [yy, yy], lw=0.4, color=INK)
    ax.plot([x0 + 100, x0 + 100], [y0, y0 + 20], lw=0.4, color=INK)
    ax.text(x0 + 2, y0 + 25, PROJ, fontsize=6.5, va="center", color=INK)
    ax.text(x0 + 2, y0 + 15, title, fontsize=9.5, va="center", weight="bold", color=INK)
    ax.text(x0 + 102, y0 + 15, f"도번 {no}", fontsize=8, va="center", color=INK)
    ax.text(x0 + 2, y0 + 5, f"척도 {scale_text}   단위 mm   재료 골판지 t{T:.0f} (실측 후 T 수정)", fontsize=6.5, va="center", color=INK)
    ax.text(x0 + 102, y0 + 5, f"작성 {TODAY}  팀 ______", fontsize=6.5, va="center", color=INK)
    ax.text(12, A3[1] - 14, f"{no}  {title}", fontsize=13, weight="bold", color=INK, va="center")
    SHEETS.append((no, title, fig))
    return fig, ax


def dim(ax, p1, p2, off, text=None, fs=6.0, color=DIMC, ext=True, tpos=0.5):
    p1, p2 = np.asarray(p1, float), np.asarray(p2, float)
    d = p2 - p1
    L = np.linalg.norm(d)
    if L < 1e-9:
        return
    u = d / L
    n = np.array([-u[1], u[0]])
    q1, q2 = p1 + n * off, p2 + n * off
    s = 1 if off >= 0 else -1
    if ext:
        ax.plot([p1[0] + n[0] * s * 0.8, q1[0] + n[0] * s * 1.5], [p1[1] + n[1] * s * 0.8, q1[1] + n[1] * s * 1.5], lw=0.3, color=color)
        ax.plot([p2[0] + n[0] * s * 0.8, q2[0] + n[0] * s * 1.5], [p2[1] + n[1] * s * 0.8, q2[1] + n[1] * s * 1.5], lw=0.3, color=color)
    ax.annotate("", q1, q2, arrowprops=dict(arrowstyle="<|-|>", lw=0.4, color=color, shrinkA=0, shrinkB=0, mutation_scale=4))
    ang = math.degrees(math.atan2(u[1], u[0]))
    if ang > 90 or ang < -90:
        ang += 180
    mid = q1 + (q2 - q1) * tpos + n * s * 1.4
    ax.text(mid[0], mid[1], text if text is not None else f"{L:.0f}", fontsize=fs, color=color, rotation=ang,
            ha="center", va="center", bbox=dict(fc="white", ec="none", pad=0.2))


def mdim(ax, p1, p2, off, scale, text=None, fs=6.0, **kw):
    """모델 길이를 표기하는 치수 (도면상 점 p1,p2; 실제 길이 = 도면길이/scale)."""
    L = np.linalg.norm(np.asarray(p2) - np.asarray(p1)) / scale
    dim(ax, p1, p2, off, text if text is not None else f"{L:.0f}" if abs(L - round(L)) < 0.05 else f"{L:.1f}", fs=fs, **kw)


def leader(ax, p, q, text, fs=6.0, color=INK, ha="left"):
    ax.annotate(text, xy=p, xytext=q, fontsize=fs, color=color, ha=ha, va="center",
                arrowprops=dict(arrowstyle="-|>", lw=0.35, color=color, mutation_scale=4, shrinkA=0, shrinkB=0),
                bbox=dict(fc="white", ec="none", pad=0.3))


def note_box(ax, x, y, w, lines, title=None, fs=6.3, lh=4.0):
    h = lh * (len(lines) + (1.3 if title else 0.3)) + 2
    ax.add_patch(Rectangle((x, y - h), w, h, fill=True, fc="#FBF8F2", ec="#8a7a66", lw=0.4))
    yy = y - 3
    if title:
        ax.text(x + 2, yy, title, fontsize=fs + 1, weight="bold", va="center", color=INK)
        yy -= lh * 1.3
    for ln in lines:
        ax.text(x + 2, yy, ln, fontsize=fs, va="center", color=INK)
        yy -= lh
    return y - h


def view_label(ax, x, y, text, fs=7.5):
    ax.text(x, y, text, fontsize=fs, weight="bold", ha="center", va="center", color=INK)
    ax.plot([x - len(text) * 1.1, x + len(text) * 1.1], [y - 2.2, y - 2.2], lw=0.4, color=INK)


def draw_outline(ax, pts, origin=(0, 0), scale=1.0, rot=0.0, fc="#EAD7BD", ec=INK, lw=0.5, hatch=None, z=2, mirror=False):
    P = np.asarray(pts, float).copy()
    if mirror:
        P[:, 0] *= -1
    a = math.radians(rot)
    Rm = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    P = (Rm @ P.T).T * scale + np.asarray(origin)
    ax.add_patch(Polygon(P, closed=True, fc=fc, ec=ec, lw=lw, hatch=hatch, zorder=z))
    return P


def tf(pt, origin, scale, rot=0.0):
    a = math.radians(rot)
    Rm = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return Rm @ np.asarray(pt, float) * scale + np.asarray(origin)


def draw_part(ax, code, origin, scale=1.0, rot=0.0, fc="#EAD7BD", lw=0.5, label=True, fs=5.5, mirror=False):
    p = geom.PARTS[code]
    draw_outline(ax, p.outline, origin, scale, rot, fc=fc, lw=lw, mirror=mirror)
    for cx, cy, r in p.holes:
        c = tf((-cx if mirror else cx, cy), origin, scale, rot)
        ax.add_patch(Circle(c, r * scale, fc="white", ec=INK, lw=0.4, zorder=3))
    for a_, b_ in p.folds:
        A_, B_ = tf(a_, origin, scale, rot), tf(b_, origin, scale, rot)
        ax.plot([A_[0], B_[0]], [A_[1], B_[1]], ls=(0, (3, 2)), lw=0.45, color="#7a3e9d", zorder=3)
    for a_, b_ in p.marks:
        A_, B_ = tf(a_, origin, scale, rot), tf(b_, origin, scale, rot)
        ax.plot([A_[0], B_[0]], [A_[1], B_[1]], lw=0.4, color=INK, zorder=3)
    for x_, y_, s_ in p.texts:
        q = tf((x_, y_), origin, scale, rot)
        ax.text(q[0], q[1], s_, fontsize=4.5, va="center", zorder=4)
    if label:
        x0, y0, x1, y1 = p.bbox
        c = tf(((x0 + x1) / 2, (y0 + y1) / 2), origin, scale, rot)
        ax.text(c[0], c[1], code, fontsize=fs, ha="center", va="center", zorder=5, color="#5a2d0c", weight="bold")


def build(pose=None, hand_only=False):
    base = dict(mcp=18, pip=22, dip=15, t_mcp=20, t_ip=15, wrist=15, elbow=80, shoulder=-45, yaw=0, pad_tilt=True)
    if pose:
        base.update(pose)
    model.POSE.clear(); model.POSE.update(base)
    if hand_only:
        model.build_hand_alone()
    else:
        model.build_all()


STRAIGHT = dict(mcp=0, pip=0, dip=0, t_mcp=0, t_ip=0, pad_tilt=False)


# ================================================================== DWG-01 조립도
def sheet01():
    build()
    fig, ax = new_sheet("DWG-01", "전체 조립도 · 부품표", "1:4 (3D 투상)")
    faces = geom.all_faces()
    R = view_matrix(-38, 20)
    sc = 0.42
    lo, hi = draw_faces(ax, faces, R, origin=(0, 0), scale=sc, lines=model.LINES)
    # 위치 맞추기: 다시 그리기 (원점 이동)
    for c in list(ax.collections):
        c.remove()
    org = np.array([20, 40]) - lo + np.array([0, 0])
    draw_faces(ax, faces, R, origin=org, scale=sc, lines=model.LINES)
    P = lambda p: project(R, p, org, sc)
    leader(ax, P(model.ANCH["shoulder"]), P(model.ANCH["shoulder"]) + [-18, 25], "어깨 (상하 + 회전)")
    leader(ax, P(model.ANCH["elbow"]), P(model.ANCH["elbow"]) + [-10, 18], "팔꿈치")
    leader(ax, P(model.ANCH["wrist"]), P(model.ANCH["wrist"]) + [22, 18], "손목 (실이 축 중심을 지남)")
    leader(ax, P(model.ANCH["whiffle"]), P(model.ANCH["whiffle"]) + [5, 30], "휘플트리 + 힘 눈금")
    leader(ax, P(model.ANCH["trigger"]), P(model.ANCH["trigger"]) + [-30, -12], "방아쇠 (손 구동)", ha="right")
    # 부품표
    x0, ytop = 232, 280
    rows = []
    groups = {}
    for c, p in geom.PARTS.items():
        if not p.template and not c.startswith("A05"):
            continue
        groups.setdefault(p.group or "기타", []).append((c, p))
    order = ["손바닥", "손가락", "패드 모듈 MP", "패드 모듈 M2", "패드 모듈 M1", "팔", "휘플트리", "비교·시험"]
    ax.text(x0, ytop, "부품표 (골판지 재단 부품)", fontsize=8.5, weight="bold", va="center")
    yy = ytop - 5
    colx = [x0, x0 + 14, x0 + 92, x0 + 104]
    ax.text(colx[0], yy, "번호", fontsize=5.6, weight="bold"); ax.text(colx[1], yy, "이름", fontsize=5.6, weight="bold")
    ax.text(colx[2], yy, "수량", fontsize=5.6, weight="bold"); ax.text(colx[3], yy, "비고", fontsize=5.6, weight="bold")
    yy -= 3.4
    for g in order + [g for g in groups if g not in order]:
        if g not in groups:
            continue
        ax.text(x0, yy, f"[{g}]", fontsize=5.6, color="#7a3e00", weight="bold"); yy -= 3.0
        for c, p in groups[g]:
            q = geom.qty(c)
            nm = p.name.replace("손바닥 3단 패드 ", "").replace("첫마디 2단 패드 ", "").replace("1단 패드 ", "")
            ax.text(colx[0], yy, c, fontsize=5.2); ax.text(colx[1], yy, nm[:30], fontsize=5.2)
            ax.text(colx[2], yy, f"{q}", fontsize=5.2)
            ax.text(colx[3], yy, (p.material if p.material != "골판지" else "")[:12], fontsize=5.0)
            yy -= 2.85
        if yy < 50:
            x0 += 120; yy = ytop - 8.4
            colx = [x0, x0 + 14, x0 + 92, x0 + 104]
    # 사양 박스
    tot = sum(p.area_cm2 * geom.qty(c) for c, p in geom.PARTS.items() if p.template and p.material == "골판지")
    box = 2 * 20 * 20 + 4 * 20 * 9 + 4 * 20 * 4
    spec = [
        f"자유도: 어깨 회전·상하, 팔꿈치, 손목 (수동 위치), 손가락 4개 (실 1가닥 → 휘플트리)",
        f"손: 엄지 1 + 손가락 3, 마디 3개(엄지 2개), 손바닥 3단·첫마디 2단·나머지 1단 프랙탈 패드",
        f"최대 벌림(엄지 끝 ↔ 검지 끝, 편 상태) 약 {abs(-46 + 34) + 60:.0f}mm 이상, 손가락 길이 {sum(PHAL.values()):.0f}mm",
        f"텐던 행정: 모멘트 팔 8mm × (90+90+60)° ≈ 34mm / 방아쇠 행정 46mm",
        f"골판지 면적: 손·팔 {tot:.0f} cm² + 받침 상자 약 {box:.0f} cm²",
        f"무게 추정: 손·팔 약 {tot * 0.055:.0f} g, 상자 포함 약 {(tot + box) * 0.055 * 1.15:.0f} g (B골 0.055 g/cm², 테이프 +15%)",
        "금지 재료 없음: 모터·3D 출력물·완제품·경첩·기어·스프링 사용 안 함 (FAQ 기준)",
    ]
    note_box(ax, 20, 62, 205, spec, title="주요 사양", fs=6.0, lh=3.6)
    leg = [("#D23C3C", "텐던(치실)"), ("#2E9E5B", "고무줄"), ("#3C8DD2", "빨대(실 가이드)"), ("#C49A5A", "나무젓가락·꼬치 축"), ("#9FD3E6", "PET 손톱")]
    for i, (c, t_) in enumerate(leg):
        ax.plot([22 + i * 40, 30 + i * 40], [282, 282], color=c, lw=2.5)
        ax.text(31.5 + i * 40, 282, t_, fontsize=6, va="center")


# ================================================================== DWG-02 손 조립도
def sheet02():
    build(STRAIGHT, hand_only=True)
    fig, ax = new_sheet("DWG-02", "손 조립도 (손바닥 쪽 정면 · 엄지 쪽 측면)", "1:1")
    faces = geom.all_faces()
    # 정면도 (손바닥 쪽에서 봄)
    Rf = view_basis([1, 0, 0], [0, 0, 1])
    of = np.array([95, 62])
    draw_faces(ax, faces, Rf, origin=of, scale=1.0, lines=model.LINES)
    view_label(ax, of[0], 285, "정면도 (손바닥 쪽)")
    P = lambda x, z: project(Rf, (x, -40, z), of, 1.0)
    mdim(ax, P(-42, 0), P(42, 0), -30, 1.0)
    mdim(ax, P(-10, -25), P(10, -25), -8, 1.0)
    mdim(ax, P(42, 0), P(42, 90), -10, 1.0)
    mdim(ax, P(10, -25), P(10, 0), -8, 1.0)
    mdim(ax, P(-24, 208), P(0, 208), 6, 1.0)
    mdim(ax, P(0, 208), P(24, 208), 6, 1.0)
    mdim(ax, P(14, 90), P(34, 90), -4, 1.0, fs=5)
    zz = [90, 140, 178, 208]
    for a_, b_ in zip(zz[:-1], zz[1:]):
        mdim(ax, P(34, a_), P(34, b_), -10, 1.0)
    mdim(ax, P(-42, 5), P(-42, 40), 16, 1.0)
    leader(ax, P(0, 45) + [3, 0], P(0, 45) + [60, -20], "MP 손바닥 3단 패드")
    leader(ax, P(24, 115), P(24, 115) + [40, 0], "M2 첫마디 2단 패드")
    leader(ax, P(24, 159), P(24, 159) + [40, 0], "M1 1단 패드")
    leader(ax, P(-36, 20), P(-36, 20) + [-28, -18], "H04~06 엄지 뿌리 블록 (6겹)", ha="right")
    leader(ax, P(0, -15), P(0, -15) + [-40, -12], "손목 축 Ø3 (꼬치)", ha="right")
    # 측면도 (엄지 쪽)
    Rs = view_basis([0, -1, 0], [0, 0, 1])
    os_ = np.array([255, 62])
    draw_faces(ax, faces, Rs, origin=os_, scale=1.0, lines=model.LINES)
    view_label(ax, os_[0] + 20, 285, "측면도 (엄지 쪽, 손가락 편 상태)")
    S = lambda y, z: project(Rs, (60, y, z), os_, 1.0)
    mdim(ax, S(0, 0), S(-3 * T, 0), -34, 1.0)
    mdim(ax, S(T, 150), S(-2 * T, 150), 0, 1.0, text="12")
    cP = cradle_depth(PAD_PALM)
    hp = 4 * T + cP + sum(lvl_H(p) for p in PAD_PALM)
    mdim(ax, S(-3 * T, 30), S(-hp + 0.0, 30), -0, 1.0, fs=5)
    leader(ax, S(T / 2, 200), S(T / 2, 200) + [-30, 8], "등판(경첩) 1겹", ha="right")
    leader(ax, S(-T / 2, 175), S(-T / 2, 175) + [-30, 4], "B겹", ha="right")
    leader(ax, S(-1.5 * T, 160), S(-1.5 * T, 160) + [-30, 0], "A겹(가운데 텐던 홈)", ha="right")
    leader(ax, S(T + 2, 60), S(T + 2, 60) + [-24, -6], "손등 빨대", ha="right")
    note_box(ax, 318, 278, 92, [
        "• 손바닥 3겹: H01(손등)·H02(실 홈)·H03(손바닥)",
        "• 손가락 위쪽 끝을 4mm씩 계단식으로 짧게",
        "   → 관절마다 V홈(90°에서 멈춤)",
        "• 손가락·엄지는 같은 마디 블록 사용(모듈)",
        "• 패드 모듈은 고무줄 2개로 묶어 교체 가능",
        "• 엄지는 손바닥 면과 수직인 블록 옆면에 붙여",
        "   손바닥 앞을 가로질러 굽음(맞서는 엄지)",
        "• 실: 손끝 매듭 → A겹 홈 → 손바닥 H02 홈",
        "   → H01 구멍 → 손등 빨대 → 손목 축 중심",
    ], title="조립 메모", fs=5.8, lh=3.6)


# ================================================================== DWG-03 손가락 모듈 상세
def sheet03():
    build(STRAIGHT, hand_only=True)
    fig, ax = new_sheet("DWG-03", "손가락 모듈 상세 (마디·관절·텐던)", "2:1")
    sc = 2.0
    # 검지만: X가 [-34,-14] 범위의 면
    def is_index(poly):
        return poly[:, 0].mean() > -35 and poly[:, 0].mean() < -13 and poly[:, 2].mean() > 88
    faces = [f for f in geom.all_faces() if is_index(f[0])]
    Rs = view_basis([0, 0, 1], [0, 1, 0])   # 손가락을 가로로 눕혀서 봄: 오른쪽=+Z, 위=+Y(손등)
    o = np.array([20 - 90 * sc + 10, 200])
    draw_faces(ax, faces, Rs, origin=o, scale=sc, lines=[l for l in model.LINES if l[3] == "텐던(치실)" and abs(l[0][0][0] + 24) < 1])
    view_label(ax, 210, 285, "측면도 (검지, 편 상태)  ─  위=손등, 아래=손바닥")
    S = lambda y, z: project(Rs, (-40, y, z), o, sc)
    z0 = 90
    zz = [z0, z0 + 50, z0 + 88, z0 + 118]
    for a_, b_ in zip(zz[:-1], zz[1:]):
        mdim(ax, S(T, a_), S(T, b_), 8, sc)
    mdim(ax, S(T, z0 - 12), S(T, z0), 8, sc, fs=5)
    mdim(ax, S(-T, z0 + 4), S(-T, z0 + 46), 0, sc, fs=5)
    mdim(ax, S(-2 * T, z0 + 8), S(-2 * T, z0 + 42), 0, sc, fs=5)
    mdim(ax, S(T, z0 + 30), S(-2 * T, z0 + 30), 0, sc, fs=5, text="12")
    leader(ax, S(-1.5 * T, z0 + 100), S(-1.5 * T, z0 + 100) + [10, -45], "텐던(치실): A겹 홈 중심, 등판에서 8mm 아래 → 모멘트 팔 8mm")
    leader(ax, S(T / 2, z0 + 50), S(T / 2, z0 + 50) + [0, 22], "PIP 관절선: 등판을 눌러 접음 (골 방향 = 가로)")
    leader(ax, S(-2 * T, z0 + 88), S(-2 * T, z0 + 88) + [12, -28], "계단식 V홈: B겹 4mm, A겹 8mm 짧게 → 약 90°에서 멈춤")
    leader(ax, S(-2 * T - 1, z0 + 118), S(-2 * T - 1, z0 + 118) + [8, -18], "F08 손톱(PET): 끝에서 4mm 돌출, 케이블 떠 잡기")
    # 단면 A-A (손가락 폭 방향)
    cx, cy = 70, 85
    s3 = 3.0
    view_label(ax, cx, 140, "단면 A-A (첫마디, 3:1)")
    layers = [("등판 F01", -FW / 2, FW / 2, T, 2 * T, "#D9BE98"), ("B겹 F02", -FW / 2, FW / 2, 0, T, "#C9A47C"),
              ("A겹 F03 ×2", -FW / 2, -CH / 2, -T, 0, "#B88E62"), ("", CH / 2, FW / 2, -T, 0, "#B88E62"),
              ("바닥판 M2-0", -FW / 2, FW / 2, -2 * T, -T, "#D9BE98")]
    for nm, x0, x1, y0, y1, c in layers:
        ax.add_patch(Rectangle((cx + x0 * s3, cy + y0 * s3), (x1 - x0) * s3, (y1 - y0) * s3, fc=c, ec=INK, lw=0.5))
        if nm:
            ax.text(cx + FW / 2 * s3 + 3, cy + (y0 + y1) / 2 * s3, nm, fontsize=5.5, va="center")
    cpd = cradle_depth(PAD_M2)
    for k, (w0, w1) in enumerate([(-1.5 * T, -0.5 * T), (-0.5 * T, 0.5 * T), (0.5 * T, 1.5 * T)]):
        ax.add_patch(Rectangle((cx + w0 * s3, cy + (-2 * T - cpd) * s3), T * s3, cpd * s3, fc="#E0C39A" if k != 1 else "#A8794B", ec=INK, lw=0.5))
    ax.text(cx + FW / 2 * s3 + 3, cy + (-2 * T - cpd / 2) * s3, "받침 M2-C / M2-Cm (3겹, 가운데 홈 깊음)", fontsize=5.5, va="center")
    ax.add_patch(Circle((cx, cy - T / 2 * s3), 0.6 * s3, fc="#D23C3C", ec="none"))
    leader(ax, (cx, cy - T / 2 * s3), (cx - 40, cy - 20), "치실(홈 폭 5)", ha="right")
    mdim(ax, (cx - FW / 2 * s3, cy + 2 * T * s3), (cx + FW / 2 * s3, cy + 2 * T * s3), 6, s3)
    mdim(ax, (cx - CH / 2 * s3, cy - T * s3), (cx + CH / 2 * s3, cy - T * s3), -4, s3, fs=5)
    # 관절 굽힘 개념도
    gx, gy = 175, 100
    view_label(ax, gx + 40, 140, "관절 굽힘 순서 (고무줄 강성으로 조절)")
    import matplotlib.patches as mp
    for i, (nm, nb) in enumerate([("MCP", 1), ("PIP", 2), ("DIP", 3)]):
        ax.text(gx, gy + 20 - i * 9, f"{nm} 관절: 손등 고무줄 {nb}줄", fontsize=6.3, va="center")
        for k in range(nb):
            ax.plot([gx + 50 + k * 4, gx + 50 + k * 4 + 2.5], [gy + 20 - i * 9, gy + 20 - i * 9], color="#2E9E5B", lw=2)
    ax.text(gx, gy - 10, "약한 고무줄부터 굽음 → 첫마디 → 중간 → 끝 순서로 감싸 쥠", fontsize=6.0)
    ax.text(gx, gy - 15, "고무줄 걸이: 등판 위 이쑤시개 토막(관절에서 8mm)", fontsize=6.0)
    note_box(ax, 290, 135, 118, [
        f"텐던 모멘트 팔 r = 8 mm (등판 중심 → 홈 중심)",
        f"필요 행정 = r × (90°+90°+60°) = 8 × 4.19 ≈ 34 mm",
        f"손끝 힘 ≈ 실 장력 × r / 손끝까지 거리",
        f"   예) 장력 10N → MCP 기준 손끝 약 0.7N/마디",
        "",
        "재단 수량 (손가락 3 + 엄지 1)",
        f"  F01 ×3, F01T ×1, F02 ×4, F03 ×8",
        f"  F04 ×3, F05 ×6, F06 ×4, F07 ×8, F08 ×4",
        "",
        "엄지 = 같은 마디에서 중간마디만 뺌 (P 50 + D 30)",
        "골 방향: 등판·B겹은 가로, A겹 띠는 세로",
    ], title="설계 수치", fs=6.0, lh=3.7)


# ================================================================== DWG-04 프랙탈 패드 모듈
def draw_pad_profile(ax, prefix, levels, origin, sc, tongue=False, tilts=None, dims=True):
    c = cradle_depth(levels)
    code_c = f"{prefix}-C" + ("m" if tongue else "")
    draw_part(ax, code_c, origin, sc, fc="#E9D9C2", label=False)
    kids = child_positions(levels)
    pts = []

    def rec(i, o, ang, path):
        p = levels[i]
        a = 0 if tilts is None else (tilts[i][path] if isinstance(tilts[i], (list, tuple)) else tilts[i])
        ang2 = ang + a
        # 회전 중심 = o + (0,H) (부모 회전 적용)
        Rm = lambda d: np.array([[math.cos(math.radians(d)), -math.sin(math.radians(d))], [math.sin(math.radians(d)), math.cos(math.radians(d))]])
        centre = o + Rm(ang) @ np.array([0, lvl_H(p)])
        code = f"{prefix}-{i + 1}" + ("m" if tongue else "")
        P = geom.PARTS[code].outline
        Q = (Rm(ang2) @ P.T).T + centre
        ax.add_patch(Polygon(Q * sc + origin, closed=True, fc="#A8794B" if tongue else "#E0C39A", ec=INK, lw=0.5, zorder=3 + i))
        ax.plot(*(centre * sc + origin), marker="+", color="#c0392b", ms=4, mew=0.6, zorder=10)
        pts.append((i, centre, ang2))
        if i + 1 < len(levels):
            for j, uc in enumerate(kids[i]):
                rec(i + 1, centre + Rm(ang2) @ np.array([uc, 0]), ang2, path * 2 + j)
    rec(0, np.array([0.0, 0.0]), 0.0, 0)
    return pts


def sheet04():
    build(STRAIGHT, hand_only=True)
    fig, ax = new_sheet("DWG-04", "프랙탈 패드 모듈 상세 (MP · M2 · M1)", "2:1, 3:1")
    # MP 2:1
    sc = 2.0
    o = np.array([75, 205])
    view_label(ax, 75, 285, "MP 손바닥 3단 패드 (바깥 겹, 2:1)")
    pts = draw_pad_profile(ax, "MP", PAD_PALM, o, sc)
    cP = cradle_depth(PAD_PALM)
    Lc = PAD_PALM[0]["L"] + 4
    mdim(ax, o + np.array([-Lc / 2, -cP]) * sc, o + np.array([Lc / 2, -cP]) * sc, -6, sc)
    mdim(ax, o + np.array([Lc / 2, -cP]) * sc, o + np.array([Lc / 2, 0]) * sc, -6, sc, fs=5)
    H1, H2, H3 = [lvl_H(p) for p in PAD_PALM]
    L1, L2, L3 = [p["L"] for p in PAD_PALM]
    mdim(ax, o + np.array([-L1 / 2, H1]) * sc, o + np.array([L1 / 2, H1]) * sc, -16, sc)
    mdim(ax, o + np.array([-L1 / 4 - L2 / 2, H1 + H2]) * sc, o + np.array([-L1 / 4 + L2 / 2, H1 + H2]) * sc, 30, sc)
    c3 = np.array([-L1 / 4 - L2 / 4, H1 + H2 + H3])
    mdim(ax, (c3 + [-L3 / 2, 0]) * sc + o, (c3 + [L3 / 2, 0]) * sc + o, 14, sc, fs=5)
    mdim(ax, o + np.array([-Lc / 2 - 2, 0]) * sc, o + np.array([-Lc / 2 - 2, H1]) * sc, 10, sc, fs=5)
    mdim(ax, o + np.array([-Lc / 2 - 2, H1]) * sc, o + np.array([-Lc / 2 - 2, H1 + H2]) * sc, 10, sc, fs=5)
    mdim(ax, o + np.array([-Lc / 2 - 2, H1 + H2]) * sc, o + np.array([-Lc / 2 - 2, H1 + H2 + H3]) * sc, 10, sc, fs=5)
    mdim(ax, o + np.array([-L1 / 4, H1]) * sc, o + np.array([L1 / 4, H1]) * sc, -8, sc, fs=5)
    leader(ax, o + np.array([0, H1]) * sc, o + np.array([40, -38]) * sc, "＋ 회전 중심 = 원호 중심 = 접촉면 위\n   (시뮬레이션 규칙 1)", fs=5.8)
    leader(ax, o + np.array([0, H1 - PAD_PALM[0]["R"]]) * sc, o + np.array([-45, -30]) * sc, f"원호 R{PAD_PALM[0]['R']:.0f}이 받침 홈에서 미끄러짐\n(핀 없음 → 하중은 원호 면 압축)", fs=5.8, ha="right")
    # MP 가운데 겹 (혀)
    o2 = np.array([205, 205])
    view_label(ax, 205, 285, "MP 가운데 겹 (혀·홈 +1.5, 2:1)")
    draw_pad_profile(ax, "MP", PAD_PALM, o2, sc, tongue=True)
    # 적응 모습
    o3 = np.array([335, 205])
    view_label(ax, 335, 285, "적응 예: 기울어진 면 (2:1)")
    draw_pad_profile(ax, "MP", PAD_PALM, o3, sc, tilts=[6, [-10, 9], [12, -8, 10, -12]])
    ax.plot(np.array([-35, 35]) * sc + o3[0], (np.array([-35, 35]) * math.tan(math.radians(6)) + H1 + H2 + H3 + 0.6) * sc + o3[1],
            color="#555", lw=0.8, ls="--")
    ax.text(o3[0], o3[1] + (H1 + H2 + H3 + 9) * sc, "물체 면", fontsize=6, ha="center")
    # M2, M1 3:1
    s3 = 3.0
    o4 = np.array([70, 105])
    view_label(ax, 70, 150, "M2 첫마디 2단 패드 (3:1)")
    draw_pad_profile(ax, "M2", PAD_M2, o4, s3)
    a1, a2 = PAD_M2
    mdim(ax, o4 + np.array([-a1["L"] / 2, lvl_H(a1)]) * s3, o4 + np.array([a1["L"] / 2, lvl_H(a1)]) * s3, -12, s3)
    c2 = np.array([a1["L"] / 4, lvl_H(a1) + lvl_H(a2)])
    mdim(ax, (c2 + [-a2["L"] / 2, 0]) * s3 + o4, (c2 + [a2["L"] / 2, 0]) * s3 + o4, 8, s3, fs=5)
    cM2 = cradle_depth(PAD_M2)
    mdim(ax, o4 + np.array([-(a1["L"] + 4) / 2, -cM2]) * s3, o4 + np.array([(a1["L"] + 4) / 2, -cM2]) * s3, -6, s3, fs=5)
    o5 = np.array([175, 105])
    view_label(ax, 175, 150, "M1 1단 패드 (3:1)")
    draw_pad_profile(ax, "M1", PAD_M1, o5, s3)
    b1 = PAD_M1[0]
    mdim(ax, o5 + np.array([-b1["L"] / 2, lvl_H(b1)]) * s3, o5 + np.array([b1["L"] / 2, lvl_H(b1)]) * s3, 8, s3)
    mdim(ax, o5 + np.array([-(b1["L"] + 4) / 2, -cradle_depth(PAD_M1)]) * s3, o5 + np.array([(b1["L"] + 4) / 2, -cradle_depth(PAD_M1)]) * s3, -6, s3, fs=5)
    # 표
    rows = [("모듈", "단", "L 접촉면", "D 몸통", "g 틈", "R 원호", "H 중심높이", "홈 깊이", "회전 ±°", "수량(모듈)")]
    for nm, lv, n in (("MP", PAD_PALM, 1), ("M2", PAD_M2, 4), ("M1", PAD_M1, 7)):
        for i, p in enumerate(lv):
            rows.append((nm if i == 0 else "", f"{i + 1}", f"{p['L']:.0f}", f"{p['D']:.1f}", f"{p['g']:.1f}", f"{p['R']:.1f}",
                         f"{lvl_H(p):.1f}", f"{p['R'] + CLR - lvl_H(p):.1f}", f"{lvl_theta(p):.0f}", f"{n}" if i == 0 else ""))
    tx, ty = 232, 140
    cw = [12, 8, 15, 13, 11, 13, 17, 13, 13, 15]
    for r_i, r in enumerate(rows):
        x = tx
        for c_i, v in enumerate(r):
            ax.text(x, ty - r_i * 4.2, v, fontsize=5.6, weight="bold" if r_i == 0 else "normal")
            x += cw[c_i]
    note_box(ax, 232, 104, 170, [
        "• 각 시소는 3겹: 바깥 2겹(-1, -2…) + 가운데 혀 1겹(-1m…). 가운데 겹만 원호·홈 반지름 +1.5 → 옆으로 안 빠짐",
        "• 부모 윗면에서 자식 접촉면까지 높이 H = D + g. 틈 g 덕분에 모서리가 부모에 닿기 전까지 회전",
        "• 회전 범위 = 모서리 낙차 (L/2)·sinθ ≤ g − 0.5 로 계산 (작은 단일수록 많이 돎 → 손끝은 ±12°대)",
        "• 복원: 가장 얇은 고무줄을 느슨하게 X자로 걸어 덜렁거리지 않게만 (예선 결정 사항)",
        "• 비교용 평판 패드 MF는 M2와 바닥판·높이 동일 → 영상의 '평판 vs 프랙탈' 비교에 사용",
        "• 접촉면에는 아무것도 덮지 않음 (프랙탈 구조가 보이게)",
    ], title="설계 규칙", fs=5.8, lh=3.7)


# ================================================================== DWG-05 팔 조립도
def sheet05():
    build(dict(mcp=10, pip=12, dip=8, pad_tilt=False))
    fig, ax = new_sheet("DWG-05", "팔 조립도 (측면) · 관절", "1:3")
    faces = geom.all_faces()
    R = view_basis([0, 1, 0], [0, 0, 1])   # 오른쪽 = +Y(앞), 위 = +Z
    sc = 1 / 3
    o = np.array([95, 45])
    draw_faces(ax, faces, R, origin=o, scale=sc, lines=model.LINES)
    view_label(ax, 160, 285, "측면도 (팔이 움직이는 평면)")
    P = lambda p: project(R, p, o, sc)
    sh, el, wr = model.ANCH["shoulder"], model.ANCH["elbow"], model.ANCH["wrist"]
    for p_, t_ in ((sh, "어깨 축"), (el, "팔꿈치 축"), (wr, "손목 축")):
        ax.plot(*P(p_), "o", ms=3, color="#c0392b", zorder=20)
    mdim(ax, P(sh), P(el), 10, sc, text="160 (상박 축간)")
    mdim(ax, P(el), P(wr), 10, sc, text="195 (하박 축간)")
    mdim(ax, P((0, 100, 0)), P((0, 100, 90)), -6, sc, fs=5)
    mdim(ax, P((0, -100, 0)), P((0, 100, 0)), -8, sc, fs=5)
    mdim(ax, P((0, 130, 0)), P((0, 130, sh[2])), -10, sc, text=f"{sh[2]:.0f}")
    leader(ax, P(sh) + [0, 0], P(sh) + [-50, 20], "어깨: 요크 A03 2겹×2 사이에 상박, 나무젓가락 축 Ø6", ha="right")
    leader(ax, P(el), P(el) + [-10, 18], "팔꿈치: 하박(30□)이 상박(40□) 안으로 들어감, 축 Ø6")
    leader(ax, P(wr), P(wr) + [25, 14], "손목: 꼬치 2토막(스텁 축) → 가운데로 실 통과")
    leader(ax, P(model.ANCH["trigger"]), P(model.ANCH["trigger"]) + [25, -8], "방아쇠 A08 (3겹) · 축받이 A09")
    leader(ax, P(model.ANCH["whiffle"]), P(model.ANCH["whiffle"]) + [20, 24], "휘플트리 A10~12, 힘 눈금 A13")
    leader(ax, P((0, 60, 94)), P((0, 60, 94)) + [-40, -10], "회전판 A04 Ø140 ×2겹, 세로 축 Ø6", ha="right")
    note_box(ax, 300, 280, 108, [
        "관절 / 축",
        "  어깨 회전: 회전판 가운데 나무젓가락(상자 속 보강판 A06)",
        "  어깨 상하: 요크 구멍 + 상박 구멍, 나무젓가락",
        "  팔꿈치: 상박 끝 구멍 + 하박 구멍, 나무젓가락",
        "  손목: 하박 벽 구멍 Ø3 + 손바닥 탭 옆면, 꼬치",
        "  모든 축은 구멍을 꽉 끼게 → 마찰로 자세 유지",
        "",
        "중력 보상 고무줄 (초록)",
        "  요크 위 ↔ 상박 중간,  상박 끝 ↔ 하박 시작",
        "",
        "조작: 한 손은 그립으로 팔을 옮기고",
        "      같은 손가락으로 방아쇠를 당김 (손 구동)",
        "",
        "튜브: 상박 40□×200, 하박 30□×220 (DWG-07 전개도)",
        "받침: 200×200×90 상자 + 물 담은 페트병",
    ], fs=5.8, lh=3.6)


# ================================================================== DWG-06 손잡이 · 휘플트리
def sheet06():
    build()
    fig, ax = new_sheet("DWG-06", "손잡이 · 방아쇠 · 휘플트리 · 힘 눈금", "1:1")
    # 그립과 레버 (하박 프레임 z,y 좌표 그대로)
    o = np.array([20, 175])
    view_label(ax, 80, 285, "손잡이 A07 / 방아쇠 A08 / 축받이 A09 (1:1)")
    ax.add_patch(Rectangle((o[0] + 0, o[1] - 15), 130, 30, fc="#F3E9DA", ec="#999", lw=0.4, ls="--"))
    ax.text(o[0] + 2, o[1] + 9, "하박 튜브 30□ (참고)", fontsize=5.5, color="#777")
    draw_part(ax, "A07", o, 1.0)
    draw_part(ax, "A09", o, 1.0, fc="#D2B48C")
    draw_part(ax, "A08", o, 1.0, fc="#E9D9C2")
    mdim(ax, o + [18, -15], o + [62, -15], 6, 1.0)
    mdim(ax, o + [26, -118], o + [26, -15], -6, 1.0, text="103")
    mdim(ax, o + [82, -26], o + [84, -76], -8, 1.0, text="50 (실 연결)")
    mdim(ax, o + [84, -76], o + [85, -108], -8, 1.0, text="32")
    leader(ax, o + [82, -26], o + [110, -10], "축 Ø3 (꼬치)")
    leader(ax, o + [85, -108], o + [112, -115], "손가락 고리 Ø14")
    leader(ax, o + [39, -112], o + [0, -128], "잠금 고무줄 구멍", ha="left")
    note_box(ax, 150, 270, 70, [
        "그립 6겹(폭 24)",
        "레버 3겹(폭 12)",
        "축받이 1겹×2 (레버 양옆)",
        "레버 55° 회전 → 실 46mm 당김",
        "  (손가락 34mm + 직렬 고무줄",
        "   늘어남 약 12mm)",
        "잠금: 레버 고리 ↔ 그립 아래",
        "  구멍에 고무줄 고리를 걸기",
    ], title="수치", fs=5.8, lh=3.6)
    # 휘플트리
    wx, wy = 240, 240
    view_label(ax, 315, 285, "휘플트리 막대 (1:1) · 힘 분배")
    draw_part(ax, "A10", (wx + 30, wy), 1.0)
    draw_part(ax, "A11", (wx + 30 + 26 + 0, wy - 30), 1.0)
    draw_part(ax, "A12", (wx + 30 + 26 + 21, wy - 58), 1.0)
    for a_, b_ in (((wx + 30 - 26, wy), (wx + 30 - 26, wy - 80)), ((wx + 30 + 26, wy), (wx + 56 + 7, wy - 30)),
                   ((wx + 56 - 21, wy - 30), (wx + 56 - 21, wy - 80)), ((wx + 56 + 21, wy - 30), (wx + 77, wy - 58)),
                   ((wx + 77 - 12, wy - 58), (wx + 65, wy - 80)), ((wx + 77 + 12, wy - 58), (wx + 89, wy - 80))):
        ax.plot([a_[0], b_[0]], [a_[1], b_[1]], color="#D23C3C", lw=0.8)
    ax.plot([wx + 30, wx + 30], [wy, wy + 22], color="#2E9E5B", lw=2)
    ax.text(wx + 32, wy + 18, "직렬 고무줄 → 방아쇠", fontsize=5.8)
    for x_, t_ in ((wx + 4, "엄지\n1/2"), (wx + 35, "검지\n1/6"), (wx + 65, "중지\n1/6"), (wx + 89, "약지\n1/6")):
        ax.text(x_, wy - 86, t_, fontsize=6, ha="center", va="top")
    mdim(ax, (wx + 30 - 26, wy + 6), (wx + 30 + 26, wy + 6), 4, 1.0, fs=5)
    mdim(ax, (wx + 56 - 21, wy - 24), (wx + 56 + 7, wy - 24), 4, 1.0, fs=5)
    mdim(ax, (wx + 56 + 7, wy - 24), (wx + 56 + 21, wy - 24), 4, 1.0, fs=5)
    note_box(ax, 240, 135, 165, [
        "• 메인 막대 1:1 → 엄지 힘 = 나머지 세 손가락 합 (물체를 사이에 두고 맞섬)",
        "• 막대 A는 당기는 구멍을 B쪽으로 치우치게(28:14 = 2:1) → 검지 = 중지 = 약지",
        "• 손가락 하나가 먼저 닿으면 막대가 기울어 나머지가 계속 감김 = 손가락 사이 적응",
        "   (같은 휘플트리 원리를 손가락 사이 · 마디 · 접촉면 세 단계에 적용)",
        "• 막대 2겹, 구멍 Ø2.4 (이쑤시개로 뚫기), 실은 매듭 + 테이프",
    ], title="힘 분배 원리", fs=5.8, lh=3.7)
    # 눈금판
    view_label(ax, 70, 50 + 22, "힘 눈금판 A13 (1:1)")
    draw_part(ax, "A13", (50, 18), 1.0, rot=0)
    ax.text(80, 40, "물 100ml 병을 걸었을 때 바늘 위치 = 1N\n200ml = 2N … 직접 표시해 보정", fontsize=5.8, va="center")
    note_box(ax, 150, 100, 82, [
        "감자칩: 눈금 1 이하로 잡기",
        "페트병 뚜껑: 2~3",
        "건전지: 2~3, 스펀지: 1~2",
        "(실측 후 영상·계획서에 기록)",
    ], title="시연 목표 힘(예)", fs=5.8, lh=3.6)


# ================================================================== DWG-07 전개도
def sheet07():
    build()
    fig, ax = new_sheet("DWG-07", "전개도 · 팔 판재 부품", "1:2, 1:4")
    s = 0.5
    view_label(ax, 70, 285, "A01 하박 전개도 (1:2)")
    draw_part(ax, "A01", (25, 150), s)
    p = geom.PARTS["A01"]
    mdim(ax, (25, 150), (25 + 135 * s, 150), -6, s)
    mdim(ax, (25, 150), (25, 150 + 220 * s), 6, s)
    for k in range(4):
        ax.text(25 + (15 + 30 * k) * s, 150 + 115 * s, ["윗면", "옆면", "아랫면", "옆면"][k], fontsize=5, ha="center", rotation=90)
    view_label(ax, 170, 285, "A02 상박 전개도 (1:2)")
    draw_part(ax, "A02", (120, 150), s)
    mdim(ax, (120, 150), (120 + 175 * s, 150), -6, s)
    mdim(ax, (120 + 175 * s, 150), (120 + 175 * s, 150 + 200 * s), -6, s)
    # 상자 전개도 1:4
    s4 = 0.25
    view_label(ax, 320, 285, "A05 받침 상자 전개도 (1:4)")
    bx, by = 255, 150
    B, Hh = 200, 90
    cells = [(Hh, 0, B, Hh), (0, Hh, Hh, B), (Hh, Hh, B, B), (Hh + B, Hh, Hh, B), (Hh, Hh + B, B, Hh), (Hh, Hh + B + Hh, B, B)]
    for x, y, w, h in cells:
        ax.add_patch(Rectangle((bx + x * s4, by + y * s4 - 40), w * s4, h * s4, fc="#EAD7BD", ec=INK, lw=0.5))
    ax.text(bx + (Hh + B / 2) * s4, by + (Hh + B / 2) * s4 - 40, "바닥", fontsize=6, ha="center")
    ax.text(bx + (Hh + B / 2) * s4, by + (2 * Hh + 1.5 * B) * s4 - 40, "뚜껑(윗면)\n가운데 Ø6", fontsize=6, ha="center", va="center")
    mdim(ax, (bx + Hh * s4, by - 40), (bx + (Hh + B) * s4, by - 40), -5, s4)
    mdim(ax, (bx, by + Hh * s4 - 40), (bx, by + (Hh + B) * s4 - 40), 5, s4)
    mdim(ax, (bx + (Hh + B) * s4, by + (Hh + B) * s4 - 40), (bx + (2 * Hh + B) * s4, by + (Hh + B) * s4 - 40), 5, s4)
    ax.text(bx, by - 52, "택배 상자를 그대로 써도 됨 (200×200×90 근처면 OK)", fontsize=5.8)
    # 요크, 회전판, 보강판
    view_label(ax, 70, 118, "A03 요크 / A04 회전판 / A06 보강판 (1:2)")
    draw_part(ax, "A03", (40, 35), s)
    mdim(ax, (40 - 15, 35), (40 + 15, 35), -5, s)
    mdim(ax, (40 + 15, 35), (40 + 15, 35 + 110 * s), -5, s)
    draw_part(ax, "A04", (110, 70), s)
    mdim(ax, (110 - 35, 70), (110 + 35, 70), -40, s)
    draw_part(ax, "A06", (175, 70), s)
    mdim(ax, (175 - 25, 45), (175 + 25, 45), -4, s)
    # 비교·집게
    view_label(ax, 300, 118, "T01·T02 2지 집게 / MF 평판 패드 (1:2)")
    draw_part(ax, "T01", (225, 92), s)
    draw_part(ax, "T01", (225, 78), s)
    draw_part(ax, "T02", (325, 92), s)
    mdim(ax, (225, 92 - 5), (225 + 85, 92 - 5), -5, s)
    draw_part(ax, "MF-0", (345, 60), s * 2)
    draw_part(ax, "MF-1", (385, 60), s * 2)
    ax.text(330, 42, "MF: 1:1 (M2와 같은 바닥판·높이)", fontsize=5.6)
    note_box(ax, 225, 40, 100, [
        "점선(보라) = 눌러 접는 선",
        "튜브: 풀칠 날개 15mm를 안쪽으로 붙이고 테이프",
        "구멍: 연필로 표시 → 꼬치/젓가락으로 뚫기",
    ], fs=5.6, lh=3.5)


# ================================================================== DWG-08 실·고무줄 경로, 재료, 조립 순서
def sheet08():
    build(STRAIGHT, hand_only=True)
    fig, ax = new_sheet("DWG-08", "텐던 경로 계통도 · 재료 · 조립 순서", "NTS")
    # 계통도
    view_label(ax, 105, 285, "텐던(실) 경로")
    steps = ["손끝 매듭\n(끝마디)", "A겹 홈\n(3마디)", "손바닥 H02\n윗홈", "H01 구멍\n→ 손등", "손등 빨대",
             "H01 구멍\n(손목 위)", "H02 탭 홈\n= 손목 축 중심", "하박 안", "하박 윗면\n슬롯", "휘플트리", "직렬 고무줄\n+ 눈금", "방아쇠"]
    x, y = 20, 255
    for i, s_ in enumerate(steps):
        xx = x + (i % 6) * 32
        yy = y - (i // 6) * 32
        ax.add_patch(FancyBboxPatch((xx, yy - 8), 26, 16, boxstyle="round,pad=0.5", fc="#FDEDEC" if i < 9 else "#EAF6EE", ec="#a33", lw=0.5))
        ax.text(xx + 13, yy, s_, fontsize=5.4, ha="center", va="center")
        if i % 6 != 5 and i < len(steps) - 1:
            ax.annotate("", (xx + 30, yy), (xx + 26.5, yy), arrowprops=dict(arrowstyle="-|>", lw=0.5, color="#a33", mutation_scale=5))
    ax.annotate("", (x + 13, y - 32 + 9), (x + 5 * 32 + 13, y - 9), arrowprops=dict(arrowstyle="-|>", lw=0.5, color="#a33", mutation_scale=5,
                                                                                    connectionstyle="arc3,rad=-0.25"))
    ax.text(20, 205, "엄지: 끝마디 → A겹 홈 → 엄지 뿌리 블록 속 홈 → 손바닥 면 빨대 → H03 구멍 → H02 탭 홈에서 합류", fontsize=6)
    ax.text(20, 199, "손목·팔꿈치를 굽혀도 실 길이가 거의 변하지 않도록 손목에서는 축 중심을, 팔에서는 하박 안을 지난다", fontsize=6)
    # 재료표
    mats = [("골판지(택배 상자)", "B골 t≈4", "약 0.45 m²", "재단 부품 전부 (부품표)"),
            ("치실", "왁스 없는 것", "2 m", "텐던 4가닥 + 방아쇠"),
            ("빨대", "Ø5~6", "3개", "손등·손바닥 실 가이드"),
            ("고무줄", "얇은 것 / 보통", "30개", "신전(마디당 1~3) · 패드 고정 · 복원 · 중력 보상 · 힘 제한"),
            ("이쑤시개", "", "20개", "고무줄 걸이 · 휘플트리 구멍 뚫기"),
            ("나무젓가락", "둥글게 다듬기", "3쌍", "어깨 회전·상하, 팔꿈치 축"),
            ("꼬치", "Ø3", "2개", "손목 스텁 축 · 방아쇠 축"),
            ("페트병", "얇은 몸통", "1개", "손톱 F08 4장"),
            ("테이프 / 목공풀·글루건", "", "", "겹 붙이기, 튜브 풀칠"),
            ("물 담은 페트병", "500ml", "1개", "받침 무게추 · 힘 눈금 보정")]
    view_label(ax, 300, 285, "재료 (전부 일상 재료)")
    tx, ty = 220, 275
    for i, r in enumerate([("재료", "규격", "양", "용도")] + mats):
        for j, (v, w) in enumerate(zip(r, (40, 26, 20, 90))):
            ax.text(tx + sum((40, 26, 20, 90)[:j]), ty - i * 4.6, v, fontsize=5.8, weight="bold" if i == 0 else "normal")
    ax.text(220, 220, "※ 사용 안 함: 모터, 3D 출력물, 완제품, 경첩·기어·스프링 (FAQ 금지 목록)", fontsize=6, color="#a00")
    # 조립 순서
    steps2 = [
        "1. 골판지 두께를 재서 geom.py의 T를 바꾸고 템플릿을 다시 출력 (기본 4mm)",
        "2. 1:1 템플릿(A4, 배율 100%)을 상자에 붙이고 골 방향 화살표대로 재단",
        "3. 손가락 1개 시제품: 등판 + B겹 + A겹 띠 2장 → 관절선 접기 → 치실 넣고 굽힘 확인",
        "4. 손등 고무줄 개수(MCP 1 / PIP 2 / DIP 3)로 굽는 순서 맞추기",
        "5. 손가락 3개 + 엄지 → 손바닥 3겹(H01~H03) + 엄지 뿌리 블록 → 핸드형 가산점 확보",
        "6. 패드 모듈: 받침 3겹 → 시소를 위 단부터 끼우며 3겹씩 붙임 → 가는 고무줄로 덜렁거림만 잡기",
        "7. 휘플트리 막대에 실 연결 → 직렬 고무줄 → 방아쇠 / 눈금판을 물병으로 보정",
        "8. 하박·상박 튜브 접기 → 팔꿈치·어깨 축 → 회전판·요크·상자 → 팔 구조 가산점",
        "9. 리허설: 건전지(집기) → 뚜껑(쥐기) → 스펀지 → 케이블(손톱으로 뜨기) → 감자칩(눈금 1 이하)",
        "10. 평판 패드(MF) vs 프랙탈 패드(M2)로 기울어진 물체 비교 장면 촬영",
    ]
    note_box(ax, 20, 185, 380, steps2, title="조립 순서", fs=6.4, lh=4.4)
    note_box(ax, 20, 128, 380, [
        "• 치수는 시작값이에요. 손가락 1개를 먼저 만들어 보고 굽힘·패드 간섭을 확인한 뒤 조정하세요.",
        "• 모든 치수는 파라미터 하나(gripper/cad/geom.py)에서 나오므로, 바꾸면 도면·템플릿·STL이 함께 갱신돼요.",
        "• 본선(3D 출력) 버전은 같은 구조를 PLA/PETG로 얇게 만드는 것을 가정 (진행상황.md §5 설계 규칙).",
    ], title="참고", fs=6.2, lh=4.2)


def main():
    for f in (sheet01, sheet02, sheet03, sheet04, sheet05, sheet06, sheet07, sheet08):
        f()
    pdf_path = os.path.join(OUT, "도면_골판지그리퍼_A3.pdf")
    with PdfPages(pdf_path) as pdf:
        for no, title, fig in SHEETS:
            pdf.savefig(fig)
            fig.savefig(os.path.join(OUT, "sheets", f"{no}.png"), dpi=130)
            plt.close(fig)
    print("saved", pdf_path, len(SHEETS), "sheets")


if __name__ == "__main__":
    main()
