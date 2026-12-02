"""A3/A4 도면 공통 도구 (표제란, 치수, 지시선, 부품 외형 그리기)."""
from __future__ import annotations
import math, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon
import geom
from geom import T

plt.rcParams["font.family"] = "Malgun Gothic"
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["pdf.fonttype"] = 42
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(os.path.join(OUT, "sheets"), exist_ok=True)
A3 = (420.0, 297.0)
TODAY = "2026-12-02"
PROJ = "2027 MOBIS Robotics Challenge 예선 · 간이 그리퍼 (택배 상자 버전)"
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
                arrowprops=dict(arrowstyle="-|>", lw=0.35, color=color, mutation_scale=4, shrinkA=0, shrinkB=0), linespacing=1.6,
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
    mx = (lambda q: (-q[0], q[1])) if mirror else (lambda q: q)
    for a_, b_ in p.folds:
        A_, B_ = tf(mx(a_), origin, scale, rot), tf(mx(b_), origin, scale, rot)
        ax.plot([A_[0], B_[0]], [A_[1], B_[1]], ls=(0, (3, 2)), lw=0.45, color="#7a3e9d", zorder=3)
    for a_, b_ in p.marks:
        A_, B_ = tf(mx(a_), origin, scale, rot), tf(mx(b_), origin, scale, rot)
        ax.plot([A_[0], B_[0]], [A_[1], B_[1]], lw=0.4, color=INK, zorder=3)
    for x_, y_, s_ in p.texts:
        q = tf((x_, y_), origin, scale, rot)
        ax.text(q[0], q[1], s_, fontsize=4.5, va="center", zorder=4)
    if label:
        x0, y0, x1, y1 = p.bbox
        c = tf(((x0 + x1) / 2, (y0 + y1) / 2), origin, scale, rot)
        ax.text(c[0], c[1], code, fontsize=fs, ha="center", va="center", zorder=5, color="#5a2d0c", weight="bold")
