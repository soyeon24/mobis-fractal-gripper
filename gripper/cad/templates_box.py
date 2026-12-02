"""
[상자 버전] 실제 크기 재단 템플릿 (A4 PDF) + DXF + STL + 렌더 PNG.
python templates_box.py
  out/템플릿_A4_실제크기.pdf   인쇄: 실제 크기(100%), 페이지 맞춤 끔
  out/재단_상자그리퍼.dxf      레이어 CUT / FOLD / MARK / TEXT (mm)
  out/조립_상자그리퍼.stl, out/손_상자그리퍼.stl
  out/render_조립.png, out/render_손바닥.png, out/render_손등.png
"""
from __future__ import annotations
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Polygon, Circle, Rectangle
import geom, model_box as mb, zrender as zr
from render import view_matrix
from sheetkit import OUT, INK

plt.rcParams["font.family"] = "Malgun Gothic"
plt.rcParams["pdf.fonttype"] = 42
A4 = (210.0, 297.0)
M = 9.0            # 여백
GAP = 4.0
FOLD_C = "#7a3e9d"
POSE0 = dict(mb.POSE)


def instances():
    mb.build_all(dict(POSE0))
    out = []
    for c, p in geom.PARTS.items():
        if not p.template:
            continue
        q = geom.qty(c)
        for k in range(q):
            out.append((c, k + 1, q))
    return out


def part_geom(code, rot):
    """회전(0 또는 90) 후 윤곽/구멍/선, bbox를 (0,0) 기준으로."""
    p = geom.PARTS[code]
    R = np.array([[0, -1], [1, 0]]) if rot else np.eye(2)
    f = lambda pts: (R @ np.asarray(pts, float).T).T
    o = f(p.outline)
    lo = o.min(0)
    sh = lambda pts: f(pts) - lo
    return dict(outline=o - lo, size=o.max(0) - lo,
                holes=[(*sh([[cx, cy]])[0], r) for cx, cy, r in p.holes],
                folds=[sh([a, b]) for a, b in p.folds], marks=[sh([a, b]) for a, b in p.marks],
                flute=(None if not p.flute else ("v" if (p.flute == "u") == bool(rot) else "u")), name=p.name)


def pack(items, W, H):
    """선반(shelf) 배치. items: [(key, w, h)]  ->  pages: [[(key, x, y, rot)]] (y는 위에서 아래로)."""
    pages, page, x, y, shelf = [], [], 0.0, 0.0, 0.0
    for key in items:
        code = key[0]
        g0, g1 = part_geom(code, 0), part_geom(code, 1)
        cand = [(0, g0), (1, g1)]
        cand = [c for c in cand if c[1]["size"][0] <= W and c[1]["size"][1] <= H]
        rot, g = min(cand, key=lambda c: (c[1]["size"][1] > c[1]["size"][0] * 1.0 and c[1]["size"][1] > 60, c[1]["size"][1]))
        w, h = g["size"]
        if x + w > W:
            x, y, shelf = 0.0, y + shelf + GAP, 0.0
        if y + h > H:
            pages.append(page); page, x, y, shelf = [], 0.0, 0.0, 0.0
        page.append((key, x, y, rot))
        x += w + GAP
        shelf = max(shelf, h)
    if page:
        pages.append(page)
    return pages


def sort_items(items):
    return sorted(items, key=lambda k: -max(geom.PARTS[k[0]].bbox[3] - geom.PARTS[k[0]].bbox[1],
                                            geom.PARTS[k[0]].bbox[2] - geom.PARTS[k[0]].bbox[0]))


def make_pdf():
    items = sort_items(instances())
    W, H = A4[0] - 2 * M, A4[1] - 2 * M - 22
    pages = pack(items, W, H)
    path = os.path.join(OUT, "템플릿_A4_실제크기.pdf")
    with PdfPages(path) as pdf:
        for pi, page in enumerate(pages):
            fig = plt.figure(figsize=(A4[0] / 25.4, A4[1] / 25.4))
            ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, A4[0]); ax.set_ylim(0, A4[1]); ax.set_aspect("equal"); ax.axis("off")
            top = A4[1] - M - 12
            ax.text(M, A4[1] - M - 2, f"간이 그리퍼 재단 템플릿 (실제 크기)  {pi + 1}/{len(pages)}", fontsize=9, weight="bold", va="top")
            ax.text(M, A4[1] - M - 7.5, "인쇄: 실제 크기 100% · 페이지 맞춤 끔.  실선 = 자름 · 보라 점선 = 접는 선 · 초록 화살표 = 골 방향 · 원 = 송곳 구멍",
                    fontsize=5.6, va="top")
            for (code, k, q), x, y, rot in page:
                g = part_geom(code, rot)
                ox, oy = M + x, top - y - g["size"][1]
                o = g["outline"] + (ox, oy)
                ax.add_patch(Polygon(o, closed=True, fc="#FBF6EE", ec=INK, lw=0.5))
                for cx, cy, r in g["holes"]:
                    ax.add_patch(Circle((ox + cx, oy + cy), r, fc="white", ec=INK, lw=0.4))
                    ax.plot(ox + cx, oy + cy, marker="+", color=INK, ms=2.5, mew=0.3)
                for a_, b_ in g["folds"]:
                    ax.plot([ox + a_[0], ox + b_[0]], [oy + a_[1], oy + b_[1]], ls=(0, (3, 2)), lw=0.5, color=FOLD_C)
                for a_, b_ in g["marks"]:
                    ax.plot([ox + a_[0], ox + b_[0]], [oy + a_[1], oy + b_[1]], lw=0.3, color="#777")
                cxy = (ox + g["size"][0] / 2, oy + g["size"][1] / 2)
                fs = 5.5 if min(g["size"]) > 12 else 3.6
                ax.text(*cxy, f"{code}" + (f" {k}/{q}" if q > 1 else ""), fontsize=fs, ha="center", va="center", color="#8a3b12",
                        weight="bold", zorder=5)
                if g["flute"] and min(g["size"]) > 12:
                    d = np.array([1.0, 0]) if g["flute"] == "u" else np.array([0, 1.0])
                    c = np.array(cxy) - np.array([0, min(6, g["size"][1] * 0.25)])
                    ax.annotate("", c - d * 4, c + d * 4, arrowprops=dict(arrowstyle="<->", lw=0.4, color="#2b6e3f", mutation_scale=3.5))
            # 눈금 확인
            ax.plot([M, M + 100], [M + 4, M + 4], lw=0.8, color=INK)
            for t in range(0, 101, 10):
                ax.plot([M + t, M + t], [M + 4, M + 4 + (2.5 if t % 50 == 0 else 1.4)], lw=0.5, color=INK)
            ax.text(M + 102, M + 4, "← 이 선이 정확히 100 mm인지 자로 확인", fontsize=5.5, va="center")
            ax.add_patch(Rectangle((A4[0] - M - 20, M + 1), 20, 20, fill=False, lw=0.5, ec=INK))
            ax.text(A4[0] - M - 10, M + 11, "20×20", fontsize=4.5, ha="center", va="center")
            pdf.savefig(fig)
            fig.savefig(os.path.join(OUT, "sheets", f"TPL-{pi + 1:02d}.png"), dpi=110)
            plt.close(fig)
    return path, len(pages), len(items)


# ------------------------------------------------------------------ DXF (R12)
def make_dxf():
    items = sort_items(instances())
    pages = pack(items, 600.0, 10000.0)
    E = []

    def line(a, b, layer):
        E.append(f"0\nLINE\n8\n{layer}\n10\n{a[0]:.3f}\n20\n{a[1]:.3f}\n30\n0.0\n11\n{b[0]:.3f}\n21\n{b[1]:.3f}\n31\n0.0")

    def circle(c, r, layer):
        E.append(f"0\nCIRCLE\n8\n{layer}\n10\n{c[0]:.3f}\n20\n{c[1]:.3f}\n30\n0.0\n40\n{r:.3f}")

    def text(p, h, s, layer="TEXT"):
        E.append(f"0\nTEXT\n8\n{layer}\n10\n{p[0]:.3f}\n20\n{p[1]:.3f}\n30\n0.0\n40\n{h:.2f}\n1\n{s}")
    for (code, k, q), x, y, rot in pages[0]:
        g = part_geom(code, rot)
        ox, oy = x, -y - g["size"][1]
        o = g["outline"] + (ox, oy)
        for i in range(len(o)):
            line(o[i], o[(i + 1) % len(o)], "CUT")
        for cx, cy, r in g["holes"]:
            circle((ox + cx, oy + cy), r, "CUT")
        for a_, b_ in g["folds"]:
            line(a_ + (ox, oy), b_ + (ox, oy), "FOLD")
        for a_, b_ in g["marks"]:
            line(a_ + (ox, oy), b_ + (ox, oy), "MARK")
        text((ox + 1, oy + 1), 2.0, f"{code} {k}/{q}")   # 영문/숫자만 (CAD 글꼴 호환)
    layers = [("CUT", 7), ("FOLD", 6), ("MARK", 8), ("TEXT", 3)]
    tab = "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n4\n" + "".join(
        f"0\nLAYER\n2\n{n}\n70\n0\n62\n{c}\n6\nCONTINUOUS\n" for n, c in layers) + "0\nENDTAB\n0\nENDSEC\n"
    hdr = "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n"
    body = "0\nSECTION\n2\nENTITIES\n" + "\n".join(E) + "\n0\nENDSEC\n0\nEOF\n"
    path = os.path.join(OUT, "재단_상자그리퍼.dxf")
    with open(path, "w", encoding="ascii") as f:
        f.write(hdr + tab + body)
    return path, len(E)


# ------------------------------------------------------------------ STL + 렌더
def make_stl_and_renders():
    mb.build_all(dict(POSE0))
    p1 = os.path.join(OUT, "조립_상자그리퍼.stl"); geom.write_stl(p1)
    zr.png(os.path.join(OUT, "render_조립.png"), view_matrix(40, 16), lines=mb.LINES, px_per_mm=4.5)
    zr.png(os.path.join(OUT, "render_조립_뒤.png"), view_matrix(-130, 22), lines=mb.LINES, px_per_mm=4.5)
    hand_pose = {**POSE0, **dict(mcp=10, pip=12, dip=8, th_fold=40, th_ip=10)}
    mb.build_hand_alone(hand_pose)
    p2 = os.path.join(OUT, "손_상자그리퍼.stl"); geom.write_stl(p2)
    zr.png(os.path.join(OUT, "render_손바닥.png"), view_matrix(-115, 25), lines=mb.LINES, px_per_mm=8)
    zr.png(os.path.join(OUT, "render_손등.png"), view_matrix(65, 20), lines=mb.LINES, px_per_mm=8)
    mb.build_hand_alone({**POSE0, **dict(mcp=35, pip=45, dip=30, th_fold=60, th_ip=30)})
    zr.png(os.path.join(OUT, "render_손_쥠.png"), view_matrix(-100, 15), lines=mb.LINES, px_per_mm=8)
    return p1, p2


if __name__ == "__main__":
    if "--palm-only" in sys.argv:
        mb.FINGER_PADS = False
        OUT = os.path.join(OUT, "v1_손바닥패드만")
        os.makedirs(os.path.join(OUT, "sheets"), exist_ok=True)
    print(make_pdf())
    print(make_dxf())
    print(make_stl_and_renders())
