"""
Z-버퍼 래스터 렌더러 (3D 보기 전용). 화가 알고리즘에서 큰 면이 겹칠 때 생기는 순서 오류를 없앤다.
  - 부품 면을 삼각형으로 래스터화 + 깊이 비교
  - 실/빨대/고무줄(LINES)은 얇은 띠로 래스터화(깊이 약간 앞으로)
  - 윤곽선: 부품이 바뀌거나 면 방향이 크게 꺾이는 픽셀 경계를 진하게
"""
from __future__ import annotations
import numpy as np
from matplotlib import colors as mcolors
import geom

LIGHT = np.array([0.35, 0.55, 0.75]); LIGHT /= np.linalg.norm(LIGHT)


def _tris(filter_fn=None):
    """(삼각형 3x3 월드좌표, 법선, 색, 부품 인스턴스 id)."""
    out = []
    for pid, (code, M, w0, w1, color) in enumerate(geom.PLACED):
        if filter_fn and not filter_fn(code):
            continue
        o = geom.PARTS[code].outline
        R, t = M[:3, :3], M[:3, 3]
        W = lambda u, v, w: (R @ np.array([u, v, w])) + t
        bot = np.array([W(u, v, w0) for u, v in o]); top = np.array([W(u, v, w1) for u, v in o])
        idx = geom.triangulate(o)
        nb, nt = R @ np.array([0, 0, -1.0]), R @ np.array([0, 0, 1.0])
        for a, b, c in idx:
            out.append((np.array([bot[a], bot[b], bot[c]]), nb, color, pid))
            out.append((np.array([top[a], top[b], top[c]]), nt, color, pid))
        n = len(o)
        for i in range(n):
            j = (i + 1) % n
            du, dv = o[j] - o[i]
            nl = np.array([dv, -du, 0.0]); nl /= (np.linalg.norm(nl) + 1e-12)
            nw = R @ nl
            out.append((np.array([bot[i], bot[j], top[j]]), nw, color, pid))
            out.append((np.array([bot[i], top[j], top[i]]), nw, color, pid))
    return out


def zrender(R, px_per_mm=6.0, lines=None, filter_fn=None, pad_mm=6.0, edge=True, bg=(1, 1, 1)):
    """R: world->view(3x3, 행0=화면오른쪽, 행1=화면위, 행2=관찰자쪽). 반환 (img HxWx3, extent(x0,x1,y0,y1) mm)."""
    tris = _tris(filter_fn)
    V = [(R @ T.T).T for T, *_ in tris]
    allp = np.vstack(V)
    lo = allp[:, :2].min(0) - pad_mm; hi = allp[:, :2].max(0) + pad_mm
    s = px_per_mm
    Wd, Ht = int(np.ceil((hi[0] - lo[0]) * s)), int(np.ceil((hi[1] - lo[1]) * s))
    zb = np.full((Ht, Wd), -np.inf)
    col = np.ones((Ht, Wd, 3)) * np.array(bg)
    pidb = np.full((Ht, Wd), -1, dtype=np.int32)
    nrmb = np.zeros((Ht, Wd, 3))

    def to_px(P):
        return np.column_stack([(P[:, 0] - lo[0]) * s, (hi[1] - P[:, 1]) * s, P[:, 2]])

    def raster(Pp, rgb, pid, nv, bias=0.0):
        (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) = Pp
        den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(den) < 1e-9:
            return
        xa, xb = int(max(0, np.floor(min(x0, x1, x2)))), int(min(Wd - 1, np.ceil(max(x0, x1, x2))))
        ya, yb = int(max(0, np.floor(min(y0, y1, y2)))), int(min(Ht - 1, np.ceil(max(y0, y1, y2))))
        if xa > xb or ya > yb:
            return
        X, Y = np.meshgrid(np.arange(xa, xb + 1) + 0.5, np.arange(ya, yb + 1) + 0.5)
        l0 = ((y1 - y2) * (X - x2) + (x2 - x1) * (Y - y2)) / den
        l1 = ((y2 - y0) * (X - x2) + (x0 - x2) * (Y - y2)) / den
        l2 = 1 - l0 - l1
        e = -1e-6
        m = (l0 >= e) & (l1 >= e) & (l2 >= e)
        if not m.any():
            return
        Z = l0 * z0 + l1 * z1 + l2 * z2 + bias
        sub = zb[ya:yb + 1, xa:xb + 1]
        m &= Z > sub
        if not m.any():
            return
        sub[m] = Z[m]
        col[ya:yb + 1, xa:xb + 1][m] = rgb
        pidb[ya:yb + 1, xa:xb + 1][m] = pid
        if nv is not None:
            nrmb[ya:yb + 1, xa:xb + 1][m] = nv

    for (T, nrm, color, pid), P in zip(tris, V):
        nv = R @ nrm
        if nv[2] < -1e-9:  # 뒷면 제거(두께 있는 닫힌 입체)
            continue
        lam = abs(nv @ LIGHT)
        base = np.array(mcolors.to_rgb(color))
        rgb = np.clip(base * (0.55 + 0.5 * lam), 0, 1)
        raster(to_px(P), rgb, pid, nv)

    if lines:
        lid = 100000
        for pts, color, lw, label in lines:
            P3 = (R @ np.asarray(pts, float).T).T
            rgb = np.array(mcolors.to_rgb(color))
            hw = max(lw * 0.32, 0.45)  # 띠 반폭(mm)
            for i in range(len(P3) - 1):
                a, b = P3[i], P3[i + 1]
                d2 = b[:2] - a[:2]; L = np.linalg.norm(d2)
                if L < 1e-9:
                    continue
                nn = np.array([-d2[1], d2[0]]) / L * hw
                q = np.array([[*(a[:2] + nn), a[2]], [*(b[:2] + nn), b[2]], [*(b[:2] - nn), b[2]], [*(a[:2] - nn), a[2]]])
                qp = to_px(q)
                raster(qp[[0, 1, 2]], rgb, lid, None, bias=1.2)
                raster(qp[[0, 2, 3]], rgb, lid, None, bias=1.2)
            lid += 1

    if edge:
        E = np.zeros((Ht, Wd), bool)
        for dy, dx in ((0, 1), (1, 0)):
            a = pidb[: Ht - dy, : Wd - dx]; b = pidb[dy:, dx:]
            na = nrmb[: Ht - dy, : Wd - dx]; nb_ = nrmb[dy:, dx:]
            za = zb[: Ht - dy, : Wd - dx]; zb2 = zb[dy:, dx:]
            diff = (a != b) & ~((a >= 100000) & (b >= 100000))
            both_part = (a >= 0) & (b >= 0) & (a < 100000) & (b < 100000)
            crease = both_part & ((na * nb_).sum(-1) < 0.82)
            jump = both_part & (np.abs(np.where(np.isfinite(za), za, 0) - np.where(np.isfinite(zb2), zb2, 0)) > 2.0)
            line_edge = ((a >= 100000) | (b >= 100000))
            m = (diff & ~line_edge) | crease | jump
            E[: Ht - dy, : Wd - dx] |= m
        col[E] = col[E] * 0.25 + np.array([0.18, 0.13, 0.08]) * 0.75
    return np.clip(col, 0, 1), (lo[0], hi[0], lo[1], hi[1])


def png(path, R, lines=None, filter_fn=None, px_per_mm=6.0, title=None, dpi=150):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    img, ext = zrender(R, px_per_mm, lines, filter_fn)
    h, w = img.shape[:2]
    fig = plt.figure(figsize=(w / dpi, h / dpi), dpi=dpi)
    ax = fig.add_axes([0, 0, 1, 1]); ax.axis("off")
    ax.imshow(img, interpolation="lanczos")
    if title:
        ax.text(0.02, 0.98, title, transform=ax.transAxes, va="top", fontsize=11, family="Malgun Gothic")
    fig.savefig(path, dpi=dpi, facecolor="white")
    plt.close(fig)
