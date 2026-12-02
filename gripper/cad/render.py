"""
화가 알고리즘(깊이 정렬) 기반 정사영 렌더러. 3D 렌더와 정면/측면도 모두 이걸로 그린다.
"""
from __future__ import annotations
import math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection, LineCollection
from matplotlib import colors as mcolors

plt.rcParams["font.family"] = "Malgun Gothic"
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["pdf.fonttype"] = 42


def view_matrix(az, el):
    """az: Z축 기준 방위각(deg), el: 고도각(deg). 반환 R: world -> (x 화면오른쪽, y 화면위, z 화면밖=관찰자쪽)."""
    a, e = math.radians(az), math.radians(el)
    # 관찰자 방향 벡터 (월드)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    up = np.array([0, 0, 1.0])
    x = np.cross(up, d)
    if np.linalg.norm(x) < 1e-6:
        x = np.array([1.0, 0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(d, x)
    return np.vstack([x, y, d])


def view_basis(right, up):
    """임의 정사영: right, up 월드 벡터 지정(정면도 등)."""
    r = np.asarray(right, float); r /= np.linalg.norm(r)
    u = np.asarray(up, float); u /= np.linalg.norm(u)
    d = np.cross(r, u)
    return np.vstack([r, u, d])


LIGHT = np.array([0.35, 0.55, 0.75]); LIGHT /= np.linalg.norm(LIGHT)


def draw_faces(ax, faces, R, origin=(0, 0), scale=1.0, cull=True, edge_lw=0.35, side_edges=False,
               lines=None, alpha=1.0, light_view=True, zorder=1):
    polys, cols, eds, lws, depth = [], [], [], [], []
    Lv = LIGHT
    for poly, nrm, kind, color, code in faces:
        n_v = R @ nrm
        if cull and n_v[2] <= 1e-6:
            continue
        P = (R @ poly.T).T
        polys.append(P[:, :2] * scale + np.asarray(origin))
        depth.append(P[:, 2].mean() + (0.02 if kind == "cap" else 0.0))
        lam = abs(n_v @ Lv) if light_view else abs(nrm @ LIGHT)
        base = np.array(mcolors.to_rgb(color))
        shade = np.clip(base * (0.55 + 0.5 * lam), 0, 1)
        cols.append((*shade, alpha))
        if kind == "cap" or side_edges:
            eds.append((0.18, 0.13, 0.08, 1.0)); lws.append(edge_lw)
        else:
            eds.append((*shade, alpha)); lws.append(0.15)
    if lines:
        for pts, color, lw, label in lines:
            P3 = (R @ np.asarray(pts, float).T).T
            for i in range(len(P3) - 1):
                a, b = P3[i], P3[i + 1]
                d2 = b[:2] - a[:2]
                L = np.linalg.norm(d2)
                if L < 1e-9:
                    continue
                nrm2 = np.array([-d2[1], d2[0]]) / L * (lw * 0.45 / scale)
                q = np.array([a[:2] + nrm2, b[:2] + nrm2, b[:2] - nrm2, a[:2] - nrm2])
                polys.append(q * scale + np.asarray(origin))
                depth.append((a[2] + b[2]) / 2 + 1.5)
                c = (*mcolors.to_rgb(color), 1.0)
                cols.append(c); eds.append(c); lws.append(0.2)
        lines = None
    order = np.argsort(depth)
    pc = PolyCollection([polys[i] for i in order], facecolors=[cols[i] for i in order],
                        edgecolors=[eds[i] for i in order], linewidths=[lws[i] for i in order], zorder=zorder)
    ax.add_collection(pc)
    if lines:
        for pts, color, lw, label in lines:
            P = (R @ np.asarray(pts).T).T[:, :2] * scale + np.asarray(origin)
            ax.plot(P[:, 0], P[:, 1], color=color, lw=lw, solid_capstyle="round", zorder=zorder + 1)
    allp = np.vstack(polys) if polys else np.zeros((1, 2))
    return allp.min(0), allp.max(0)


def project(R, p, origin=(0, 0), scale=1.0):
    q = R @ np.asarray(p, float)
    return q[:2] * scale + np.asarray(origin)


def render_png(path, faces, R, lines=None, size=(10, 8), dpi=200, title=None, pad=10, annotate=None):
    fig = plt.figure(figsize=size, dpi=dpi)
    ax = fig.add_axes([0, 0, 1, 1])
    lo, hi = draw_faces(ax, faces, R, lines=lines)
    if annotate:
        for p, text, dxy in annotate:
            q = project(R, p)
            ax.annotate(text, q, xytext=(q[0] + dxy[0], q[1] + dxy[1]), fontsize=9,
                        arrowprops=dict(arrowstyle="-", lw=0.6, color="#333"),
                        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#666", lw=0.5), zorder=10)
            lo = np.minimum(lo, q + np.array(dxy) - 30); hi = np.maximum(hi, q + np.array(dxy) + 30)
    ax.set_xlim(lo[0] - pad, hi[0] + pad); ax.set_ylim(lo[1] - pad, hi[1] + pad)
    ax.set_aspect("equal"); ax.axis("off")
    if title:
        ax.set_title(title)
    fig.savefig(path, dpi=dpi, facecolor="white")
    plt.close(fig)
