"""
골판지 간이 그리퍼 파라메트릭 CAD - 형상 정의부.

모든 부품은 '골판지 한 겹(두께 T)'을 평면 윤곽(2D)으로 정의하고,
3D 조립은 그 윤곽을 한 겹 두께만큼 압출(extrude)해서 배치한다.
같은 데이터에서 STL, 렌더, 도면, 1:1 재단 템플릿, DXF를 만든다.

단위: mm. 좌표계
  손(H) 프레임: X = 손바닥 가로(엄지 쪽이 -X), Z = 손가락 방향, Y = 손등(+) / 손바닥(-)
  손가락(F) 프레임: 같은 축 정의. 원점 = 첫마디가 시작되는 손등 면 위의 점
  패드 모듈 프레임: u = 손가락 길이 방향, v = 바깥(물체 쪽), w = 손가락 폭 방향
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field
import numpy as np

# ----------------------------------------------------------------- 기본 파라미터
T = 4.0            # 골판지 한 겹 두께 (택배 상자 B골 기준, 실측해서 바꿀 것)
CLR = 0.3          # 원호 홈 간극
TONGUE = 1.5       # 가운데 겹의 혀(tongue) 반지름 추가량 -> 옆으로 빠지지 않게
FW = 20.0          # 손가락 폭
CH = 5.0           # 텐던 홈 폭 (A겹 가운데)
PHAL = dict(P=50.0, M=38.0, D=30.0)   # 마디 길이 (손등 쪽 기준)
FINGER_X = (-24.0, 0.0, 24.0)         # 검지, 중지, 약지 중심 X
PALM_W, PALM_H = 84.0, 90.0
TAB_W, TAB_L = 20.0, 25.0             # 손목 탭
WRIST_Z = -15.0                       # 손목 축 Z (손 프레임)
PAD_W = 3 * T                         # 패드 폭(3겹)

# 프랙탈 단 파라미터: L=접촉면 길이, D=몸통 깊이, g=부모와의 틈, R=원호 반지름, th=회전 범위(deg)
# H = D + g = 원호 중심(=접촉면)이 부모 윗면보다 높은 양.  홈 깊이 = R - H
PAD_PALM = [dict(L=56, D=7.0, g=4.0, R=14.0), dict(L=26, D=5.0, g=3.5, R=10.0), dict(L=11, D=3.5, g=2.0, R=6.5)]
PAD_M2 = [dict(L=26, D=5.0, g=3.0, R=10.0), dict(L=11, D=3.5, g=2.0, R=6.5)]
PAD_M1 = [dict(L=14, D=4.0, g=2.0, R=7.5)]


def lvl_H(p):
    return p["D"] + p["g"]


def lvl_theta(p):
    """모서리가 부모 면에 닿기 전까지 돌 수 있는 각도 (여유 0.5mm)."""
    half = p["L"] / 2
    lo, hi = 0.0, 45.0
    for _ in range(60):
        mid = (lo + hi) / 2
        a = math.radians(mid)
        drop = half * math.sin(a) - p["D"] * (1 - math.cos(a))
        if drop <= p["g"] - 0.5:
            lo = mid
        else:
            hi = mid
    return lo


# ----------------------------------------------------------------- 2D 유틸
def rect(x0, y0, x1, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)


def arc(cx, cy, r, a0, a1, step=5.0):
    n = max(3, int(abs(a1 - a0) / step) + 1)
    a = np.radians(np.linspace(a0, a1, n))
    return np.c_[cx + r * np.cos(a), cy + r * np.sin(a)]


def signed_area(p):
    x, y = p[:, 0], p[:, 1]
    return 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)


def clean(p):
    p = np.asarray(p, float)
    keep = [0]
    for i in range(1, len(p)):
        if np.linalg.norm(p[i] - p[keep[-1]]) > 1e-6:
            keep.append(i)
    p = p[keep]
    if np.linalg.norm(p[0] - p[-1]) < 1e-6:
        p = p[:-1]
    if signed_area(p) < 0:
        p = p[::-1]
    return p


def circle_poly(cx, cy, r, step=12.0):
    return arc(cx, cy, r, 0, 360 - step, step)


def notch_from_edge_top(x0, x1, ytop, depth):
    """윗변에서 아래로 파인 직사각 홈 (윤곽 생성용 점 목록, 오른쪽->왼쪽)."""
    return [[x1, ytop], [x1, ytop - depth], [x0, ytop - depth], [x0, ytop]]


def rocker_profile(p, children, tongue=False):
    """프랙탈 시소 윤곽. 원점 = 원호 중심 = 접촉면 가운데. v+ = 물체 쪽.
    children: [(uc, child_param)] 자식 시소가 놓일 위치."""
    L, D = p["L"], p["D"]
    R = p["R"] + (TONGUE if tongue else 0.0)
    b = math.sqrt(R * R - D * D)
    a0 = math.degrees(math.atan2(-D, -b))
    a1 = math.degrees(math.atan2(-D, b))
    pts = [[-L / 2, -D], [-b, -D]]
    pts += arc(0, 0, R, a0, a1, 4).tolist()
    pts += [[L / 2, -D], [L / 2, 0]]
    for uc, cp in sorted(children, key=lambda c: -c[0]):
        Rn = cp["R"] + CLR + (TONGUE if tongue else 0.0)
        Hc = lvl_H(cp)
        a = math.sqrt(Rn * Rn - Hc * Hc)
        s0 = math.degrees(math.atan2(-Hc, a))
        s1 = math.degrees(math.atan2(-Hc, -a))
        pts += [[uc + a, 0]] + arc(uc, Hc, Rn, s0, s1, 4).tolist() + [[uc - a, 0]]
    pts += [[-L / 2, 0]]
    return clean(pts)


def cradle_profile(Lc, c, p1, tongue=False):
    """받침(크래들) 윤곽: 윗면 v=0, 아래 v=-c, 가운데에 1단 시소용 원호 홈."""
    Rn = p1["R"] + CLR + (TONGUE if tongue else 0.0)
    H = lvl_H(p1)
    a = math.sqrt(Rn * Rn - H * H)
    s0 = math.degrees(math.atan2(-H, a))
    s1 = math.degrees(math.atan2(-H, -a))
    pts = [[-Lc / 2, -c], [Lc / 2, -c], [Lc / 2, 0], [a, 0]]
    pts += arc(0, H, Rn, s0, s1, 4).tolist()
    pts += [[-a, 0], [-Lc / 2, 0]]
    return clean(pts)


def cradle_depth(levels):
    p1 = levels[0]
    return p1["R"] + CLR + TONGUE - lvl_H(p1) + 1.5


def child_positions(levels):
    """프랙탈 바이스 배치: 각 시소의 자식은 ±L/4."""
    return [(-levels[i]["L"] / 4, levels[i]["L"] / 4) for i in range(len(levels) - 1)]


# ----------------------------------------------------------------- 부품 / 배치
@dataclass
class Part:
    code: str
    name: str
    outline: np.ndarray
    holes: list = field(default_factory=list)     # [(cx, cy, r)]
    folds: list = field(default_factory=list)     # [((x0,y0),(x1,y1))]  접는 선
    marks: list = field(default_factory=list)     # [((x0,y0),(x1,y1))]  표시선(눈금 등)
    texts: list = field(default_factory=list)     # [(x, y, str)]
    material: str = "골판지"
    flute: str | None = "v"                       # 골 방향: 'u' 가로 / 'v' 세로 / None
    note: str = ""
    group: str = ""
    extra_qty: int = 0                            # 3D에 안 나오는 추가 수량
    template: bool = True                         # 1:1 템플릿에 넣을지

    def __post_init__(self):
        self.outline = clean(self.outline)

    @property
    def bbox(self):
        o = self.outline
        return o[:, 0].min(), o[:, 1].min(), o[:, 0].max(), o[:, 1].max()

    @property
    def area_cm2(self):
        a = abs(signed_area(self.outline)) - sum(math.pi * r * r for _, _, r in self.holes)
        return a / 100.0


PARTS: dict[str, Part] = {}
PLACED: list = []    # (code, M(4x4 local->world), w0, w1, color)


def add_part(p: Part):
    if p.code not in PARTS:
        PARTS[p.code] = p
    return PARTS[p.code]


def qty(code):
    return sum(1 for c, *_ in PLACED if c == code) + PARTS[code].extra_qty


# 4x4 변환
def Tm(x=0, y=0, z=0):
    m = np.eye(4); m[:3, 3] = [x, y, z]; return m


def Rx(deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    m = np.eye(4); m[1, 1], m[1, 2], m[2, 1], m[2, 2] = c, -s, s, c; return m


def Ry(deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    m = np.eye(4); m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, s, -s, c; return m


def Rz(deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    m = np.eye(4); m[0, 0], m[0, 1], m[1, 0], m[1, 1] = c, -s, s, c; return m


def basis(spec):
    """'XZ' 처럼 (u,v)가 프레임의 어느 축인지. w는 나머지 축(+방향 고정)."""
    ax = {"X": np.array([1, 0, 0.]), "Y": np.array([0, 1, 0.]), "Z": np.array([0, 0, 1.]),
          "-X": np.array([-1, 0, 0.]), "-Y": np.array([0, -1, 0.]), "-Z": np.array([0, 0, -1.])}
    u, v, w = spec.split(",")
    B = np.eye(4)
    B[:3, 0], B[:3, 1], B[:3, 2] = ax[u], ax[v], ax[w]
    return B


def place(code, frame, spec, w0, w1, color):
    PLACED.append((code, frame @ basis(spec), w0, w1, color))


# ----------------------------------------------------------------- 메쉬 생성
def triangulate(poly):
    poly = np.asarray(poly)
    idx = list(range(len(poly)))
    tris = []

    def a2(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    guard = 0
    while len(idx) > 3 and guard < 20000:
        guard += 1
        n = len(idx)
        found = False
        for i in range(n):
            a, b, c = idx[i - 1], idx[i], idx[(i + 1) % n]
            if a2(poly[a], poly[b], poly[c]) <= 1e-10:
                continue
            ok = True
            for j in idx:
                if j in (a, b, c):
                    continue
                p = poly[j]
                if a2(poly[a], poly[b], p) >= -1e-12 and a2(poly[b], poly[c], p) >= -1e-12 and a2(poly[c], poly[a], p) >= -1e-12:
                    ok = False
                    break
            if ok:
                tris.append((a, b, c)); idx.pop(i); found = True
                break
        if not found:
            break
    if len(idx) == 3:
        tris.append(tuple(idx))
    return tris


def prism_faces(outline, M, w0, w1):
    """(폴리곤 3D 점, 바깥 법선, 종류) 목록."""
    o = outline
    R, t = M[:3, :3], M[:3, 3]

    def W(u, v, w):
        return (R @ np.array([u, v, w])) + t

    faces = []
    bot = np.array([W(u, v, w0) for u, v in o])
    top = np.array([W(u, v, w1) for u, v in o])
    faces.append((bot, R @ np.array([0, 0, -1.]), "cap"))
    faces.append((top, R @ np.array([0, 0, 1.]), "cap"))
    n = len(o)
    for i in range(n):
        j = (i + 1) % n
        du, dv = o[j] - o[i]
        nl = np.array([dv, -du, 0.0]); nl /= (np.linalg.norm(nl) + 1e-12)
        q = np.array([bot[i], bot[j], top[j], top[i]])
        faces.append((q, R @ nl, "side"))
    return faces


def all_faces(filter_fn=None):
    out = []
    for code, M, w0, w1, color in PLACED:
        if filter_fn and not filter_fn(code):
            continue
        for poly, nrm, kind in prism_faces(PARTS[code].outline, M, w0, w1):
            out.append((poly, nrm, kind, color, code))
    return out


def write_stl(path, filter_fn=None, M_post=None):
    import struct
    tris = []
    for code, M, w0, w1, color in PLACED:
        if filter_fn and not filter_fn(code):
            continue
        MM = M if M_post is None else M_post @ M
        o = PARTS[code].outline
        R, t = MM[:3, :3], MM[:3, 3]
        W = lambda u, v, w: (R @ np.array([u, v, w])) + t
        tri_idx = triangulate(o)
        bot = [W(u, v, w0) for u, v in o]
        top = [W(u, v, w1) for u, v in o]
        nb, nt = R @ np.array([0, 0, -1.]), R @ np.array([0, 0, 1.])
        for a, b, c in tri_idx:
            tris.append((nb, bot[a], bot[b], bot[c]))
            tris.append((nt, top[a], top[b], top[c]))
        n = len(o)
        for i in range(n):
            j = (i + 1) % n
            du, dv = o[j] - o[i]
            nl = R @ (np.array([dv, -du, 0.0]) / (math.hypot(du, dv) + 1e-12))
            tris.append((nl, bot[i], bot[j], top[j]))
            tris.append((nl, bot[i], top[j], top[i]))
    with open(path, "wb") as f:
        f.write(b"cardboard gripper".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for nrm, a, b, c in tris:
            cr = np.cross(b - a, c - a)
            if np.dot(cr, nrm) < 0:
                b, c = c, b
            f.write(struct.pack("<12fH", *nrm, *a, *b, *c, 0))
    return len(tris)
