"""QDD48 actuator: manufacturing drawings (PDF), generated from params.py and cad.py.

Run:  python drawings.py            (every sheet)
      python drawings.py 201 102    (some sheets, by part number)
      python drawings.py --png      (also write PNG previews to ../images/drawings/)

Writes ../manufacturing/drawings/QDD48-<pn>_<name>.pdf, one file per part (send it with the
part's STEP), and QDD48_drawing_set_rev<rev>.pdf with every sheet.

How the drawings work: each view is a hidden-line projection of the CadQuery solid
(OpenCascade HLR); sections are the solid cut by a plane, with the cut faces hatched.
Dimensions, fits and notes are placed in code from the same parameters that build the
solid, so a change in params.py moves the drawing with the model. The drawings carry
only what a shop needs on paper (fits, threads, datums, critical lengths and notes);
all other geometry comes from the STEP file, as the notes on each sheet say.
Projection: third angle (ASME). Every view is also labelled.
"""
from __future__ import annotations

import math
import sys
import time
from dataclasses import dataclass
from datetime import date
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.collections import LineCollection, PolyCollection  # noqa: E402
from matplotlib.patches import Circle, Polygon as MplPolygon  # noqa: E402
from shapely.geometry import LineString, MultiLineString, MultiPolygon, Polygon  # noqa: E402
from shapely.ops import unary_union  # noqa: E402

import cadquery as cq  # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Curve  # noqa: E402
from OCP.GCPnts import GCPnts_QuasiUniformDeflection  # noqa: E402
from OCP.HLRAlgo import HLRAlgo_Projector  # noqa: E402
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape  # noqa: E402
from OCP.TopAbs import TopAbs_EDGE  # noqa: E402
from OCP.TopExp import TopExp_Explorer  # noqa: E402
from OCP.TopoDS import TopoDS  # noqa: E402
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt  # noqa: E402

import cad  # noqa: E402
import gears  # noqa: E402
import params as P  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "manufacturing" / "drawings"
PNG = HERE.parent / "images" / "drawings"

plt.rcParams["lines.scale_dashes"] = False
plt.rcParams["font.family"] = "DejaVu Sans"
plt.rcParams["pdf.fonttype"] = 42

PT = 72.0 / 25.4                 # points per mm
LW = dict(thick=0.5 * PT, thin=0.25 * PT, frame=0.7 * PT, hair=0.18 * PT)
DASH = dict(hidden=(0, (3.0 * PT, 1.2 * PT)), center=(0, (9.0 * PT, 1.2 * PT, 1.2 * PT, 1.2 * PT)),
            phantom=(0, (9.0 * PT, 1.2 * PT, 1.2 * PT, 1.2 * PT, 1.2 * PT, 1.2 * PT)))
CAP = 0.73                       # cap height / font size for DejaVu Sans
H_DIM = 2.5                      # text heights (cap height, mm)
H_NOTE = 2.2
H_VIEW = 3.5
MINUS = "\u2212"
DIA = "\u00d8"
DEPTH = "\u21a7"
BLUE = "#1f4e9c"


def fs(h):
    """Font size (pt) for a cap height in mm."""
    return h / CAP * PT


# ---------------------------------------------------------------------------
# ISO 286 limits (only the grades and sizes this design uses)
# ---------------------------------------------------------------------------
_R = (3, 6, 10, 18, 30, 50)        # upper limits of the size ranges (over the previous, up to this)
_IT = {5: (4, 5, 6, 8, 9, 11), 6: (6, 8, 9, 11, 13, 16), 7: (10, 12, 15, 18, 21, 25),
       8: (14, 18, 22, 27, 33, 39)}
_SHAFT = {"g": ("es", (-2, -4, -5, -6, -7, -9)), "h": ("es", (0,) * 6),
          "f": ("es", (-6, -10, -13, -16, -20, -25)),
          "k": ("ei", (0, 1, 1, 1, 2, 2)), "m": ("ei", (2, 4, 6, 7, 8, 9))}
_HOLE = {"H": ("EI", (0,) * 6), "F": ("EI", (6, 10, 13, 16, 20, 25)),
         "K6": ("ES", (0, 2, 2, 2, 2, 3)), "N7": ("ES", (-4, -4, -4, -5, -7, -8)),
         "P7": ("ES", (-6, -8, -9, -11, -14, -17))}


def iso_limits(d: float, code: str) -> tuple[float, float]:
    """(lower, upper) deviation in mm, e.g. iso_limits(37, 'H7') -> (0.0, 0.025)."""
    i = next(k for k, r in enumerate(_R) if d <= r)
    letter, grade = code[:-1], int(code[-1])
    it = _IT[grade][i]
    if letter == "js":
        return -it / 2000, it / 2000
    if letter.islower():
        kind, vals = _SHAFT[letter]
        if kind == "es":
            return (vals[i] - it) / 1000, vals[i] / 1000
        return vals[i] / 1000, (vals[i] + it) / 1000
    kind, vals = _HOLE.get(code, _HOLE.get(letter))
    if kind == "EI":
        return vals[i] / 1000, (vals[i] + it) / 1000
    return (vals[i] - it) / 1000, vals[i] / 1000


def dev(x: float) -> str:
    if abs(x) < 1e-9:
        return "0"
    return (f"+{x:.3f}" if x > 0 else f"{MINUS}{-x:.3f}")


def fit(d: float, code: str, dia=True, nd=None) -> str:
    """'Ø37 H7 (+0.025/0)'."""
    lo, hi = iso_limits(d, code)
    n = f"{d:.{nd}f}" if nd is not None else f"{d:g}"
    return f"{DIA if dia else ''}{n} {code} ({dev(hi)}/{dev(lo)})"


def fit2(d: float, code: str, dia=True) -> tuple[str, str]:
    """('Ø37 H7', '(+0.025/0)'): for dimensions too short to carry the limits on one line."""
    t = fit(d, code, dia)
    i = t.index(" (")
    return t[:i], t[i + 1:]


def num(x: float, nd: int = 2) -> str:
    s = f"{x:.{nd}f}".rstrip("0").rstrip(".")
    return s if s not in ("-0", "") else "0"


# ---------------------------------------------------------------------------
# Projection (OpenCascade HLR) and sections
# ---------------------------------------------------------------------------
def _edges(shape, defl=0.004) -> list[np.ndarray]:
    out = []
    if shape is None or shape.IsNull():
        return out
    ex = TopExp_Explorer(shape, TopAbs_EDGE)
    while ex.More():
        e = TopoDS.Edge_s(ex.Current())
        c = BRepAdaptor_Curve(e)
        d = GCPnts_QuasiUniformDeflection(c, defl)
        if d.IsDone() and d.NbPoints() >= 2:
            pts = [c.Value(d.Parameter(i)) for i in range(1, d.NbPoints() + 1)]
            out.append(np.array([(p.X(), p.Y()) for p in pts]))
        ex.Next()
    return out


def frame(N, up):
    """Viewing frame: eye on +N, 'up' becomes +v. Returns (N, Vx, Vy) unit vectors."""
    N = np.asarray(N, float)
    N /= np.linalg.norm(N)
    up = np.asarray(up, float)
    Vy = up - np.dot(up, N) * N
    Vy /= np.linalg.norm(Vy)
    Vx = np.cross(Vy, N)
    return N, Vx, Vy


def hlr(shape: cq.Shape, N, Vx, defl=0.004):
    """Visible (sharp + silhouettes), smooth (tangent edges) and hidden edges as 2D polylines
    in view coordinates u = p.Vx, v = p.(N x Vx)."""
    algo = HLRBRep_Algo()
    algo.Add(shape.wrapped)
    algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*map(float, N)), gp_Dir(*map(float, Vx)))))
    algo.Update()
    algo.Hide()
    h = HLRBRep_HLRToShape(algo)
    vis = _edges(h.VCompound(), defl) + _edges(h.OutLineVCompound(), defl)
    smooth = _edges(h.Rg1LineVCompound(), defl)
    hid = _edges(h.HCompound(), defl) + _edges(h.OutLineHCompound(), defl)
    return vis, smooth, hid


def halfspace(N, d, big=400.0):
    """Box covering every point p with p.N > d (N must be a coordinate axis direction)."""
    N = np.asarray(N, float)
    k = int(np.argmax(np.abs(N)))
    lo, hi = [-big] * 3, [big] * 3
    if N[k] > 0:
        lo[k] = d
    else:
        hi[k] = -d
    return cad.box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])


def cut_faces(solid: cq.Shape, N, d, Vx, Vy) -> MultiPolygon:
    """Faces of 'solid' lying in the plane p.N = d, as polygons in view coordinates."""
    N = np.asarray(N, float)
    polys = []
    for f in solid.Faces():
        if f.geomType() != "PLANE":
            continue
        c = f.Center()
        n = f.normalAt(c)
        if abs(abs(np.dot([n.x, n.y, n.z], N)) - 1) > 1e-6:
            continue
        if abs(np.dot([c.x, c.y, c.z], N) - d) > 1e-5:
            continue
        vs, ts = f.tessellate(0.003, 0.05)
        pts = np.array([[np.dot([q.x, q.y, q.z], Vx), np.dot([q.x, q.y, q.z], Vy)] for q in vs])
        polys += [Polygon(pts[list(t)]) for t in ts]
    if not polys:
        return MultiPolygon()
    u = unary_union([p.buffer(1e-6) for p in polys if p.area > 1e-12]).buffer(-1e-6)
    return u if isinstance(u, MultiPolygon) else MultiPolygon([u])


# ---------------------------------------------------------------------------
# Sheet, views, dimensions
# ---------------------------------------------------------------------------
class Sheet:
    W, H = 420.0, 297.0            # A3 landscape
    M_L, M = 20.0, 10.0           # frame margins (left, others)

    def __init__(self, pn: str, title: str, **info):
        self.pn, self.title, self.info = pn, title, info
        self.fig = plt.figure(figsize=(self.W / 25.4, self.H / 25.4))
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, self.W)
        self.ax.set_ylim(0, self.H)
        self.ax.set_aspect("equal")
        self.ax.axis("off")
        self.notes: list[str] = []

    # ---- primitives (paper mm) ----
    def lines(self, segs, kind="thick", color="k", z=3):
        if not len(segs):
            return
        lw = LW["thick"] if kind in ("thick",) else LW["thin"]
        if kind == "frame":
            lw = LW["frame"]
        ls = DASH.get(kind, "solid")
        self.ax.add_collection(LineCollection([np.asarray(s) for s in segs], colors=color, linewidths=lw,
                                              linestyles=ls, zorder=z, capstyle="round", joinstyle="round"))

    def line(self, *pts, kind="thin", color="k", z=4):
        self.lines([np.array(pts)], kind, color, z)

    def text(self, x, y, s, h=H_DIM, ha="left", va="baseline", rot=0.0, color="k", weight="normal", z=6,
             bg=False, family=None, box=False):
        t = self.ax.text(x, y, s, fontsize=fs(h), ha=ha, va=va, rotation=rot, color=color, weight=weight,
                         zorder=z, rotation_mode="anchor", family=family)
        if box:        # basic (theoretically exact) dimension
            t.set_bbox(dict(boxstyle="square,pad=0.22", facecolor="white", edgecolor=color, lw=LW["thin"]))
        elif bg:
            t.set_bbox(dict(facecolor="white", edgecolor="none", pad=0.6))
        return t

    def arrow(self, tip, direction, size=2.6, width=0.95, color="k"):
        d = np.asarray(direction, float)
        d /= np.linalg.norm(d)
        n = np.array([-d[1], d[0]])
        tip = np.asarray(tip, float)
        base = tip - size * d
        self.ax.add_patch(MplPolygon([tip, base + n * width / 2, base - n * width / 2], closed=True,
                                     facecolor=color, edgecolor=color, lw=0.2, zorder=5))

    def hatch(self, geom, spacing=1.2, angle=45.0, color="k", z=2):
        if geom.is_empty:
            return
        a = math.radians(angle)
        d = np.array([math.cos(a), math.sin(a)])
        n = np.array([-d[1], d[0]])
        minx, miny, maxx, maxy = geom.bounds
        c = np.array([(minx + maxx) / 2, (miny + maxy) / 2])
        R = math.hypot(maxx - minx, maxy - miny) / 2 + 1
        segs = []
        k0 = math.floor((np.dot(c, n) - R) / spacing)
        k1 = math.ceil((np.dot(c, n) + R) / spacing)
        for k in range(k0, k1 + 1):
            o = k * spacing                          # global phase: hatches of one part line up
            p0 = n * o + d * (np.dot(c, d) - R)
            p1 = n * o + d * (np.dot(c, d) + R)
            inter = geom.intersection(LineString([p0, p1]))
            if inter.is_empty:
                continue
            for g in (inter.geoms if hasattr(inter, "geoms") else [inter]):
                if isinstance(g, LineString) and g.length > 0.05:
                    segs.append(np.array(g.coords))
        self.lines(segs, "thin", color, z)

    def fill(self, geom, color, z=1, alpha=1.0):
        for g in (geom.geoms if hasattr(geom, "geoms") else [geom]):
            if g.is_empty:
                continue
            self.ax.add_patch(MplPolygon(np.array(g.exterior.coords), closed=True, facecolor=color,
                                         edgecolor="none", zorder=z, alpha=alpha))
            for hole in g.interiors:
                self.ax.add_patch(MplPolygon(np.array(hole.coords), closed=True, facecolor="white",
                                             edgecolor="none", zorder=z + 0.1))

    def view(self, origin, scale, N, up, label=None, label_pos="below"):
        return View(self, np.asarray(origin, float), scale, *frame(N, up), label=label, label_pos=label_pos)

    # ---- dimensions (paper coordinates) ----
    def dim(self, a, b, at, text, axis="h", gap=1.0, over=1.6, text_side=+1, text_shift=0.0, h=H_DIM,
            outside=None, ext_a=True, ext_b=True, color="k", box=False, text2=None):
        """Linear dimension between paper points a and b. axis 'h': horizontal dimension line at
        y = at; 'v': vertical line at x = at."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        if axis == "h":
            pa, pb = np.array([a[0], at]), np.array([b[0], at])
            if ext_a and abs(a[1] - at) > gap:
                s = math.copysign(1, at - a[1])
                self.line(a + [0, s * gap], [a[0], at + s * over], color=color)
            if ext_b and abs(b[1] - at) > gap:
                s = math.copysign(1, at - b[1])
                self.line(b + [0, s * gap], [b[0], at + s * over], color=color)
        else:
            pa, pb = np.array([at, a[1]]), np.array([at, b[1]])
            if ext_a and abs(a[0] - at) > gap:
                s = math.copysign(1, at - a[0])
                self.line(a + [s * gap, 0], [at + s * over, a[1]], color=color)
            if ext_b and abs(b[0] - at) > gap:
                s = math.copysign(1, at - b[0])
                self.line(b + [s * gap, 0], [at + s * over, b[1]], color=color)
        self.dim_line(pa, pb, text, text_side=text_side, text_shift=text_shift, h=h, outside=outside,
                      color=color, box=box, text2=text2)

    def dim_line(self, pa, pb, text, text_side=+1, text_shift=0.0, h=H_DIM, outside=None, color="k",
                 arrows=(True, True), box=False, text2=None):
        """text2: smaller second line stacked beyond the first (limits of a fit, a remark)."""
        pa, pb = np.asarray(pa, float), np.asarray(pb, float)
        L = np.linalg.norm(pb - pa)
        d = (pb - pa) / L
        if outside is None:
            outside = L < 7.0
        if outside:
            self.line(pa - d * 4.5, pb + d * 4.5, color=color)
            if arrows[0]:
                self.arrow(pa, d, color=color)
            if arrows[1]:
                self.arrow(pb, -d, color=color)
        else:
            self.line(pa, pb, color=color)
            if arrows[0]:
                self.arrow(pa, -d, color=color)
            if arrows[1]:
                self.arrow(pb, d, color=color)
        ang = math.degrees(math.atan2(d[1], d[0]))
        if ang > 90.01 or ang < -89.99:
            ang -= 180 * math.copysign(1, ang)
            d = -d
        n = np.array([-d[1], d[0]])
        mid = (pa + pb) / 2 + d * text_shift + n * text_side * (1.4 if box else 0.9)
        va = "bottom" if text_side > 0 else "top"
        self.text(mid[0], mid[1], text, h=h, ha="center", va=va, rot=ang, color=color, box=box)
        if text2:
            q = mid + n * text_side * (h * 1.45 + 0.6)
            self.text(q[0], q[1], text2, h=2.0, ha="center", va=va, rot=ang, color=color)

    def leader(self, tip, text_at, text, h=H_DIM, ha=None, arrow=True, dot=False, color="k", lines=None,
               box=False, sub=None, fcf=None):
        """Leader from text (with a short horizontal shoulder) to tip. 'sub': smaller second line;
        fcf: (kind, tol, datums, dia) drawn under the text. Returns the text's lower-left corner."""
        tip, ta = np.asarray(tip, float), np.asarray(text_at, float)
        if ha is None:
            ha = "left" if ta[0] >= tip[0] else "right"
        sh = 2.5 if ha == "left" else -2.5
        knee = ta - [sh, 0]
        self.line(tip, knee, ta + [0, 0], color=color)
        if arrow:
            self.arrow(tip, tip - knee, color=color)
        if dot:
            self.ax.add_patch(Circle(tip, 0.45, color=color, zorder=5))
        txt = text if lines is None else "\n".join(lines)
        x = ta[0] + (0.8 if ha == "left" else -0.8)
        self.text(x, ta[1], txt, h=h, ha=ha, va="center", color=color, box=box)
        y = ta[1] - h * 0.9
        if sub:
            self.text(x, y - 2.6, sub, h=2.0, ha=ha, va="baseline", color="#222")
            y -= 3.6
        if fcf is not None:
            kind, tol, datums, dia = (list(fcf) + [(), False])[:4]
            w = (2.2 * h) * (1 + len(datums)) + max(2.2 * h, len((DIA if dia else "") + tol) * h * 0.78 + 2.0)
            fx = x if ha == "left" else x - w
            self.fcf(fx, y - 2.2 * h - 0.6, kind, tol, datums, dia=dia)
        return x, y

    def angle_dim(self, c, r, a0, a1, text, box=True, h=H_DIM, color="k"):
        """Angular dimension: arc of radius r (paper mm) about c from a0 to a1 (deg, paper frame)."""
        c = np.asarray(c, float)
        t = np.radians(np.linspace(a0, a1, 60))
        arc = np.column_stack((c[0] + r * np.cos(t), c[1] + r * np.sin(t)))
        self.lines([arc], "thin", color)
        for a, sgn in ((a0, -1), (a1, 1)):
            ar = math.radians(a)
            tip = c + r * np.array([math.cos(ar), math.sin(ar)])
            tang = np.array([-math.sin(ar), math.cos(ar)]) * sgn
            self.arrow(tip, tang, color=color)
        am = math.radians((a0 + a1) / 2)
        q = c + (r + 2.2) * np.array([math.cos(am), math.sin(am)])
        self.text(q[0], q[1], text, h=h, ha="center", va="center", color=color, box=box, bg=not box)

    # ---- GD&T ----
    def symbol(self, kind, c, s=2.4, color="k"):
        """Geometric characteristic symbol centred at c (paper mm), size s."""
        x, y = c
        L = []
        if kind == "position":
            self.ax.add_patch(Circle((x, y), s * 0.32, fill=False, lw=LW["thin"], color=color, zorder=6))
            L += [[(x - s * 0.5, y), (x + s * 0.5, y)], [(x, y - s * 0.5), (x, y + s * 0.5)]]
        elif kind == "perpendicularity":
            L += [[(x - s * 0.45, y - s * 0.4), (x + s * 0.45, y - s * 0.4)], [(x, y - s * 0.4), (x, y + s * 0.45)]]
        elif kind == "parallelism":
            L += [[(x - s * 0.45, y - s * 0.4), (x - s * 0.05, y + s * 0.45)],
                  [(x + s * 0.05, y - s * 0.4), (x + s * 0.45, y + s * 0.45)]]
        elif kind == "flatness":
            L += [[(x - s * 0.5, y - s * 0.25), (x + s * 0.25, y - s * 0.25), (x + s * 0.5, y + s * 0.25),
                   (x - s * 0.25, y + s * 0.25), (x - s * 0.5, y - s * 0.25)]]
        elif kind == "runout":
            p0, p1 = (x - s * 0.35, y - s * 0.4), (x + s * 0.35, y + s * 0.4)
            L += [[p0, p1]]
            self.arrow(p1, np.subtract(p1, p0), size=s * 0.45, width=s * 0.3, color=color)
        elif kind == "concentricity":
            for r in (0.22, 0.42):
                self.ax.add_patch(Circle((x, y), s * r, fill=False, lw=LW["thin"], color=color, zorder=6))
        self.lines([np.array(seg) for seg in L], "thin", color, 6)

    def fcf(self, x, y, kind, tol, datums=(), dia=False, h=H_DIM, color="k", leader_to=None):
        """Feature control frame with its lower-left corner at (x, y). Returns its bounding box."""
        hh = h * 2.2
        cells = [("sym", hh)]
        tol_txt = (DIA if dia else "") + tol
        cells.append((tol_txt, max(hh, len(tol_txt) * h * 0.78 + 2.0)))
        cells += [(dd, hh) for dd in datums]
        xx = x
        for content, w in cells:
            self.lines([np.array([(xx, y), (xx + w, y), (xx + w, y + hh), (xx, y + hh), (xx, y)])], "thin", color, 6)
            if content == "sym":
                self.symbol(kind, (xx + w / 2, y + hh / 2), s=h * 1.05, color=color)
            else:
                self.text(xx + w / 2, y + hh / 2, content, h=h, ha="center", va="center", color=color)
            xx += w
        if leader_to is not None:
            t = np.asarray(leader_to, float)
            start = np.array([x, y + hh / 2]) if t[0] < x else np.array([xx, y + hh / 2])
            if abs(t[0] - start[0]) < 1 or (x <= t[0] <= xx):
                start = np.array([(x + xx) / 2, y if t[1] < y else y + hh])
            self.line(start, t, color=color)
            self.arrow(t, t - start, color=color)
        return (x, y, xx, y + hh)

    def datum_on_dim(self, end, letter, direction, length=4.0):
        """Datum symbol in line with a dimension line (axis or centre-plane datum): 'end' is
        the arrow tip of the dimension line, 'direction' points away from the dimension."""
        d = np.asarray(direction, float) / np.linalg.norm(direction)
        self.datum(np.asarray(end, float), letter, direction=d, length=length)

    def datum(self, at, letter, direction=(0, -1), h=H_DIM, color="k", length=5.0):
        """Datum feature symbol: filled triangle on the feature at 'at', box with the letter at
        'length' mm along 'direction'."""
        d = np.asarray(direction, float)
        d /= np.linalg.norm(d)
        n = np.array([-d[1], d[0]])
        at = np.asarray(at, float)
        tri = [at + n * 1.3, at - n * 1.3, at + d * 2.2]
        self.ax.add_patch(MplPolygon(tri, closed=True, facecolor=color, edgecolor=color, lw=0.3, zorder=6))
        box_c = at + d * (length + h * 1.1)
        self.line(at + d * 2.2, box_c - d * h * 1.1, color=color)
        s = h * 1.1
        self.lines([np.array([box_c + (-s, -s), box_c + (s, -s), box_c + (s, s), box_c + (-s, s), box_c + (-s, -s)])],
                   "thin", color, 6)
        self.text(box_c[0], box_c[1], letter, h=h, ha="center", va="center", color=color)

    # ---- frame, title block, notes ----
    def finish(self, scale_txt: str, sheet_no: str, mass_g=None, material="", finish="", qty="",
               notes=(), files=(), notes_xy=None, notes_w=None):
        W, H, ML, M = self.W, self.H, self.M_L, self.M
        self.lines([np.array([(ML, M), (W - M, M), (W - M, H - M), (ML, H - M), (ML, M)])], "frame")
        self.lines([np.array([(5, 5), (W - 5, 5), (W - 5, H - 5), (5, H - 5), (5, 5)])], "thin")
        # zone marks
        for i in range(8):
            x = ML + (W - M - ML) * (i + 0.5) / 8
            self.text(x, H - 7.5, str(i + 1), h=2.0, ha="center", va="center")
            self.text(x, 7.5, str(i + 1), h=2.0, ha="center", va="center")
        for j, ch in enumerate("ABCDEF"):
            y = H - M - (H - 2 * M) * (j + 0.5) / 6
            self.text(12.5, y, ch, h=2.0, ha="center", va="center")
            self.text(W - 7.5, y, ch, h=2.0, ha="center", va="center")
        # title block, 180 x 56 at the bottom right
        x0, y0, x1 = W - M - 180, M, W - M
        rows = [y0, y0 + 8, y0 + 16, y0 + 24, y0 + 32, y0 + 44, y0 + 56]
        self.lines([np.array([(x0, y0), (x1, y0), (x1, rows[-1]), (x0, rows[-1]), (x0, y0)])], "frame")
        for r in rows[1:-1]:
            self.line((x0, r), (x1, r))

        def cell(xa, xb, ya, yb, label, value, h=2.6, bold=False):
            self.line((xa, ya), (xa, yb)) if xa > x0 else None
            self.text(xa + 1.2, yb - 2.2, label, h=1.5, color="#444")
            self.text(xa + 1.5, ya + 1.6, value, h=h, weight="bold" if bold else "normal")

        cell(x0, x1, rows[5], rows[6], "QDD48 quasi-direct-drive actuator", self.title, h=4.2, bold=True)
        cell(x0, x0 + 70, rows[4], rows[5], "PART NUMBER", self.pn, h=4.2, bold=True)
        cell(x0 + 70, x0 + 95, rows[4], rows[5], "REV", P.REVISION, h=4.2, bold=True)
        cell(x0 + 95, x0 + 125, rows[4], rows[5], "SHEET", sheet_no, h=3.2)
        cell(x0 + 125, x1, rows[4], rows[5], "SCALE", scale_txt, h=3.2)
        cell(x0, x1, rows[3], rows[4], "MATERIAL", material, h=2.4)
        cell(x0, x1, rows[2], rows[3], "FINISH", finish, h=2.4)
        cell(x0, x0 + 40, rows[1], rows[2], "QTY PER ACTUATOR", str(qty), h=2.6)
        cell(x0 + 40, x0 + 75, rows[1], rows[2], "MASS", f"{mass_g:.1f} g" if mass_g else "-", h=2.6)
        cell(x0 + 75, x0 + 120, rows[1], rows[2], "UNITS / PROJECTION", "mm / third angle", h=2.4)
        cell(x0 + 120, x1, rows[1], rows[2], "GENERAL TOLERANCES", "ISO 2768-mK", h=2.6)
        cell(x0, x0 + 75, rows[0], rows[1], "DATE", date.today().isoformat(), h=2.4)
        cell(x0 + 75, x1, rows[0], rows[1], "GENERATED BY", "design/drawings.py from params.py (do not scale)", h=2.2)
        # notes
        if notes:
            nx, ny = notes_xy or (ML + 4, M + 52)
            self.text(nx, ny, "NOTES", h=2.6, weight="bold")
            y = ny - 4.5
            wrap = notes_w or 105
            for i, nline in enumerate(notes, 1):
                for k, seg in enumerate(_wrap(nline, wrap)):
                    self.text(nx + (0 if k == 0 else 4.0), y, (f"{i}. " if k == 0 else "") + seg, h=H_NOTE)
                    y -= 3.6
        if files:
            self.text(x0, rows[-1] + 3.0, "FILES: " + ",  ".join(files), h=1.9, color="#333")

    def save_to(self, pdfs, png: Path | None = None):
        for f in pdfs:
            if f is not None:
                f.savefig(self.fig)
        if png is not None:
            png.parent.mkdir(parents=True, exist_ok=True)
            self.fig.savefig(png, dpi=110)
        plt.close(self.fig)

    def save(self, pdf: PdfPages | None, path: Path, png: Path | None = None):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.fig.savefig(path)
        if pdf is not None:
            pdf.savefig(self.fig)
        if png is not None:
            png.parent.mkdir(parents=True, exist_ok=True)
            self.fig.savefig(png, dpi=110)
        plt.close(self.fig)


def _wrap(s: str, n: int) -> list[str]:
    words, out, cur = s.split(" "), [], ""
    for w in words:
        if len(cur) + len(w) + 1 > n and cur:
            out.append(cur)
            cur = w
        else:
            cur = (cur + " " + w) if cur else w
    if cur:
        out.append(cur)
    return out


@dataclass
class View:
    sheet: Sheet
    origin: np.ndarray            # paper position of model point (0,0,0)
    scale: float
    N: np.ndarray
    Vx: np.ndarray
    Vy: np.ndarray
    label: str | None = None
    label_pos: str = "below"

    def uv(self, p):
        p = np.asarray(p, float)
        return np.array([p @ self.Vx, p @ self.Vy])

    def P(self, p):
        """Paper position of a 3D model point."""
        return self.origin + self.scale * self.uv(p)

    def Puv(self, u, v):
        return self.origin + self.scale * np.array([u, v])

    def draw(self, shape, hidden=False, smooth=True, section=None, hatch_angle=45.0, hatch_sp=1.3,
             extra_hidden=False, color="k"):
        """Project 'shape'. section=(N_cut, d): remove p.N_cut > d first (N_cut toward the eye)
        and hatch the cut faces."""
        s = self.sheet
        if section is not None:
            ncut, d = section
            shape = shape.cut(halfspace(ncut, d))
            poly = cut_faces(shape, ncut, d, self.Vx, self.Vy)
            from shapely import affinity
            pp = affinity.affine_transform(poly, [self.scale, 0, 0, self.scale, *self.origin])
            s.hatch(pp, spacing=hatch_sp, angle=hatch_angle, color=color)
        vis, smo, hid = hlr(shape, self.N, self.Vx)
        tr = lambda e: self.origin + self.scale * e  # noqa: E731
        s.lines([tr(e) for e in vis], "thick", color)
        if smooth:
            s.lines([tr(e) for e in smo], "thin", color)
        if hidden:
            s.lines([tr(e) for e in hid], "hidden", color, z=2)
        self._track(np.vstack([tr(e) for e in vis + smo]) if (vis or smo) else self.origin[None, :])
        return self._bb

    def bbox(self):
        return self._bb

    def title(self, text, sub=None, dy=7.0, x=None, y=None):
        """View label under the view (or at the absolute paper height y)."""
        bb = self._bb
        xm = (bb[0] + bb[2]) / 2 if x is None else x
        if y is not None:
            pass
        elif self.label_pos == "below":
            y = bb[1] - dy
        else:
            y = bb[3] + dy
        self.sheet.text(xm, y, text, h=H_VIEW, ha="center", va="top" if self.label_pos == "below" else "bottom",
                        weight="bold")
        if sub:
            self.sheet.text(xm, y - (6.0 if self.label_pos == "below" else -5.0), sub, h=2.0, ha="center",
                            va="top" if self.label_pos == "below" else "bottom", color="#333")

    # ---- model-space shortcuts ----
    def axis_line(self, p0, p1, ext=3.0):
        a, b = self.P(p0), self.P(p1)
        d = (b - a) / max(np.linalg.norm(b - a), 1e-9)
        self.sheet.lines([np.array([a - d * ext, b + d * ext])], "center")

    def centre_mark(self, c, r_model, ext=2.0):
        """Cross of centre lines over a circle of radius r_model (model mm) at model point c."""
        pc = self.P(c)
        r = r_model * self.scale + ext
        self.sheet.lines([np.array([pc - [r, 0], pc + [r, 0]]), np.array([pc - [0, r], pc + [0, r]])], "center")

    def circle(self, c, r_model, kind="center", ang=(0, 360)):
        pc = self.P(c)
        t = np.radians(np.linspace(ang[0], ang[1], 361))
        r = r_model * self.scale
        self.sheet.lines([np.column_stack((pc[0] + r * np.cos(t), pc[1] + r * np.sin(t)))], kind)

    def polyline(self, pts_uv, kind="thick", color="k", track=True):
        """Polyline given in view (u, v) model mm."""
        pp = self.origin + self.scale * np.asarray(pts_uv, float)
        self.sheet.lines([pp], kind, color)
        if track:
            self._track(pp)

    def _track(self, pp):
        bb = _bbox([pp])
        old = getattr(self, "_bb", None)
        self._bb = bb if old is None else (min(old[0], bb[0]), min(old[1], bb[1]), max(old[2], bb[2]),
                                           max(old[3], bb[3]))

    def hatch_uv(self, poly_uv, spacing=1.3, angle=45.0):
        """Hatch a polygon given in view (u, v) model mm."""
        from shapely import affinity
        self.sheet.hatch(affinity.affine_transform(poly_uv, [self.scale, 0, 0, self.scale, *self.origin]),
                         spacing=spacing, angle=angle)

    def gear_outline(self, xy, kind="thick", rot_deg=0.0):
        """2D gear outline (x, y in the part's plane) drawn in an end view (z = 0)."""
        a = math.radians(rot_deg)
        c, s_ = math.cos(a), math.sin(a)
        xy = np.asarray(xy, float) @ np.array([[c, s_], [-s_, c]])
        pts = np.column_stack((xy, np.zeros(len(xy))))
        uv = np.column_stack((pts @ self.Vx, pts @ self.Vy))
        self.polyline(np.vstack((uv, uv[:1])), kind)

    def dim(self, p0, p1, offset, text, axis=None, **kw):
        """Dimension between model points; 'offset' (paper mm) is measured from p0's paper
        position across the dimension direction. axis: 'h' or 'v' (paper)."""
        a, b = self.P(p0), self.P(p1)
        if axis is None:
            axis = "h" if abs(b[0] - a[0]) >= abs(b[1] - a[1]) else "v"
        at = (a[1] if axis == "h" else a[0]) + offset
        self.sheet.dim(a, b, at, text, axis=axis, **kw)

    def on_circle(self, c, r_model, ang_deg):
        """Paper point on a circle of radius r_model about model point c, at a paper angle."""
        a = math.radians(ang_deg)
        return self.P(c) + r_model * self.scale * np.array([math.cos(a), math.sin(a)])

    def dia(self, c, r_model, ang_deg, text, length=12.0, h=H_DIM, **kw):
        """Leader to a circle (end views): arrow on the circle at the paper angle ang_deg."""
        a = math.radians(ang_deg)
        u = np.array([math.cos(a), math.sin(a)])
        tip = self.on_circle(c, r_model, ang_deg)
        out = tip + u * length
        ha = "left" if u[0] >= 0 else "right"
        return self.sheet.leader(tip, out + ([2.5, 0] if ha == "left" else [-2.5, 0]), text, h=h, ha=ha, **kw)

    def pcd(self, r_model, ang_deg, text, length=10.0, c=(0, 0, 0)):
        """Boxed (basic) pitch-circle label with a leader to the circle."""
        return self.dia(c, r_model, ang_deg, text, length=length, box=True)


def _bbox(polys):
    if not polys:
        return (0, 0, 0, 0)
    a = np.vstack(polys)
    return (a[:, 0].min(), a[:, 1].min(), a[:, 0].max(), a[:, 1].max())


def section_arrows(sheet: Sheet, p0, p1, direction, letter="A"):
    """Cutting-plane line from p0 to p1 (paper) with view arrows pointing along 'direction'."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = np.asarray(direction, float)
    d /= np.linalg.norm(d)
    t = (p1 - p0) / np.linalg.norm(p1 - p0)
    sheet.lines([np.array([p0, p1])], "center")
    for p, s in ((p0, -1), (p1, 1)):
        sheet.lines([np.array([p, p + t * s * 4.0])], "thick")
        q = p + t * s * 4.0
        sheet.line(q, q + d * 6.0, kind="thick")
        sheet.arrow(q + d * 6.0, d, size=3.0, width=1.2)
        sheet.text(*(q + d * 3.0 + t * s * 3.0), letter, h=H_VIEW, ha="center", va="center", weight="bold")


# ---------------------------------------------------------------------------
# Shared notes and helpers for the part sheets
# ---------------------------------------------------------------------------
def std_notes(step: str, extra=(), machined=True) -> list[str]:
    n = [f"Make to the STEP model {step}. This drawing adds the fits, threads, datums and notes; "
         "where it differs from the model, the drawing applies.",
         "General tolerances ISO 2768-mK unless stated. Dimensions in mm."]
    if machined:
        n += ["Break all sharp edges 0.1-0.3 mm. No burrs in bores, slots and threads.",
              "Threads ISO metric coarse, 6H. Thread depth = full-thread length.",
              "Roughness: Ra 0.8 on fits and datum faces, Ra 3.2 elsewhere."]
    return n + list(extra)


Y_X = dict(N=(0, 1, 0), up=(1, 0, 0))          # axis horizontal (u = z), +x up, eye on +y
FROM_FRONT = dict(N=(0, 0, 1), up=(1, 0, 0))   # looking at the +z face, +x up (u = -y)
FROM_REAR = dict(N=(0, 0, -1), up=(1, 0, 0))   # looking at the -z face, +x up (u = +y)


def pcd_points(r, angles):
    return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), 0.0) for a in angles]


SHEETS = {}


def sheet(pn):
    def deco(fn):
        SHEETS[pn] = fn
        return fn
    return deco


# ---------------------------------------------------------------------------
# QDD48-201 carrier shaft
# ---------------------------------------------------------------------------
@sheet("201")
def sheet_201():
    p = cad.carrier_shaft("G")
    s = P.stack("G")
    L = s["carrier_front"] - s["carrier_rear"]
    S = Sheet(p.pn, "CARRIER SHAFT")
    sc, yc = 2.6, 168.0
    sec = S.view((200.0, yc), sc, **Y_X)
    sec.draw(p.solid, section=((0, 1, 0), 0.0), hatch_sp=1.4)
    sec.axis_line((0, 0, -2.0), (0, 0, L + 1.0))
    sec.axis_line((P.CENTER_DIST, 0, -1.5), (P.CENTER_DIST, 0, 6.5), ext=1.0)
    yt = 96.0
    sec.title("SECTION A-A", f"scale {sc:g}:1", y=yt)
    rear = S.view((108.0, yc), sc, **FROM_REAR)
    rear.draw(p.solid)
    rear.title("VIEW FROM REAR (PLANET SIDE)", f"scale {sc:g}:1", y=yt)
    front = S.view((318.0, yc), sc, **FROM_FRONT)
    front.draw(p.solid)
    front.title("VIEW FROM FRONT (OUTPUT SIDE)", f"scale {sc:g}:1", y=yt)
    # cutting plane A-A (the x-z plane) in the front view; the eye of section A-A is on +y
    section_arrows(S, front.P((17.0, 0, 0)), front.P((-17.0, 0, 0)), direction=front.uv((0, -1, 0)), letter="A")

    # ---- section: diameters and lengths
    r30, r31 = P.CARRIER_SHAFT_D / 2, P.CARRIER_SHOULDER_D / 2
    x_dim = sec.P((0, 0, L))[0] + 14.0
    sec.dim((r30, 0, L - 2.0), (-r30, 0, L - 2.0), x_dim - sec.P((0, 0, L - 2.0))[0],
            fit(P.CARRIER_SHAFT_D, "k5"), axis="v")
    S.datum_on_dim((x_dim, sec.P((-r30, 0, 0))[1]), "A", direction=(0, -1))
    sec.dim((r31, 0, 0.2), (-r31, 0, 0.2), -12.0 - 0.6, f"{DIA}{num(P.CARRIER_SHOULDER_D)}", axis="v")
    top = sec.P((r31, 0, 0))[1]
    sec.dim((r31, 0, 0), (r31, 0, L), 10.0, f"{num(L)} \u00b10.02", axis="h")
    sec.dim((r31, 0, 0), (r31, 0, P.CARRIER_SHOULDER_L), 18.0, f"{num(P.CARRIER_SHOULDER_L)} \u00b10.02",
            axis="h", outside=True)
    S.datum(sec.P((-6.0, 0, 0)), "B", direction=(-1, 0), length=7.0)
    corner = sec.P((-r31, 0, 0))
    S.leader(sec.P((-r31 + 2.5, 0, 0)), corner + [-14.0, -12.0], "rear face", ha="right",
             fcf=("perpendicularity", "0.01", ("A",), False))
    S.leader(sec.P((-r31 + 0.3, 0, P.CARRIER_SHOULDER_L)), corner + [-14.0, -24.0], "shoulder face", ha="right",
             fcf=("perpendicularity", "0.01", ("A",), False))

    # ---- rear view: planet pins and bosses
    rear.circle((0, 0, 0), P.CENTER_DIST)
    rp = pcd_points(P.CENTER_DIST, [360 * i / P.N_PLANETS for i in range(P.N_PLANETS)])
    for q in rp:
        rear.centre_mark(q, P.PLANET_BOSS_D / 2 + 0.6)
    rear.axis_line((0, -17, 0), (0, 17, 0), ext=1.0)
    rear.axis_line((-17, 0, 0), (17, 0, 0), ext=1.0)
    c0 = rear.P((0, 0, 0))
    a_top = math.degrees(math.atan2(*rear.uv(rp[0])[::-1]))
    a_r = math.degrees(math.atan2(*rear.uv(rp[1])[::-1]))
    S.angle_dim(c0, (P.CENTER_DIST + 3.6) * sc, a_r, a_top, "120\u00b0")
    S.leader(rear.on_circle(rp[0], P.PIN_D / 2, 150.0), c0 + [-62.0, 76.0],
             f"3x {fit(P.PIN_D, 'P7')} {DEPTH}{num(P.PLANET_BOSS_H + P.PIN_DEPTH_CARRIER + 1.0, 1)}",
             sub=f"on PCD {DIA}{num(2 * P.CENTER_DIST)} (basic), one on +x; depth from the boss face",
             fcf=("position", "0.01", ("A", "B"), True), ha="left")
    S.leader(rear.on_circle(rp[0], P.PLANET_BOSS_D / 2, 200.0), c0 + [-62.0, 52.0],
             f"3x boss {DIA}{num(P.PLANET_BOSS_D)}, {num(P.PLANET_BOSS_H)} \u00b10.02 high", ha="left",
             sub="clamps the planet-bearing inner rings")

    # ---- front view: output-plate screws, dowel, pilot
    fp = pcd_points(P.OUTPUT_SCREW_PCD / 2, (45, 135, 225, 315))
    front.circle((0, 0, 0), P.OUTPUT_SCREW_PCD / 2)
    for q in fp:
        front.centre_mark(q, 1.6)
    dd, dr, da = P.OUTPUT_DOWEL
    qd = pcd_points(dr, [da])[0]
    front.centre_mark(qd, dd / 2 + 0.8)
    front.axis_line((0, -17, 0), (0, 17, 0), ext=1.0)
    front.axis_line((-17, 0, 0), (17, 0, 0), ext=1.0)
    ur = [q for q in fp if front.uv(q)[0] > 0 and front.uv(q)[1] > 0][0]
    c0 = front.P((0, 0, 0))
    S.leader(front.on_circle(ur, 1.025, 45.0), c0 + [30.0, 62.0], f"4x M2.5 {DEPTH}5 (drill {DEPTH}6.5)",
             sub=f"on PCD {DIA}{num(P.OUTPUT_SCREW_PCD)} (basic), 45\u00b0 from the pins",
             fcf=("position", "0.05", ("A", "B"), True))
    S.leader(front.on_circle((0, 0, 0), P.OUTPUT_PILOT_D / 2, 300.0), c0 + [30.0, -50.0],
             f"{DIA}{num(P.OUTPUT_PILOT_D)} H7 {DEPTH}{num(P.OUTPUT_PILOT_H)} \u00b10.05",
             sub="H7 = +0.015/0", fcf=("position", "0.02", ("A",), True))
    S.leader(front.on_circle(qd, dd / 2, 135.0), c0 + [-32.0, 64.0],
             f"{fit(dd, 'H7')} {DEPTH}4", sub=f"at R{num(dr)} (basic), {num(da)}\u00b0 from +x",
             fcf=("position", "0.02", ("A", "B"), True), ha="right")

    notes = std_notes("step/QDD48-201_carrier_shaft.step", [
        f"Material {p.material}. Finish: {p.finish}.",
        f"The three pin holes set the planet positions: hold them to {DIA}0.01 (bore or ream in the "
        f"same set-up as the {DIA}30 k5 seat). Pins: 4 x 13.8 needle rollers, pressed in.",
        "Two 6706ZZ inner rings go on the 30 k5 seat with Loctite 641.",
        "Datum A: axis of the 30 k5 seat. Datum B: rear face.",
        "Angles 0\u00b0 = +x of the part (the +x pin hole); views show +x up.",
    ])
    S.finish(f"{sc:g}:1", "1/1", mass_g=p.mass(), material=p.material, finish=p.finish, qty=1, notes=notes,
             files=["step/QDD48-201_carrier_shaft.step"])
    return S


# ---------------------------------------------------------------------------
# Tables and gear data
# ---------------------------------------------------------------------------
import json  # noqa: E402

_GD = None


def gear_check() -> dict:
    global _GD
    if _GD is None:
        _GD = json.loads((HERE.parent / "manufacturing" / "gears" / "gear_check.json").read_text())
    return _GD


def table(S: Sheet, x, y, rows, widths, h=2.1, row_h=4.4, header=None, bold_rows=()):
    """Table with its top-left corner at (x, y); rows of strings."""
    W = sum(widths)
    yy = y
    segs = []
    if header:
        S.text(x + 1.2, yy - row_h + 1.25, header, h=h + 0.2, weight="bold")
        segs.append(np.array([(x, yy), (x + W, yy)]))
        yy -= row_h
    for i, r in enumerate(rows):
        segs.append(np.array([(x, yy), (x + W, yy)]))
        xx = x
        for cell, w in zip(r, widths):
            S.text(xx + 1.2, yy - row_h + 1.25, cell, h=h, weight="bold" if i in bold_rows else "normal")
            xx += w
        yy -= row_h
    segs.append(np.array([(x, yy), (x + W, yy)]))
    xx = x
    for w in [0] + list(widths):
        xx += w
        segs.append(np.array([(xx, y - (row_h if header else 0)), (xx, yy)]))
    segs.append(np.array([(x, y), (x, yy)]))
    if header:
        segs.append(np.array([(x + W, y), (x + W, y - row_h)]))
    S.lines(segs, "thin")
    return yy


def gear_rows(kind: str) -> list[tuple[str, str]]:
    g = gear_check()["inspection"][kind]
    z = {"sun": P.Z_SUN, "planet": P.Z_PLANET, "ring": P.Z_RING}[kind]
    xs = {"sun": P.X_SUN, "planet": P.X_PLANET, "ring": P.X_RING}[kind]
    pr = gears.load_profiles()[kind + "_tip"]
    d = P.MODULE * z
    rows = [("Number of teeth z", f"{z}" + (" (internal)" if kind == "ring" else "")),
            ("Module m", f"{P.MODULE}"),
            ("Pressure angle", f"{P.PRESSURE_ANGLE:g}\u00b0"),
            ("Profile shift x", f"{xs:+.2f} ({xs * P.MODULE:+.3f} mm)"),
            ("Reference diameter d", f"{d:.3f}"),
            ("Base diameter d_b", f"{d * math.cos(math.radians(P.PRESSURE_ANGLE)):.3f}"),
            ("Tip diameter d_a", f"{2 * pr[0]:.3f}"),
            ("Root diameter d_f (ref.)", f"{2 * pr[1]:.3f}")]
    if kind == "ring":
        rows += [("Space width on d (circular)", f"{g['e']:.4f}"),
                 (f"Between 2 pins {DIA}{g['Dp']}", f"{g['M_numeric']:.4f}"),
                 ("  make to", f"{g['M_min']:.4f} - {g['M_max']:.4f}")]
    else:
        rows += [("Tooth thickness on d (circular)", f"{g['s']:.4f}"),
                 (f"Over 2 pins {DIA}{g['Dp']}", f"{g['M_numeric']:.4f}"),
                 ("  make to", f"{g['M_min']:.4f} - {g['M_max']:.4f}"),
                 (f"Span over {g['k']} teeth W{g['k']}", f"{g['Wk_min']:.4f} - {g['Wk_max']:.4f}")]
    rows += [("Profile tolerance (EDM)", f"\u00b1{P.EDM_TOL:.3f} to the DXF"),
             ("Mating gears", {"sun": "planet 30T x3 (x -0.30)", "planet": "sun 12T, ring 72T internal",
                               "ring": "planet 30T x3 (x -0.30)"}[kind]),
             ("Centre distance", f"{P.CENTER_DIST:.3f}"),
             ("Backlash per mesh", "0.02 - 0.04 (from thinning)")]
    return rows


def gear_table(S, x, y, kind, dxf):
    rows = gear_rows(kind) + [("Profile file", dxf)]
    return table(S, x, y, rows, (52.0, 62.0), header="GEAR DATA")


# ---------------------------------------------------------------------------
# QDD48-102 ring housing (2 sheets)
# ---------------------------------------------------------------------------
RING_SEAT_DEPTH = 7.95      # drawing value: the outer rings stand 0-0.07 proud, the lip plate clamps them


@sheet("102")
def sheet_102():
    p = cad.ring_housing("G")
    title = "RING HOUSING (RING 72T + BEARING SEAT)"
    blank_file = f"step/{cad._fname(p, '_blank')}.step"
    st = P.stack("G")
    L = st["ring_housing_len"]
    tl = st["bearing_rear"] - st["ring_housing_rear"]          # flange length = bearing shoulder
    pr = gears.load_profiles()
    rt, rr, _ = pr["ring_tip"]
    rpitch = P.MODULE * P.Z_RING / 2
    rb, rn, H = P.OUT_BRG.D / 2, P.NOSE_D / 2, P.HOUSING_SQ / 2
    rg_o, rg_i, gd = P.REGISTER_OD / 2, P.REGISTER_GROOVE_ID / 2, P.REGISTER_H + 0.1
    sc, yc, yt = 2.0, 165.0, 100.0

    # ===== sheet 1: views =====
    S = Sheet(p.pn, title)
    rootv = p.step_solid.cut(cad.cyl(2 * rr, tl + 0.1, -0.1))   # teeth region opened to the root circle
    sec = S.view((200.0, yc), sc, **Y_X)
    sec.draw(rootv, section=((0, 1, 0), 0.0), hatch_sp=1.6)
    for sgn in (1, -1):                                         # teeth by convention: tip line, pitch line
        sec.polyline([(0, sgn * rr), (0, sgn * rt), (tl, sgn * rt), (tl, sgn * rb)])
        sec.polyline([(-1.0, sgn * rpitch), (tl + 1.0, sgn * rpitch)], kind="center", track=False)
    sec.axis_line((0, 0, -2.0), (0, 0, L + 2.0))
    sec.title("SECTION A-A", f"scale {sc:g}:1 (teeth shown unsectioned)", y=yt)
    rear = S.view((80.0, yc), sc, **FROM_REAR)
    rear.draw(p.solid)
    rear.title("VIEW FROM REAR (MAIN HOUSING SIDE)", f"scale {sc:g}:1", y=yt)
    front = S.view((350.0, yc), sc, **FROM_FRONT)
    front.draw(p.solid)
    front.title("VIEW FROM FRONT", f"scale {sc:g}:1", y=yt)
    section_arrows(S, front.P((H + 2.0, 0, 0)), front.P((-H - 2.0, 0, 0)), direction=front.uv((0, -1, 0)))
    for v_ in (rear, front):
        v_.axis_line((0, -H - 1, 0), (0, H + 1, 0), ext=1.0)
        v_.axis_line((-H - 1, 0, 0), (H + 1, 0, 0), ext=1.0)
    for q in cad.CORNERS:
        rear.centre_mark((q[0], q[1], 0), 2.2)
    front.circle((0, 0, 0), P.LIP_SCREW_R)

    # section: lengths on top, diameters right, datum A on the rear face
    xs0, xsL = sec.P((0, 0, 0))[0], sec.P((0, 0, L))[0]
    ytop, yb = sec.P((H, 0, 0))[1], sec.P((-H, 0, 0))[1]
    sec.dim((H, 0, 0), (rn, 0, tl), ytop + 9.0 - sec.P((H, 0, 0))[1], f"{num(tl)} \u00b10.03", axis="h")
    sec.dim((rn, 0, tl), (rn, 0, L), ytop + 17.0 - sec.P((rn, 0, tl))[1], f"{RING_SEAT_DEPTH:.2f} \u00b10.02",
            axis="h")
    sec.dim((H, 0, 0), (rn, 0, L), ytop + 25.0 - sec.P((H, 0, 0))[1], f"({num(tl + RING_SEAT_DEPTH)})", axis="h")
    t1, t2 = fit2(P.OUT_BRG.D, "H7")
    xb = xsL + 10.0
    sec.dim((rb, 0, L - 2.0), (-rb, 0, L - 2.0), xb - sec.P((0, 0, L - 2.0))[0], t1, axis="v", text2=t2)
    S.datum_on_dim((xb, sec.P((-rb, 0, 0))[1]), "B", direction=(0, -1))
    sec.dim((rn, 0, L - 0.5), (-rn, 0, L - 0.5), xb + 14.0 - sec.P((0, 0, L - 0.5))[0],
            f"{DIA}{num(P.NOSE_D)} 0/{MINUS}0.1", axis="v")
    S.datum(sec.P((20.0, 0, 0)), "A", direction=(-1, 0), length=5.0)
    S.leader(sec.P((-20.0, 0, 0)), (xs0 - 14.0, yb - 8.0), "rear face", ha="right",
             fcf=("flatness", "0.01", (), False))
    # view-B arrow (sheet 2) over the +x face
    xa = sec.P((0, 0, tl / 2))[0]
    S.line((xa, ytop + 35.0), (xa, ytop + 44.0))
    S.arrow((xa, ytop + 34.0), (0.0, -1.0))
    S.text(xa + 2.0, ytop + 39.0, "B", h=H_VIEW, weight="bold", va="center")

    # rear view: square, corner holes, register groove
    c0 = rear.P((0, 0, 0))
    rear.dim((-H, -H, 0), (-H, H, 0), -8.0, f"{num(P.HOUSING_SQ)} \u00b10.05", axis="h")
    rear.dim((-H, H, 0), (H, H, 0), 8.0, f"{num(P.HOUSING_SQ)} \u00b10.05", axis="v")
    cx, cy = cad.CORNERS[0]
    S.leader(rear.on_circle((cx, cy, 0), 1.35, 60.0), c0 + [46.0, 79.0],
             f"4x {DIA}2.7 THRU, csk {DIA}5.0 x 90\u00b0 far side", ha="left",
             sub=f"on a {num(2 * cx)} square (basic); M2.5 x 12 ISO 10642",
             fcf=("position", "0.1", ("A", "B"), True))
    S.leader(rear.on_circle((0, 0, 0), rg_o, 135.0), c0 + [-50.0, 95.0],
             f"register groove: OD {fit(P.REGISTER_OD, 'H7')}", ha="left",
             sub=f"ID {DIA}{num(P.REGISTER_GROOVE_ID)} \u00b10.1, depth {num(gd)} +0.1/0 (takes the 46 g6 spigot)",
             fcf=("concentricity", "0.02", ("B",), True))

    # front view: teeth, bore, shoulder, lip-plate screws
    c0 = front.P((0, 0, 0))
    S.leader(front.on_circle((0, 0, 0), rt, 118.0), (c0[0] - 18.0, c0[1] + 104.0), "teeth (between 2 pins)",
             ha="right", fcf=("runout", "0.010", ("B",), False))
    S.leader(front.on_circle((0, 0, 0), rb, 150.0), (c0[0] - 34.0, c0[1] + 82.0), f"{DIA}37 H7 bore", ha="right",
             fcf=("perpendicularity", "0.01", ("A",), True))
    S.leader(front.on_circle((0, 0, 0), (rt + rb) / 2, 62.0), (c0[0] + 22.0, c0[1] + 82.0), "bearing shoulder",
             ha="left", arrow=False, dot=True, fcf=("parallelism", "0.01", ("A",), False))
    S.leader(front.on_circle((P.LIP_SCREW_R, 0, 0), 0.8, 80.0),
             (c0[0] + 4.0, c0[1] + 104.0), f"4x M2 {DEPTH}3 (drill {DEPTH}4)", ha="left",
             sub=f"PCD {DIA}{num(2 * P.LIP_SCREW_R)} (basic)")

    notes = std_notes(blank_file + " and gears/QDD48-102_ring_72T_internal.dxf", [
        f"Material {p.material}. Finish: chemical film (MIL-DTL-5541 Type II) or bare; no anodize (fits).",
        f"Process: CNC the blank (the STEP; centre pre-bored {DIA}34.6 for the wire), then wire-EDM the 72 "
        "teeth from the DXF in one set-up, indicating on the 37 H7 bore (datum B). Main cut plus two skims.",
        f"Bearing seat depth {RING_SEAT_DEPTH} (the model shows 8.0): the two 6706ZZ outer rings must stand "
        "0 to 0.10 proud of the front face so the lip plate clamps them. See sheet 2 for teeth and side holes.",
        "Datum A: rear face (mates with QDD48-101). Datum B: axis of the 37 H7 bearing bore. "
        "Outside corners of the square R3.",
    ])
    S.finish(f"{sc:g}:1", "1/2", mass_g=p.mass(), material=p.material, finish="Chemical film or bare", qty=1,
             notes=notes, files=[blank_file, "gears/QDD48-102_ring_72T_internal.dxf"])

    # ===== sheet 2: gear data, tooth detail, view B =====
    S2 = Sheet(p.pn, title)
    gear_table(S2, 26.0, 280.0, "ring", "QDD48-102_ring_72T_internal.dxf")
    dsc = 10.0
    det = S2.view((222.0, 252.0 - rpitch * dsc), dsc, **FROM_FRONT)
    xy = np.asarray(pr["ring"], float)
    a = math.radians(math.degrees(cad.RING_ROT))
    xy = xy @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
    ang = np.degrees(np.arctan2(xy[:, 1], xy[:, 0]))
    keep = np.abs(ang) < 10.5
    prof = xy[keep][np.argsort(ang[keep])]
    pts = np.column_stack((prof, np.zeros(len(prof))))
    det.polyline(np.column_stack((pts @ det.Vx, pts @ det.Vy)))
    a0_, a1_ = ang[keep].min(), ang[keep].max()          # material between the teeth and the bore: hatched
    t = np.radians(np.linspace(a1_, a0_, 40))
    arc = np.column_stack((rb * np.cos(t), rb * np.sin(t), np.zeros_like(t)))
    ring_pts = np.vstack((pts, arc))
    det.hatch_uv(Polygon(np.column_stack((ring_pts @ det.Vx, ring_pts @ det.Vy))), spacing=2.0)
    for r_, kind in ((rt, "thin"), (rr, "thin"), (rpitch, "center"), (rb, "thin")):
        t = np.radians(np.linspace(-11.5, 11.5, 90))
        pts = np.column_stack((r_ * np.cos(t), r_ * np.sin(t), np.zeros_like(t)))
        det.polyline(np.column_stack((pts @ det.Vx, pts @ det.Vy)), kind=kind, track=False)
    for r_, lab in ((rt, f"tip {DIA}{2 * rt:.3f}"), (rpitch, f"pitch {DIA}{2 * rpitch:.3f}"),
                    (rr, f"root {DIA}{2 * rr:.2f} (ref.)"), (rb, f"bearing bore {DIA}37 H7")):
        q = det.P((r_ * math.cos(math.radians(-11.0)), r_ * math.sin(math.radians(-11.0)), 0))
        S2.leader(q, q + [24.0, {rt: -16.0, rpitch: -8.0, rr: 0.0, rb: 8.0}[r_]], lab, ha="left", h=2.2)
    det.title("DETAIL C: TEETH AT +x", f"scale {dsc:g}:1, from the front; profile per DXF \u00b10.005", y=232.0)
    # view B: the +x face of the flange (all four faces alike)
    vsc = 2.0
    vb = S2.view((300.0, 150.0), vsc, N=(1, 0, 0), up=(0, -1, 0))
    vb.draw(p.solid)
    vb.title("VIEW B", f"scale {vsc:g}:1; the +x face, all four flat faces alike", y=86.0)
    zm = tl / 2
    for t in (1, -1):
        vb.centre_mark((H, t * P.SIDE_MOUNT_Y, zm), 2.2)
    xv0 = vb.P((H, 0, 0))[0]
    vb.dim((H, P.SIDE_MOUNT_Y, zm), (H, -P.SIDE_MOUNT_Y, zm), xv0 - 12.0 - vb.P((H, 0, zm))[0],
           f"{num(2 * P.SIDE_MOUNT_Y)} (basic)", axis="v", box=False)
    ybot = vb.P((H, H, 0))[1]
    vb.dim((H, H, 0), (H, P.SIDE_MOUNT_Y, zm), ybot - 9.0 - vb.P((H, H, 0))[1], f"{num(zm)}", axis="h",
           outside=True)
    S2.leader(vb.on_circle((H, -P.SIDE_MOUNT_Y, zm), 1.25, 30.0), (xv0 + 40.0, vb.P((H, -H, 0))[1] + 10.0),
              f"8x M3 {DEPTH}4 (drill {DEPTH}5)", ha="left", sub="2 per flat face, for mounting brackets",
              fcf=("position", "0.1", ("A", "B"), True))
    S2.finish("10:1, 2:1", "2/2", mass_g=p.mass(), material=p.material, finish="Chemical film or bare", qty=1,
              notes=["Sheet 1 notes apply.",
                     "The ring is 72 teeth internal, m 0.5, x -0.30: cut the profile from the DXF only; "
                     "the detail is for reference.",
                     "Check between 2 pins (table) at three angular positions; all within the make-to band."],
              files=[blank_file, "gears/QDD48-102_ring_72T_internal.dxf"])
    return [S, S2]


# ---------------------------------------------------------------------------
# QDD48-101G / -101T main housing (2 sheets each)
# ---------------------------------------------------------------------------
def housing_sheets(v: str):
    p = cad.main_housing(v)
    m = P.VARIANTS[v].motor
    st = P.stack(v)
    title = f"MAIN HOUSING ({v})"
    step = f"step/{cad._fname(p)}.step"
    zr, zf = st["housing_rear"], st["main_housing_front"]
    zb0, zc1 = st["bulkhead_rear"], st["c1_pcb_front"]
    zsp = zf + P.REGISTER_H
    H, sc, yc, yt = P.HOUSING_SQ / 2, 1.5, 165.0, 100.0
    zmid = (zr + zsp) / 2

    # ===== sheet 1 =====
    S = Sheet(p.pn, title)
    sec = S.view((205.0 - zmid * sc, yc), sc, **Y_X)
    sec.draw(p.solid, section=((0, 1, 0), 0.0), hatch_sp=1.6)
    sec.axis_line((0, 0, zr - 2.0), (0, 0, zsp + 2.0))
    sec.title("SECTION A-A", f"scale {sc:g}:1", y=yt)
    rear = S.view((72.0, yc), sc, **FROM_REAR)
    rear.draw(p.solid)
    rear.title("VIEW FROM REAR (ELECTRONICS BAY)", f"scale {sc:g}:1", y=yt)
    front = S.view((340.0, yc), sc, **FROM_FRONT)
    front.draw(p.solid)
    front.title("VIEW FROM FRONT (MOTOR SIDE)", f"scale {sc:g}:1", y=yt)
    section_arrows(S, front.P((H + 2.0, 0, 0)), front.P((-H - 2.0, 0, 0)), direction=front.uv((0, -1, 0)))
    for v_ in (rear, front):
        v_.axis_line((0, -H - 1, 0), (0, H + 1, 0), ext=1.0)
        v_.axis_line((-H - 1, 0, 0), (H + 1, 0, 0), ext=1.0)

    xr_, xf_ = sec.P((0, 0, zr))[0], sec.P((0, 0, zsp))[0]
    ytop, ybot = sec.P((H, 0, 0))[1], sec.P((-H, 0, 0))[1]
    # lengths (top): overall, A to the motor face, spigot
    sec.dim((H, 0, zr), (H, 0, zf), ytop + 24.0 - sec.P((H, 0, zr))[1], f"{num(zf - zr)} \u00b10.1", axis="h")
    sec.dim((H, 0, 0), (H, 0, zf), ytop + 16.0 - sec.P((H, 0, 0))[1], f"{num(zf)} \u00b10.03", axis="h")
    sec.dim((H, 0, zf), (P.REGISTER_OD / 2, 0, zsp), ytop + 8.0 - sec.P((H, 0, zf))[1],
            f"{num(P.REGISTER_H)} 0/{MINUS}0.1", axis="h", outside=True)
    # bottom: bulkhead and c1 standoff face
    sec.dim((-H, 0, zc1), (-H, 0, 0), ybot - 8.0 - sec.P((-H, 0, zc1))[1], f"{num(-zc1)} \u00b10.05", axis="h")
    sec.dim((-H, 0, zb0), (-H, 0, 0), ybot - 16.0 - sec.P((-H, 0, zb0))[1], f"{num(-zb0)} \u00b10.05",
            axis="h", outside=True)
    S.leader(sec.P((-17.0, 0, zc1)), (160.0, 112.0), "c1 standoff face", ha="right")
    # diameters: spigot (datum B) right, motor bore inside
    t1, t2 = fit2(P.REGISTER_OD, "g6")
    xb = xf_ + 10.0
    sec.dim((P.REGISTER_OD / 2, 0, zsp), (-P.REGISTER_OD / 2, 0, zsp), xb - xf_, t1, axis="v", text2=t2)
    S.datum_on_dim((xb, sec.P((-P.REGISTER_OD / 2, 0, 0))[1]), "B", direction=(0, -1))
    zbd = 0.55 * zf
    sec.dim((P.MOTOR_BORE_D / 2, 0, zbd), (-P.MOTOR_BORE_D / 2, 0, zbd), 0.0,
            f"{DIA}{num(P.MOTOR_BORE_D)} +0.1/0", axis="v")
    # datum A: front face, on its extension above the part
    xa = sec.P((0, 0, zf))[0]
    S.datum((xa, ytop + 4.0), "A", direction=(-1, 0), length=4.0)
    S.leader((xa, ytop + 25.0), (xa + 9.0, ytop + 32.0), "front face", ha="left",
             fcf=("flatness", "0.02", (), False))

    # rear view (bay): pocket, c1 holes, cover screws, windows
    c0 = rear.P((0, 0, 0))
    rear.dim((-H, -H, 0), (-H, H, 0), -8.0, f"{num(P.HOUSING_SQ)} \u00b10.05", axis="h")
    q16 = (cad.C1_HOLES[0][0], cad.C1_HOLES[0][1], 0)
    S.leader(rear.on_circle(q16, 1.0, 60.0), (102.0, 244.0), f"4x M2.5 {DEPTH}4 (drill {DEPTH}5)",
             ha="left", sub=f"moteus-c1 standoffs; {num(2 * q16[0])} square (basic)",
             fcf=("position", "0.1", ("A", "B"), True))
    q21 = (P.COVER_SCREW_XY, -P.COVER_SCREW_XY, 0)
    S.leader(rear.on_circle(q21, 0.8, 120.0), (26.0, 270.0), f"4x M2 {DEPTH}4 (drill {DEPTH}5)",
             ha="left", sub=f"rear cover; {num(2 * P.COVER_SCREW_XY)} square (basic)")
    S.leader(rear.P((-P.BAY_POCKET / 2 + 0.6, -P.BAY_POCKET / 2 + 0.6, 0)), (26.0, 112.0),
             f"pocket {num(P.BAY_POCKET)} x {num(P.BAY_POCKET)} +0.1/0, R{num(P.BAY_POCKET_R)}", ha="left",
             sub=f"windows {num(P.BAY_WINDOW_W)} wide on all four walls")

    # front view: corner taps, motor screws, centre hole, wire slot
    c0 = front.P((0, 0, 0))
    cx, cy = cad.CORNERS[1]
    S.leader(front.on_circle((cx, cy, 0), 1.0, 60.0), c0 + [-6.0, 82.0],
             f"4x M2.5 {DEPTH}5.5 (drill {DEPTH}6.5)", ha="left",
             sub=f"{num(2 * cx)} square (basic)",
             fcf=("position", "0.1", ("A", "B"), True))
    if m.base_slots:
        r0, r1, a0 = m.base_slots[0]
        S.leader(front.on_circle((0, 0, 0), (r0 + r1) / 2, 100.0), c0 + [-22.0, 100.0],
                 f"4x slot {num(m.base_hole_d)} wide, R{num(r0)} to R{num(r1)} THRU", ha="right",
                 sub=f"0\u00b0/90\u00b0/180\u00b0/270\u00b0; {m.name.split(' gimbal')[0]} base screws (MEASURE)")
    else:
        r_, a_ = m.base_holes[0]
        q = pcd_points(r_, [a_])[0]
        S.leader(front.on_circle(q, m.base_hole_d / 2, 120.0), c0 + [-22.0, 100.0],
                 f"4x {DIA}{num(m.base_hole_d)} THRU", ha="right",
                 sub=f"PCD {DIA}{num(2 * r_)} (basic), 45\u00b0; motor base screws (MEASURE)",
                 fcf=("position", "0.2", ("A", "B"), True))
    S.leader(front.on_circle((0, 0, 0), m.bulkhead_centre_d / 2, 300.0), c0 + [36.0, -54.0],
             f"{DIA}{num(m.bulkhead_centre_d)} THRU", ha="left")
    S.leader(front.on_circle((0, 0, 0), 15.0, 200.0), (296.0, 140.0), "motor face", ha="right", arrow=False,
             dot=True, fcf=("parallelism", "0.02", ("A",), False))
    r0w, r1w, a0w, a1w = P.MOTOR_WIRE_SLOT
    qa = 0.5 * (a0w + a1w)
    q = front.P(((r0w + r1w) / 2 * math.cos(math.radians(qa)), (r0w + r1w) / 2 * math.sin(math.radians(qa)), 0))
    S.leader(q, (296.0, 116.0), f"wire slot R{num(r0w)} to R{num(r1w)}, {num(a1w - a0w)}\u00b0 THRU",
             ha="right", arrow=False, dot=True, sub="motor phase leads to the c1")

    notes = std_notes(step, [
        f"Material {p.material}. Finish: {p.finish}. Anodize after machining; tap before anodizing.",
        "Datum A: front face (mates with the ring housing). Datum B: axis of the 46 g6 register spigot.",
        "The motor is not centred by this part: it is located by the sun-centring jig QDD48-901 at "
        "assembly, so the motor screw holes are clearance (slots / 3.8).",
        "Side faces, +x window and mounting threads: sheet 2.",
    ])
    S.finish(f"{sc:g}:1", "1/2", mass_g=p.mass(), material=p.material, finish="Type II anodize, black",
             qty=1, notes=notes, files=[step])

    # ===== sheet 2: +x face (MA600 window), -x face (mounting threads) =====
    S2 = Sheet(p.pn, title)
    zw0, zw1 = st["window_rear"], st["window_front"]
    zcap = 0.5 * (zw0 + zw1)
    zm = zf - P.SIDE_MOUNT_BEHIND_FRONT
    top = S2.view((120.0 - zmid * sc, 200.0), sc, N=(1, 0, 0), up=(0, -1, 0))
    top.draw(p.solid)
    top.title("VIEW C: +x FACE (MA600 WINDOW)", f"scale {sc:g}:1", y=118.0)
    side = S2.view((310.0 - zmid * sc, 200.0), sc, N=(-1, 0, 0), up=(0, 1, 0))
    side.draw(p.solid)
    side.title("VIEW D: -x FACE", f"scale {sc:g}:1; +y and -y faces alike", y=118.0)
    # top view: window and cap screws
    e = H
    yt0 = top.P((e, H, 0))[1]                 # paper bottom edge (v = -y: +y is down)
    top.dim((e, P.MA600_WINDOW_W / 2, zw0), (e, -P.MA600_WINDOW_W / 2, zw0), -6.0,
            f"{num(P.MA600_WINDOW_W)} +0.2/0", axis="v")
    yh = top.P((e, -H, 0))[1]
    top.dim((e, -H, zw0), (e, -H, zw1), yh + 8.0 - top.P((e, -H, zw0))[1], f"{num(zw1 - zw0)} +0.2/0", axis="h")
    top.dim((e, -H, 0.0), (e, -H, zw0), yh + 16.0 - top.P((e, -H, 0.0))[1], f"{num(zw0)} \u00b10.1", axis="h")
    S2.text(top.P((e, -H, 0.0))[0] - 1.0, yh + 20.0, "motor face", h=2.0, ha="right")
    for t in (1, -1):
        top.centre_mark((e, t * P.MA600_CAP_SCREW_Y, zcap), 2.0)
    S2.leader(top.on_circle((e, -P.MA600_CAP_SCREW_Y, zcap), 1.0, 60.0), top.P((e, -H, zf)) + [10.0, 18.0],
              f"2x M2.5 {DEPTH}4 (drill {DEPTH}5)", ha="left",
              sub=f"MA600 cap; {num(2 * P.MA600_CAP_SCREW_Y)} apart (basic), centred on the window")
    S2.leader(top.P((e, P.BAY_WINDOW_W / 2, zr + 2.0)), top.P((e, H, zr)) + [-4.0, -14.0],
              f"bay window {num(P.BAY_WINDOW_W)} wide, open to the rear face", ha="left")
    # side view: mounting threads
    for t in (1, -1):
        side.centre_mark((-e, t * P.SIDE_MOUNT_Y, zm), 2.0)
    side.dim((-e, P.SIDE_MOUNT_Y, zm), (-e, -P.SIDE_MOUNT_Y, zm), 14.0 + (side.P((0, 0, zsp))[0] -
             side.P((0, 0, zm))[0]), f"{num(2 * P.SIDE_MOUNT_Y)} (basic)", axis="v")
    yh = side.P((-e, H, 0))[1]
    side.dim((-e, H, zm), (-e, H, zf), yh + 8.0 - side.P((-e, H, zm))[1], f"{num(P.SIDE_MOUNT_BEHIND_FRONT)} (basic)",
             axis="h", outside=True)
    S2.leader(side.on_circle((-e, -P.SIDE_MOUNT_Y, zm), 1.25, 240.0), side.P((-e, -H, zr)) + [0.0, -16.0],
              f"2x M3 {DEPTH}4 (drill {DEPTH}5) per face", ha="left",
              sub="on -x, +y and -y (6 in all), for mounting brackets",
              fcf=("position", "0.1", ("A", "B"), True))
    S2.finish(f"{sc:g}:1", "2/2", mass_g=p.mass(), material=p.material, finish="Type II anodize, black", qty=1,
              notes=["Sheet 1 notes apply.",
                     "The MA600 board sits on the printed cap QDD48-105 in this window; keep the window "
                     "edges sharp-free (the board's cable passes here)."],
              files=[step])
    return [S, S2]


@sheet("101G")
def sheet_101g():
    return housing_sheets("G")


@sheet("101T")
def sheet_101t():
    return housing_sheets("T")


# ---------------------------------------------------------------------------
# QDD48-202 carrier rear plate
# ---------------------------------------------------------------------------
@sheet("202")
def sheet_202():
    p = cad.rear_plate("G")
    S = Sheet(p.pn, "CARRIER REAR PLATE")
    sc, yc, yt = 2.8, 170.0, 100.0
    T, R, rs = P.REAR_PLATE_T, P.PLATE_D / 2, P.RING_MAGNET["ID"] / 2
    sec = S.view((205.0, yc), sc, **Y_X)
    sec.draw(p.solid, section=((0, 1, 0), 0.0))
    sec.axis_line((0, 0, -2.0), (0, 0, T + 1.2))
    sec.axis_line((P.CENTER_DIST, 0, -1.6), (P.CENTER_DIST, 0, T + 0.8), ext=1.0)
    sec.title("SECTION A-A", f"scale {sc:g}:1", y=yt)
    rear = S.view((95.0, yc), sc, **FROM_REAR)
    rear.draw(p.solid)
    rear.title("VIEW FROM REAR (MAGNET SIDE)", f"scale {sc:g}:1", y=yt)
    front = S.view((318.0, yc), sc, **FROM_FRONT)
    front.draw(p.solid)
    front.title("VIEW FROM FRONT (PLANET SIDE)", f"scale {sc:g}:1", y=yt)
    section_arrows(S, front.P((R + 2.0, 0, 0)), front.P((-R - 2.0, 0, 0)), direction=front.uv((0, -1, 0)))
    for v_ in (rear, front):
        v_.axis_line((0, -R - 1, 0), (0, R + 1, 0), ext=1.0)
        v_.axis_line((-R - 1, 0, 0), (R + 1, 0, 0), ext=1.0)
        v_.circle((0, 0, 0), P.CENTER_DIST)
    # section
    xr = sec.P((0, 0, T + P.PLANET_BOSS_H))[0]
    sec.dim((R, 0, 1.5), (-R, 0, 1.5), xr + 13.0 - sec.P((0, 0, 1.5))[0], f"{DIA}{num(P.PLATE_D)} 0/{MINUS}0.2",
            axis="v")
    xl = sec.P((0, 0, -P.MAGNET_SPIGOT_H))[0] - 22.0
    sec.dim((rs, 0, -0.5), (-rs, 0, -0.5), xl - sec.P((0, 0, -0.5))[0],
            f"{DIA}{num(2 * rs)} {MINUS}0.05/{MINUS}0.15", axis="v")
    S.datum_on_dim((xl, sec.P((-rs, 0, 0))[1]), "B", direction=(0, -1))
    top = sec.P((R, 0, 0))[1]
    sec.dim((R - P.REAR_PLATE_CHAMFER, 0, 0), (R, 0, T), top - sec.P((R - 1, 0, 0))[1] + 9.0,
            f"{num(T)} \u00b10.05", axis="h")
    sec.dim((rs, 0, -P.MAGNET_SPIGOT_H), (rs, 0, 0), top - sec.P((rs, 0, 0))[1] + 17.0,
            f"{num(P.MAGNET_SPIGOT_H)} \u00b10.05", axis="h", outside=True)
    S.datum(sec.P((R - 3.0, 0, 0)), "A", direction=(-1, 0), length=9.0)
    S.leader(sec.P((-R + 0.5, 0, 0.5)), sec.P((-R, 0, T)) + [18.0, -12.0], f"{num(P.REAR_PLATE_CHAMFER)} x 45\u00b0",
             ha="left", sub="keeps the MA600 board clear")
    S.leader(sec.P((-rs, 0, -0.5)), (172.0, 118.0), "spigot axis", ha="right",
             fcf=("perpendicularity", "0.02", ("A",), True))
    # rear view
    c0 = rear.P((0, 0, 0))
    S.leader(rear.on_circle((0, 0, 0), P.SUN_CLEAR_BORE / 2, 60.0), c0 + [30.0, 72.0],
             f"{DIA}{num(P.SUN_CLEAR_BORE)} THRU", ha="left", sub="clears the sun tips (7.3)")
    S.leader(rear.on_circle((0, 0, 0), (rs + R - P.REAR_PLATE_CHAMFER) / 2, 135.0), c0 + [-58.0, 64.0],
             "ring magnet 32 x 22 x 4 sits on this face", ha="left", sub="bond with Loctite 638; no ferrous chips",
             arrow=False, dot=True)
    # front view: pin holes, bosses
    c0 = front.P((0, 0, 0))
    top_pin = (P.CENTER_DIST, 0.0, 0.0)
    S.leader(front.on_circle(top_pin, P.PIN_D / 2, 45.0), c0 + [24.0, 64.0],
             f"3x {fit(P.PIN_D, 'H7')} THRU",
             sub=f"PCD {DIA}{num(2 * P.CENTER_DIST)} (basic), 120\u00b0 (basic), one on +x",
             fcf=("position", "0.01", ("A", "B"), True))
    S.leader(front.on_circle(top_pin, P.PLANET_BOSS_D / 2, 150.0), c0 + [-30.0, 64.0],
             f"3x boss {DIA}{num(P.PLANET_BOSS_D)}, {num(P.PLANET_BOSS_H)} \u00b10.02 high", ha="right",
             sub="boss faces", fcf=("parallelism", "0.01", ("A",), False))
    notes = std_notes("step/QDD48-202_carrier_rear_plate.step", [
        f"Material {p.material}. Finish: {p.finish}.",
        "Pins (4 x 13.8 needle rollers) are bonded into the 4 H7 holes with Loctite 648 at assembly; "
        "press the plate on until the bosses touch the planet-bearing inner rings.",
        "The 3 pin holes must match the carrier shaft QDD48-201 (same PCD, same position tolerance).",
        "Datum A: rear face (magnet seat). Datum B: axis of the 22 mm spigot.",
    ])
    S.finish(f"{sc:g}:1", "1/1", mass_g=p.mass(), material=p.material, finish=p.finish, qty=1, notes=notes,
             files=["step/QDD48-202_carrier_rear_plate.step"])
    return S


# ---------------------------------------------------------------------------
# QDD48-203 output plate
# ---------------------------------------------------------------------------
@sheet("203")
def sheet_203():
    p = cad.output_plate("G")
    s = P.stack("G")
    S = Sheet(p.pn, "OUTPUT PLATE")
    sc, yc, yt = 2.6, 170.0, 98.0
    T, R = P.OUTPUT_PLATE_T, P.OUTPUT_PLATE_D / 2
    boss_h = s["output_plate_rear"] - s["carrier_front"]
    pl = cad.OUTPUT_PILOT_LEN
    rb, rpl = P.OUTPUT_BOSS_D / 2, P.OUTPUT_PILOT_D / 2
    sec = S.view((205.0, yc), sc, **Y_X)
    sec.draw(p.solid, section=((0, 1, 0), 0.0))
    sec.axis_line((0, 0, -boss_h - pl - 1.0), (0, 0, T + 1.0))
    sec.title("SECTION A-A", f"scale {sc:g}:1", y=yt)
    rear = S.view((95.0, yc), sc, **FROM_REAR)
    rear.draw(p.solid)
    rear.title("VIEW FROM REAR (CARRIER SIDE)", f"scale {sc:g}:1", y=yt)
    front = S.view((318.0, yc), sc, **FROM_FRONT)
    front.draw(p.solid)
    front.title("VIEW FROM FRONT (OUTPUT FACE)", f"scale {sc:g}:1", y=yt)
    section_arrows(S, front.P((R + 2.0, 0, 0)), front.P((-R - 2.0, 0, 0)), direction=front.uv((0, -1, 0)))
    for v_ in (rear, front):
        v_.axis_line((0, -R - 1, 0), (0, R + 1, 0), ext=1.0)
        v_.axis_line((-R - 1, 0, 0), (R + 1, 0, 0), ext=1.0)
    for q in pcd_points(P.USER_SCREW_PCD / 2, (0, 90, 180, 270)):
        front.centre_mark(q, 2.0)
    front.circle((0, 0, 0), P.USER_SCREW_PCD / 2)
    front.circle((0, 0, 0), P.OUTPUT_SCREW_PCD / 2)
    # section dims
    xr = sec.P((0, 0, T))[0]
    sec.dim((R, 0, 1.5), (-R, 0, 1.5), xr + 12.0 - sec.P((0, 0, 1.5))[0], f"{DIA}{num(P.OUTPUT_PLATE_D)}", axis="v")
    xl = sec.P((0, 0, -boss_h - pl))[0] - 10.0
    t1, t2 = fit2(P.OUTPUT_PILOT_D, "g6")
    sec.dim((rpl, 0, -boss_h - pl / 2), (-rpl, 0, -boss_h - pl / 2), xl - sec.P((0, 0, -boss_h - pl / 2))[0],
            t1, axis="v", text2=t2)
    S.datum_on_dim((xl, sec.P((-rpl, 0, 0))[1]), "B", direction=(0, -1))
    xl2 = sec.P((0, 0, -boss_h))[0] - 34.0
    sec.dim((rb, 0, -boss_h / 2), (-rb, 0, -boss_h / 2), xl2 - sec.P((0, 0, -boss_h / 2))[0],
            f"{DIA}{num(P.OUTPUT_BOSS_D)}", axis="v")
    ytop = sec.P((R, 0, 0))[1]
    sec.dim((R, 0, 0), (R, 0, T), 9.0, f"{num(T)} \u00b10.05", axis="h")
    sec.dim((rb, 0, -boss_h), (R, 0, 0), ytop + 17.0 - sec.P((rb, 0, 0))[1], f"{num(boss_h)} \u00b10.02",
            axis="h", outside=True)
    sec.dim((rpl, 0, -boss_h - pl), (rb, 0, -boss_h), ytop + 25.0 - sec.P((rpl, 0, 0))[1],
            f"{num(pl)} \u00b10.05", axis="h", outside=True)
    S.datum(sec.P((-rb + 3.0, 0, -boss_h)), "A", direction=(-1, 0), length=16.0)
    S.leader(sec.P((R - 1.0, 0, T)), sec.P((R + 3.0, 0, T + 8.0)), "output face", ha="left",
             fcf=("parallelism", "0.02", ("A",), False))
    # front view callouts
    c0 = front.P((0, 0, 0))
    q_ur = [q for q in pcd_points(P.OUTPUT_SCREW_PCD / 2, (45, 135, 225, 315))
            if front.uv(q)[0] > 0 and front.uv(q)[1] > 0][0]
    S.leader(front.on_circle(q_ur, 2.5, 45.0), c0 + [28.0, 66.0], f"4x {DIA}2.7 THRU, csk {DIA}5.0 x 90\u00b0",
             sub=f"PCD {DIA}{num(P.OUTPUT_SCREW_PCD)} (basic), 45\u00b0; M2.5 ISO 10642",
             fcf=("position", "0.1", ("A", "B"), True))
    dd, dr, da = P.OUTPUT_DOWEL
    qd = pcd_points(dr, [da])[0]
    S.leader(front.on_circle(qd, dd / 2, 150.0), c0 + [-26.0, 66.0], f"{fit(dd, 'H7')} THRU", ha="right",
             sub=f"R{num(dr)} (basic), {num(da)}\u00b0 from +x (as on 201)",
             fcf=("position", "0.02", ("A", "B"), True))
    q_top = (P.USER_SCREW_PCD / 2, 0, 0)
    S.leader(front.on_circle(q_top, 1.5, 20.0), c0 + [36.0, 44.0], "4x M3 THRU",
             sub=f"PCD {DIA}{num(P.USER_SCREW_PCD)} (basic), 0\u00b0/90\u00b0; for your link",
             fcf=("position", "0.1", ("A", "B"), True))
    S.leader(front.on_circle((0, 0, 0), P.USER_PILOT_D / 2, 300.0), c0 + [32.0, -46.0],
             f"{fit(P.USER_PILOT_D, 'H7')} {DEPTH}2", sub="optional centring for your link",
             fcf=("position", "0.02", ("A", "B"), True))
    notes = std_notes("step/QDD48-203_output_plate.step", [
        f"Material {p.material}. Finish: {p.finish} (no anodize: it would close the fits).",
        "Datum A: rear face of the boss (seats on the carrier shaft). Datum B: axis of the 10 g6 pilot.",
        "The pilot is 0.2 shorter than its 1.5 deep recess in 201, so the boss face seats first.",
        "User screws: M3, engaging at most 3 mm; the tips must not stand more than 1 mm past the rear face.",
    ])
    S.finish(f"{sc:g}:1", "1/1", mass_g=p.mass(), material=p.material, finish=p.finish, qty=1, notes=notes,
             files=["step/QDD48-203_output_plate.step"])
    return S


# ---------------------------------------------------------------------------
# QDD48-204 planet gear
# ---------------------------------------------------------------------------
@sheet("204")
def sheet_204():
    p = cad.planet("G")
    S = Sheet(p.pn, "PLANET GEAR 30T")
    sc, yc, yt = 5.0, 178.0, 112.0
    pr = gears.load_profiles()
    rt, rr, _ = pr["planet_tip"]
    rp, rb, W = P.MODULE * P.Z_PLANET / 2, P.PLANET_BORE / 2, P.FACE_WIDTH
    front = S.view((100.0, yc), sc, **FROM_REAR)       # left of the section = seen from -z (third angle)
    front.gear_outline(pr["planet"])
    front.circle((0, 0, 0), rb, kind="thick")
    front.circle((0, 0, 0), rp)
    front.axis_line((0, -rt - 1, 0), (0, rt + 1, 0), ext=1.5)
    front.axis_line((-rt - 1, 0, 0), (rt + 1, 0, 0), ext=1.5)
    front.title("END VIEW (BOTH FACES ALIKE)", f"scale {sc:g}:1 (teeth: QDD48-204_planet_30T.dxf)", y=yt)
    sec = S.view((205.0, yc), sc, **Y_X)
    for sgn in (1, -1):          # teeth unsectioned: tip and root lines thick, pitch line chain
        sec.polyline([(0, sgn * rb), (0, sgn * rt), (W, sgn * rt), (W, sgn * rb)])
        sec.polyline([(0, sgn * rr), (W, sgn * rr)])
        sec.polyline([(0, sgn * rb), (W, sgn * rb)])
        sec.polyline([(-1.0, sgn * rp), (W + 1.0, sgn * rp)], kind="center", track=False)
        sec.hatch_uv(Polygon([(0, sgn * rb), (W, sgn * rb), (W, sgn * rr), (0, sgn * rr)]), spacing=1.4)
    sec.axis_line((0, 0, -1.5), (0, 0, W + 1.5))
    sec.title("SECTION A-A", f"scale {sc:g}:1 (teeth shown unsectioned)", y=yt)
    section_arrows(S, front.P((rt + 2.0, 0, 0)), front.P((-rt - 2.0, 0, 0)), direction=front.uv((0, -1, 0)))
    sec.dim((rt, 0, W), (-rt, 0, W), 11.0, f"{DIA}{2 * rt:.3f} (tip, per DXF)", axis="v")
    xl = sec.P((0, 0, 0))[0] - 11.0
    sec.dim((rb, 0, 0), (-rb, 0, 0), -11.0, fit(P.PLANET_BORE, "K6"), axis="v")
    S.datum_on_dim((xl, sec.P((-rb, 0, 0))[1]), "A", direction=(0, -1))
    sec.dim((rt, 0, 0), (rt, 0, W), 9.0, f"{num(W)} \u00b10.02", axis="h")
    S.datum(sec.P((-rr - 0.4, 0, 0)), "B", direction=(-1, 0), length=6.0)
    S.leader(sec.P((-rr, 0, W)), sec.P((-rr, 0, W)) + [20.0, -14.0], "both faces", ha="left",
             fcf=("parallelism", "0.01", ("B",), False))
    S.leader(sec.P((rt, 0, W * 0.6)), sec.P((rt, 0, W)) + [16.0, 14.0], "teeth (over 2 pins)", ha="left",
             fcf=("runout", "0.010", ("A",), False))
    S.leader(sec.P((rb, 0, W * 0.5)), sec.P((rt, 0, W)) + [16.0, -10.0], "bore", ha="left",
             fcf=("perpendicularity", "0.01", ("B",), True))
    gear_table(S, 292.0, 160.0, "planet", "QDD48-204_planet_30T.dxf")
    notes = std_notes("step/QDD48-204_planet_gear_30t.step", [
        f"Material {p.material}.",
        "Wire EDM: teeth and the 8 K6 bore in ONE set-up, from ground 6.0 plate or a sliced bar "
        "(see GEARS.md). Main cut plus two skim cuts; flank Ra 0.8.",
        "First article: report over-pins, span and runout. The skim cuts remove the recast layer.",
        "Break the bore edges 0.1 by hand (bearing entry). Two MR84ZZ are pressed in with Loctite 641.",
        "Datum A: bore axis. Datum B: one face.",
    ], machined=False)
    S.finish(f"{sc:g}:1", "1/1", mass_g=p.mass(), material=p.material, finish="None (17-4PH H900 as cut)", qty=3,
             notes=notes, files=["step/QDD48-204_planet_gear_30t.step", "gears/QDD48-204_planet_30T.dxf"])
    return S


# ---------------------------------------------------------------------------
# QDD48-205G / T sun rod
# ---------------------------------------------------------------------------
@sheet("205")
def sheet_205():
    S = Sheet("QDD48-205G / -205T", "SUN ROD 12T (G AND T)")
    pr = gears.load_profiles()
    rt, rr, _ = pr["sun_tip"]
    rp, rs = P.MODULE * P.Z_SUN / 2, P.SUN_SHANK_D / 2
    sc = 4.0
    masses = {}
    for v, yc, yt in (("G", 238.0, 205.0), ("T", 152.0, 110.0)):
        x0 = 62.0
        p = cad.sun_rod(v)
        masses[v] = p.mass()
        st = P.stack(v)
        L = st["sun_front"] - st["sun_rear"]
        zt = st["sun_teeth_rear"] - st["sun_rear"]
        vw = S.view((x0, yc), sc, **Y_X)
        ch = 0.2
        for sgn in (1, -1):
            vw.polyline([(ch, sgn * rs), (zt, sgn * rs)])
            vw.polyline([(zt, sgn * rs), (zt, sgn * rt), (L, sgn * rt), (L, 0)])
            vw.polyline([(zt, sgn * rr), (L, sgn * rr)], kind="thin")
            vw.polyline([(zt - 0.8, sgn * rp), (L + 0.3, sgn * rp)], kind="center", track=False)
            vw.polyline([(0, sgn * (rs - ch)), (ch, sgn * rs)])
        vw.polyline([(0, -rs + ch), (0, rs - ch)])
        vw.polyline([(ch, -rs), (ch, rs)], kind="thin")
        vw.axis_line((0, 0, -1.5), (0, 0, L + 1.5))
        vw.title(f"QDD48-205{v}: SIDE VIEW", f"scale {sc:g}:1, for the {P.VARIANTS[v].motor.name}", y=yt)
        ytop = vw.P((rt, 0, 0))[1]
        vw.dim((rt, 0, zt), (rt, 0, L), 5.0, f"{num(L - zt)} \u00b10.1 (teeth)", axis="h")
        vw.dim((rs, 0, 0), (rt, 0, L), ytop + 13.0 - vw.P((rs, 0, 0))[1], f"{num(L)} \u00b10.05", axis="h")
        vw.dim((rt, 0, L), (-rt, 0, L), 10.0, f"{DIA}{2 * rt:.3f}", axis="v", text2="tip, per DXF")
        xs = vw.P((0, 0, 0))[0] - 10.0
        t1, t2 = fit2(P.SUN_SHANK_D, "h6")
        vw.dim((rs, 0, ch), (-rs, 0, ch), xs - vw.P((0, 0, ch))[0], t1, axis="v", text2=t2)
        S.datum_on_dim((xs, vw.P((-rs, 0, 0))[1]), "A", direction=(0, -1))
        S.leader(vw.P((rs - 0.1, 0, 0.1)), (x0 + 6.0, ytop + 20.0), f"{num(ch)} x 45\u00b0", ha="left")
        yb = vw.P((-rt, 0, 0))[1]
        S.leader(vw.P((-rt, 0, (zt + L) / 2)), (vw.P((0, 0, L))[0] + 6.0, yb - 9.0), "teeth (over 2 pins)",
                 ha="left", fcf=("runout", "0.010", ("A",), False))
    end = S.view((250.0, 152.0), 8.0, **FROM_FRONT)
    end.gear_outline(pr["sun"])
    end.circle((0, 0, 0), rp)
    end.circle((0, 0, 0), rs, kind="hidden")
    end.axis_line((0, -rt - 1, 0), (0, rt + 1, 0), ext=1.5)
    end.axis_line((-rt - 1, 0, 0), (rt + 1, 0, 0), ext=1.5)
    end.title("END VIEW (G AND T)", "scale 8:1, from the tooth end", y=110.0)
    gear_table(S, 292.0, 270.0, "sun", "QDD48-205_sun_12T.dxf")
    notes = std_notes("step/QDD48-205G_sun_rod_12t.step, step/QDD48-205T_sun_rod_12t.step", [
        f"Material {P.STEEL['name']}.",
        "Process: wire-EDM the 12-tooth profile along the full rod (DXF QDD48-205_sun_12T.dxf), then turn "
        f"the shank {DIA}{num(P.SUN_SHANK_D)} h6 holding the teeth in a collet. The shank is below the "
        "root circle, so it turns fully round. Datum A: shank axis.",
        "Teeth runout to the shank 0.010 TIR (over a pin, one revolution). First article: report "
        "over-pins and runout.",
        "Bonded into the rotor hub QDD48-206 with Loctite 638, centred by jig QDD48-901.",
    ], machined=True)
    S.finish("4:1, 8:1", "1/1", mass_g=None, material=P.STEEL["name"], finish="None",
             qty="1 (G or T)", notes=notes,
             files=["step/QDD48-205G_sun_rod_12t.step", "step/QDD48-205T_sun_rod_12t.step",
                    "gears/QDD48-205_sun_12T.dxf"])
    S.text(S.W - S.M - 180, S.M + 56 + 7.5, f"Mass: G {masses['G']:.1f} g, T {masses['T']:.1f} g", h=2.0)
    return S


# ---------------------------------------------------------------------------
# QDD48-206G / T rotor hub
# ---------------------------------------------------------------------------
@sheet("206")
def sheet_206():
    S = Sheet("QDD48-206G / -206T", "ROTOR HUB (G AND T)")
    masses = {}
    bore = P.SUN_SHANK_D + P.HUB_BOND_GAP
    yc, yt = 180.0, 112.0
    for v, xs, xf, sc, letter in (("G", 54.0, 130.0, 2.0, "A"), ("T", 236.0, 320.0, 3.0, "C")):
        p = cad.rotor_hub(v)
        masses[v] = p.mass()
        m = P.VARIANTS[v].motor
        sec = S.view((xs, yc), sc, **Y_X)
        sec.draw(p.solid, section=((0, 1, 0), 0.0), hatch_sp=1.2)
        sec.axis_line((0, 0, -P.HUB_CUP_SKIRT - 1.0 if v == "G" else -1.0), (0, 0, P.HUB_T + P.HEAD_H + 1.0))
        sec.title(f"206{v}: SECTION {letter}-{letter}", f"scale {sc:g}:1", y=yt)
        front = S.view((xf, yc), sc, **FROM_FRONT)
        front.draw(p.solid)
        front.title(f"206{v}: FROM FRONT", f"scale {sc:g}:1", y=yt)
        R = (m.bell_d / 2 + P.HUB_CUP_WALL) if v == "G" else P.HUB_DISC_D / 2
        section_arrows(S, front.P((R + 2.0, 0, 0)), front.P((-R - 2.0, 0, 0)), direction=front.uv((0, -1, 0)),
                       letter=letter)
        front.axis_line((0, -R - 1, 0), (0, R + 1, 0), ext=1.0)
        front.axis_line((-R - 1, 0, 0), (R + 1, 0, 0), ext=1.0)
        c0 = front.P((0, 0, 0))
        zt = P.HUB_T + P.HEAD_H
        xr = sec.P((0, 0, zt))[0]
        sec.dim((R, 0, 0), (-R, 0, 0), xr + 10.0 - sec.P((0, 0, 0))[0], f"{DIA}{num(2 * R)}", axis="v")
        ytop = sec.P((R, 0, 0))[1]
        if v == "G":
            xl = sec.P((0, 0, -P.HUB_CUP_SKIRT))[0] - 12.0
            sec.dim((m.bell_d / 2, 0, -1.5), (-m.bell_d / 2, 0, -1.5), xl - sec.P((0, 0, -1.5))[0],
                    f"{DIA}{m.bell_d + 0.02:.2f} +0.03/0 (MEASURE bell)", axis="v")
            sec.dim((R, 0, -P.HUB_CUP_SKIRT), (R, 0, 0), 12.0, f"{num(P.HUB_CUP_SKIRT)}", axis="h", outside=True)
            sec.dim((R, 0, 0), (R, 0, P.HUB_T), 20.0, f"{num(P.HUB_T)} \u00b10.05", axis="h", outside=True)
            S.leader(front.on_circle((0, 0, 0), 7.6, 40.0), c0 + [44.0, 50.0],
                     f"4x slot {num(m.top_hole_d)} wide, R{num(m.top_slots[0][0])}-R{num(m.top_slots[0][1])}",
                     sub=f"at 45\u00b0, for the {m.top_screw.split(' ')[0]} rotor screws (MEASURE)", ha="left")
            S.leader(front.on_circle((0, 0, 0), 15.0, 350.0), c0 + [44.0, -34.0],
                     "4x lightening window", sub="R11.5 to R18.5, 50\u00b0 wide", ha="left")
            S.datum(sec.P((R, 0, 0)) + [0.0, 5.0], "A", direction=(-1, 0), length=5.0)   # on the extension line
        else:
            sec.dim((R, 0, 0), (R, 0, P.HUB_T), 8.0, f"{num(P.HUB_T)} \u00b10.05", axis="h", outside=True)
            q = [qq for qq in pcd_points(m.top_holes[0][0], [a for _, a in m.top_holes])
                 if front.uv(qq)[0] > 0 and front.uv(qq)[1] > 0][0]
            S.leader(front.on_circle(q, m.top_hole_d / 2, 45.0), c0 + [30.0, 40.0],
                     f"4x {DIA}{num(m.top_hole_d)} THRU", sub=f"PCD {DIA}{num(2 * m.top_holes[0][0])} (basic), 45\u00b0",
                     ha="left", fcf=("position", "0.1", ("A", "B"), True))
            S.datum(sec.P((0, 0, 0)) + [0.0, -12.0], "A", direction=(-1, 0), length=6.0)
        S.leader(front.on_circle((0, 0, 0), bore / 2, 210.0), c0 + [-38.0 if v == "G" else -34.0, -48.0],
                 f"{DIA}{num(bore)} +0.02/0 THRU", ha="right", sub="Loctite 638 gap",
                 fcf=("perpendicularity", "0.02", ("A",), True))
        S.datum(front.on_circle((0, 0, 0), bore / 2, 270.0), "B", direction=(0, -1), length=4.0)
    notes = std_notes("step/QDD48-206G_rotor_hub.step, step/QDD48-206T_rotor_hub.step", [
        "Material 7075-T6 aluminium. Finish: bare.",
        "Datum A: the face that sits on the motor's rotor. Datum B: the bore axis.",
        "G: the cup centres on the GM3506 bell; MEASURE the bell OD and set the cup bore 0.02-0.05 over it.",
        f"The {DIA}4.85 bore leaves a 0.05 gap on the 4.8 h6 sun shank for Loctite 638; the sun is "
        "bonded in at assembly with the centring jig QDD48-901 in place.",
    ])
    S.finish("2:1, 3:1", "1/1", mass_g=None, material="7075-T6 aluminium", finish="Bare", qty="1 (G or T)",
             notes=notes, files=["step/QDD48-206G_rotor_hub.step", "step/QDD48-206T_rotor_hub.step"])
    S.text(S.W - S.M - 180, S.M + 56 + 7.5, f"Mass: G {masses['G']:.1f} g, T {masses['T']:.1f} g", h=2.0)
    return S


# ---------------------------------------------------------------------------
# QDD48-207G / T c1 encoder magnet holder
# ---------------------------------------------------------------------------
@sheet("207")
def sheet_207():
    S = Sheet("QDD48-207G / -207T", "C1 ENCODER MAGNET HOLDER (G AND T)")
    sc = 6.0
    for v, yc, yt in (("G", 218.0, 186.0), ("T", 124.0, 92.0)):
        p = cad.c1_magnet_holder(v)
        st = P.stack(v)
        m = P.VARIANTS[v].motor
        L = st["c1_holder_front"] - st["c1_mag_rear"]
        sec = S.view((165.0, yc), sc, **Y_X)
        sec.draw(p.solid, section=((0, 1, 0), 0.0), hatch_sp=1.2)
        sec.axis_line((0, 0, -1.0), (0, 0, L + 1.0))
        sec.title(f"QDD48-207{v}: SECTION", f"scale {sc:g}:1, mass {p.mass():.2f} g", y=yt)
        end = S.view((88.0, yc), sc, **FROM_REAR)          # magnet end (z = 0) is the left end: view on the left
        end.draw(p.solid)
        end.axis_line((0, -5, 0), (0, 5, 0), ext=1.0)
        end.axis_line((-5, 0, 0), (5, 0, 0), ext=1.0)
        end.title(f"QDD48-207{v}: MAGNET END", f"scale {sc:g}:1", y=yt)
        md, mt = P.C1_MAGNET["d"] + 0.05, P.C1_MAGNET["t"]
        bore = (P.SUN_SHANK_D + P.HUB_BOND_GAP) if m.hollow_id > 0 else (m.rear_shaft_d + 0.02)
        ft = mt + P.C1_MAGNET_HOLDER_FLOOR
        sec.dim((4.0, 0, L), (-4.0, 0, L), 10.0, f"{DIA}8", axis="v")
        sec.dim((4.0, 0, 0), (4.0, 0, L), 8.0, f"{num(L)} \u00b10.05", axis="h")
        sec.dim((4.0, 0, 0), (md / 2, 0, mt), 16.0, f"{num(mt)} +0.05/0", axis="h")
        sec.dim((4.0, 0, 0), (bore / 2, 0, ft), 24.0, f"{num(ft)}", axis="h")
        sec.dim((md / 2, 0, mt / 2), (-md / 2, 0, mt / 2), -10.0, f"{DIA}{md:.2f} +0.03/0", axis="v",
                text2="magnet pocket")
        what = f"sun shank {DIA}4.8 h6" if m.hollow_id > 0 else f"motor shaft {DIA}{num(m.rear_shaft_d)} (MEASURE)"
        xr = sec.P((0, 0, L))[0]
        S.leader(sec.P((-bore / 2, 0, (ft + L) / 2)), (xr + 22.0, sec.P((-4.0, 0, 0))[1] - 6.0),
                 f"{DIA}{bore:.2f} +0.02/0", sub=f"on the {what}; Loctite 638", ha="left")
    notes = std_notes("step/QDD48-207G_c1_encoder_magnet_holder.step, step/QDD48-207T_...step", [
        "Material 6061-T6 aluminium (must be non-magnetic). Finish: bare.",
        f"The {P.C1_MAGNET['note']} is bonded into the pocket (Loctite 638 or epoxy), "
        "magnetised across a diameter.",
        "Pocket and bore concentric within 0.02 (turn both in one set-up).",
    ])
    S.finish(f"{sc:g}:1", "1/1", mass_g=None, material="6061-T6 aluminium", finish="Bare", qty="1 (G or T)",
             notes=notes, files=["step/QDD48-207G_c1_encoder_magnet_holder.step",
                                 "step/QDD48-207T_c1_encoder_magnet_holder.step"])
    return S


# ---------------------------------------------------------------------------
# QDD48-103 lip plate
# ---------------------------------------------------------------------------
@sheet("103")
def sheet_103():
    p = cad.lip_plate("G")
    S = Sheet(p.pn, "BEARING LIP PLATE")
    sc, yc, yt = 2.5, 172.0, 98.0
    front = S.view((140.0, yc), sc, **FROM_FRONT)
    front.draw(p.solid)
    R, Ri = P.LIP_OD / 2, P.LIP_ID / 2
    front.axis_line((0, -R - 1, 0), (0, R + 1, 0), ext=1.0)
    front.axis_line((-R - 1, 0, 0), (R + 1, 0, 0), ext=1.0)
    front.circle((0, 0, 0), P.LIP_SCREW_R)
    front.title("VIEW FROM FRONT", f"scale {sc:g}:1", y=yt)
    c0 = front.P((0, 0, 0))
    S.leader(front.on_circle((0, 0, 0), R, 45.0), c0 + [50.0, 66.0], f"{DIA}{num(P.LIP_OD)}", ha="left")
    S.leader(front.on_circle((0, 0, 0), Ri, 210.0), c0 + [-62.0, -52.0], f"{DIA}{num(P.LIP_ID)} +0.1/0",
             ha="right", sub="touches the bearing outer rings only")
    q = (P.LIP_SCREW_R, 0.0, 0.0)
    S.leader(front.on_circle(q, 1.2, 60.0), c0 + [26.0, 80.0], f"4x {DIA}2.4 THRU",
             sub=f"PCD {DIA}{num(2 * P.LIP_SCREW_R)} (basic), 0\u00b0/90\u00b0; M2 x 4 ISO 7380", ha="left")
    edge = S.view((262.0, yc), sc, N=(0, -1, 0), up=(1, 0, 0))   # eye on -y: right of the front view
    edge.draw(p.solid, section=((0, -1, 0), 0.0), hatch_sp=0.8)
    edge.title("SECTION A-A", f"scale {sc:g}:1", y=yt)
    edge.dim((R, 0, 0), (R, 0, P.LIP_T), 8.0, f"{num(P.LIP_T)} (sheet)", axis="h", outside=True)
    section_arrows(S, front.P((R + 2.0, 0, 0)), front.P((-R - 2.0, 0, 0)), direction=front.uv((0, 1, 0)))
    S.leader(edge.P((R - 1.0, 0, P.LIP_T)), edge.P((R, 0, P.LIP_T)) + [16.0, -16.0], "both faces", ha="left",
             fcf=("flatness", "0.05", (), False))
    notes = std_notes("dxf/QDD48-103_lip_plate.dxf (and step/QDD48-103_bearing_lip_plate.step)", [
        f"Material {p.material}. Laser or waterjet cut from the DXF, layer CUT, 1:1 mm. Deburr both sides.",
        "General tolerance ISO 2768-m on the cut profile.",
        "Clamps the two 6706ZZ outer rings into the ring housing (they stand 0-0.07 proud).",
    ], machined=False)
    S.finish(f"{sc:g}:1", "1/1", mass_g=p.mass(), material=p.material, finish=p.finish, qty=1, notes=notes,
             files=["dxf/QDD48-103_lip_plate.dxf", "step/QDD48-103_bearing_lip_plate.step"])
    return S


# ---------------------------------------------------------------------------
# Assembly drawings (G and T): half section, balloons, parts list
# ---------------------------------------------------------------------------
def _tint(c, k=0.55):
    return tuple(1 - k * (1 - x) for x in c)


def assembly_sheet(v: str):
    var = P.VARIANTS[v]
    st = P.stack(v)
    S = Sheet(f"QDD48-{v}", f"ACTUATOR ASSEMBLY {v} ({var.motor.name.split(' gimbal')[0]})")
    parts = cad.variant_parts(v)
    sc = 2.0
    zmid = 0.5 * (st["cover_rear"] + st["output_face"])
    vw = S.view((140.0 - zmid * sc, 192.0), sc, **Y_X)
    cutter = halfspace((0, 1, 0), 0.0)
    shown = []                                  # (part, MultiPolygon in paper mm)
    from shapely import affinity
    from shapely.ops import unary_union
    for p in parts:
        solid = p.simple if p.simple is not None else p.solid
        polys = []
        for loc in p.placements:
            inst = solid.moved(loc)
            bb = inst.BoundingBox()
            if bb.ymin > 1e-6 or bb.ymax < -1e-6:
                continue
            try:
                mp = cut_faces(inst.cut(cutter), (0, 1, 0), 0.0, vw.Vx, vw.Vy)
            except Exception:
                continue
            if not mp.is_empty:
                polys.append(mp)
        if not polys:
            continue
        g = affinity.affine_transform(unary_union(polys), [sc, 0, 0, sc, *vw.origin])
        S.fill(g, _tint(p.color), z=1)
        for gg in (g.geoms if hasattr(g, "geoms") else [g]):
            rings = [np.array(gg.exterior.coords)] + [np.array(r.coords) for r in gg.interiors]
            S.lines(rings, "thin", "k", 3)
        vw._track(np.array(g.bounds).reshape(2, 2))
        shown.append((p, g))
    vw.axis_line((0, 0, st["cover_rear"] - 3.0), (0, 0, st["output_face"] + 3.0))
    vw.title("SECTION THROUGH THE AXIS (x-z PLANE)", f"scale {sc:g}:1; gears shown at their pitch diameters; "
             "+x (up) is the MA600 side", y=118.0)

    # ---- parts list (MTS, OTS, fasteners)
    rows, items = [], {}
    def add(key, pn, desc, qty, src):
        items[key] = len(rows) + 1
        rows.append((str(len(rows) + 1), pn, desc, str(qty), src))
    for p in parts:
        if p.kind == "MTS":
            mat = p.material.split(" (")[0].split(",")[0].replace(" aluminium", " Al")
            add(p.pn, p.pn, p.title, p.qty, mat.replace("stainless steel sheet", "stainless sheet"))
    for p in parts:
        if p.kind == "OTS":
            add(p.pn, "", p.title, len(p.placements), "bought")
    for f in P.FASTENERS:
        if v in f["variants"] and not f["item"].startswith(("Dowel", "Needle")):
            add(f["item"], "", f["item"].split(",")[0], f["qty"], "bought")
    widths = (7.0, 25.0, 70.0, 8.0, 39.0)
    table(S, 410.0 - sum(widths) - 1.0, 284.0, [("NO.", "PART NO.", "DESCRIPTION", "QTY", "MATERIAL / SOURCE")]
          + rows, widths, h=1.75, row_h=3.7, header=f"PARTS LIST, QDD48-{v}", bold_rows=(0,))

    # ---- balloons: above for tips in the upper half, below otherwise; order kept by x
    yc_ = vw.P((0, 0, 0))[1]
    bb = vw._bb
    tips = []
    for p, g in shown:
        big = max(g.geoms, key=lambda q: q.area) if hasattr(g, "geoms") else g
        t = np.array(big.representative_point().coords[0])
        tips.append((p, t))
    for side, sel in ((+1, [t for t in tips if t[1][1] >= yc_]), (-1, [t for t in tips if t[1][1] < yc_])):
        sel.sort(key=lambda t: t[1][0])
        n = len(sel)
        if not n:
            continue
        gap = 9.0                                   # balloons near their tips, pushed apart where needed
        xs = [t[1][0] for t in sel]
        for i in range(1, n):
            xs[i] = max(xs[i], xs[i - 1] + gap)
        over = xs[-1] - (bb[2] + 8.0)
        if over > 0:
            xs[-1] -= over
            for i in range(n - 2, -1, -1):
                xs[i] = min(xs[i], xs[i + 1] - gap)
        by = (bb[3] + 13.0) if side > 0 else (bb[1] - 13.0)
        for (p, t), bx in zip(sel, xs):
            ball = np.array([bx, by])
            d = ball - t
            d /= np.linalg.norm(d)
            S.line(t, ball - d * 3.6)
            S.ax.add_patch(Circle(t, 0.5, color="k", zorder=6))
            S.ax.add_patch(Circle(ball, 3.6, facecolor="white", edgecolor="k", lw=LW["thin"] * PT, zorder=6))
            S.text(bx, by, str(items[p.pn]), h=2.3, ha="center", va="center", z=7)

    notes = [
        "Assembly order and checks: README, section 'Assembly' (sun centring with jig QDD48-901, "
        "bearing press with sleeve QDD48-902).",
    ] + [f"{a}: {w}." for a, w in P.ADHESIVES] + [
        "Screws into aluminium: M2 0.25 N m, M2.5 0.5 N m, M3 0.9 N m (10.9: 1.2 N m). Clean threads, "
        "Loctite 243.",
        "After assembly: backdrive by hand (smooth, no tight spot over a full output turn), then calibrate "
        "the moteus-c1 (README).",
    ]
    mj = HERE.parent / "calculations" / "masses.json"
    m_total = json.loads(mj.read_text())[v]["total_g"] if mj.exists() else None
    S.finish(f"{sc:g}:1", "1/1", mass_g=m_total, material="-", finish="-", qty="1 per joint", notes=notes,
             files=[f"assembly/QDD48-{v}_assembly.glb", f"assembly/QDD48-{v}_envelope.step"])
    return S


@sheet("G")
def sheet_asm_g():
    return assembly_sheet("G")


@sheet("T")
def sheet_asm_t():
    return assembly_sheet("T")


# ---------------------------------------------------------------------------
# QDD48-901 sun centring jig, QDD48-902 bearing press sleeve
# ---------------------------------------------------------------------------
@sheet("901")
def sheet_901():
    p = cad.centring_jig()
    s = P.stack("G")
    S = Sheet(p.pn, "SUN CENTRING JIG (TOOL)")
    sc, yc = 2.4, 165.0
    sec = S.view((120.0, yc), sc, **Y_X)
    sec.draw(p.solid, section=((0, 1, 0), 0.0))
    nose_l = 5.7
    L = nose_l + P.N_OUT_BRG * P.OUT_BRG.B + 12.0
    sec.axis_line((0, 0, -2.0), (0, 0, L + 2.0))
    sec.title("SECTION A-A", f"scale {sc:g}:1", dy=10.0)
    end = S.view((290.0, yc), sc, **FROM_REAR)
    end.draw(p.solid)
    end.axis_line((0, -20, 0), (0, 20, 0), ext=1.0)
    end.axis_line((-20, 0, 0), (20, 0, 0), ext=1.0)
    end.title("VIEW FROM THE NOSE END", f"scale {sc:g}:1", dy=10.0)
    zg = nose_l + P.N_OUT_BRG * P.OUT_BRG.B / 2
    xr = sec.P((0, 0, L))[0]
    sec.dim((P.OUT_BRG.D / 2, 0, zg), (-P.OUT_BRG.D / 2, 0, zg), xr + 14.0 - sec.P((0, 0, zg))[0],
            fit(P.OUT_BRG.D, "g6"), axis="v")
    S.datum_on_dim((xr + 14.0, sec.P((-P.OUT_BRG.D / 2, 0, 0))[1]), "A", direction=(0, -1))
    xl = sec.P((0, 0, 0))[0] - 10.0
    sec.dim((P.PLATE_D / 2, 0, 2.0), (-P.PLATE_D / 2, 0, 2.0), -10.0 - sec.P((0, 0, 2.0))[0] + sec.P((0, 0, 0))[0],
            f"{DIA}{num(P.PLATE_D)} \u00b10.1", axis="v")
    top = sec.P((P.OUT_BRG.D / 2, 0, 0))[1]
    sec.dim((P.PLATE_D / 2, 0, 0), (P.OUT_BRG.D / 2, 0, nose_l), top - sec.P((P.PLATE_D / 2, 0, 0))[1] + 8.0,
            f"{num(nose_l)}", axis="h")
    sec.dim((P.OUT_BRG.D / 2, 0, nose_l), (P.OUT_BRG.D / 2, 0, nose_l + 8.0), 8.0, "8", axis="h")
    depth = s["carrier_rear"] - (s["bearing_rear"] - nose_l)
    S.leader(sec.P((P.JIG_SUN_BORE / 2, 0, depth * 0.5)), sec.P((0, 0, 0)) + [-30.0, 62.0],
             f"{fit(P.JIG_SUN_BORE, 'H7', nd=2)} {DEPTH}{num(depth)} +0.2/0", ha="right",
             sub="slides over the sun's 7.30 tip circle", fcf=("runout", "0.005", ("A",), False))
    S.leader(sec.P((15.0, 0, L)), sec.P((15.0, 0, L)) + [10.0, 18.0], f"handle {DIA}30 x 12", ha="left")
    notes = std_notes("step/QDD48-901_sun_centring_jig.step", [
        "Material 6061-T6 aluminium. Finish: bare. Qty 1 per workshop (fits G and T).",
        "The bore must run true to the 37 g6 within 0.005: turn both in one set-up.",
        "Use: fit the ring housing without bearings, push the jig into the bearing bore over the sun, "
        "tighten the motor screws, let the Loctite 638 in the rotor hub cure, then remove the jig.",
    ])
    S.finish(f"{sc:g}:1", "1/1", mass_g=p.mass(), material=p.material, finish=p.finish, qty="1 (tool)",
             notes=notes, files=["step/QDD48-901_sun_centring_jig.step", "stl/QDD48-901_sun_centring_jig.stl"])
    return S


@sheet("902")
def sheet_902():
    p = cad.press_sleeve()
    S = Sheet(p.pn, "BEARING PRESS SLEEVE (TOOL)")
    sc, yc = 2.5, 165.0
    sec = S.view((130.0, yc), sc, **Y_X)
    sec.draw(p.solid, section=((0, 1, 0), 0.0))
    sec.axis_line((0, 0, -2.0), (0, 0, 22.0))
    sec.title("SECTION A-A", f"scale {sc:g}:1", dy=10.0)
    end = S.view((280.0, yc), sc, **FROM_REAR)
    end.draw(p.solid)
    end.axis_line((0, -18, 0), (0, 18, 0), ext=1.0)
    end.axis_line((-18, 0, 0), (18, 0, 0), ext=1.0)
    end.title("END VIEW", f"scale {sc:g}:1", dy=10.0)
    xr = sec.P((0, 0, 20.0))[0]
    sec.dim((16.0, 0, 10.0), (-16.0, 0, 10.0), xr + 12.0 - sec.P((0, 0, 10.0))[0], f"{DIA}32 \u00b10.1", axis="v")
    sec.dim((15.2, 0, 10.0), (-15.2, 0, 10.0), -sec.P((0, 0, 10.0))[0] + sec.P((0, 0, 0))[0] - 10.0,
            f"{DIA}30.4 +0.1/0", axis="v")
    sec.dim((16.0, 0, 0), (16.0, 0, 20.0), 8.0, "20", axis="h")
    S.leader(sec.P((-15.6, 0, 0)), sec.P((-15.6, 0, 0)) + [-8.0, -18.0], "pressing end", ha="right",
             fcf=("perpendicularity", "0.02", ("A",), False))
    S.datum(sec.P((15.6, 0, 20.0)), "A", direction=(1, 0), length=5.0)
    notes = std_notes("step/QDD48-902_bearing_press_sleeve.step", [
        "Material 6061-T6 aluminium (or print in PA12, MJF/SLS). Finish: bare. Qty 1 per workshop.",
        "Presses the 6706ZZ inner rings onto the 30 k5 carrier seat; it must not touch the shields or "
        "outer rings (30.4-32 bears on the 30-32.2 inner ring face only).",
    ])
    S.finish(f"{sc:g}:1", "1/1", mass_g=p.mass(), material=p.material, finish=p.finish, qty="1 (tool)",
             notes=notes, files=["step/QDD48-902_bearing_press_sleeve.step", "stl/QDD48-902_bearing_press_sleeve.stl"])
    return S


# ---------------------------------------------------------------------------
# Driver
# ---------------------------------------------------------------------------
def run(which=None, png=False, preview_dir=None):
    OUT.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    order = lambda k: (0 if k in ("G", "T") else 1, k)          # noqa: E731  assemblies first, then by number
    keys = sorted((k for k in SHEETS if which is None or k in which), key=order)
    set_path = OUT / f"QDD48_drawing_set_rev{P.REVISION}.pdf"
    meta = {"CreationDate": None}          # reproducible files: a sheet only changes when its drawing does
    pdf = PdfPages(set_path, metadata=meta) if which is None else None
    for k in keys:
        res = SHEETS[k]()
        pages = res if isinstance(res, list) else [res]
        t = pages[0].title.lower().split(" (")[0] if len(pages) > 1 else pages[0].title.lower()
        name = f"QDD48-{k}_{t.replace(' ', '_').replace('(', '').replace(')', '').replace('/', '_')}"
        name = "".join(ch for ch in name if ch.isalnum() or ch in "_-.")
        with PdfPages(OUT / f"{name}.pdf", metadata=meta) as part_pdf:
            for i, S in enumerate(pages):
                stem = name if len(pages) == 1 else f"{name}_sheet{i + 1}"
                pv = None
                if png:
                    pv = PNG / f"{stem}.png"
                elif preview_dir is not None:
                    pv = Path(preview_dir) / f"{stem}.png"
                S.save_to([part_pdf, pdf], pv)
        print(f"  {name}.pdf  ({len(pages)} sheet{'s' if len(pages) > 1 else ''}, {time.time() - t0:.0f} s)")
    if pdf is not None:
        pdf.close()
        print(f"  {set_path.name}")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    prev = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--preview=")), None)
    run(args or None, png="--png" in sys.argv, preview_dir=prev)
