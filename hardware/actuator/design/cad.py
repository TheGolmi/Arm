"""QDD48 actuator CAD (CadQuery): every made-to-spec part, the assembly and its checks.

Run:  python cad.py          (both variants)
      python cad.py G        (one variant)

Writes
  ../manufacturing/step/        one STEP per part, in the part's own coordinates (the ring
                                housing as the blank that goes to EDM; teeth from the DXF)
  ../manufacturing/stl/         3D-printed parts and jigs; stl/prototype/ has every other part
                                for a resin-printed fit check
  ../manufacturing/dxf/         laser-cut lip plate
  ../manufacturing/assembly/    GLB (full detail, for viewing) and an envelope STEP (gears as
                                pitch cylinders, for placing the actuator in the arm's CAD)
  ../calculations/masses.json   part and actuator masses (read by calc.py)
  ../calculations/cad_check.json  interference check results
  ../images/section_G.png, section_T.png

Coordinates: see params.py. Each part is built in its own coordinates (origin on
its axis, z = 0 on a datum face named in PARTS) and placed in the assembly by a
z offset (and, for the planets, a position on the carrier).
"""
from __future__ import annotations

import json
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import cadquery as cq
import numpy as np

import gears
import params as P

HERE = Path(__file__).resolve().parent
MFG = HERE.parent / "manufacturing"
CALC = HERE.parent / "calculations"
IMG = HERE.parent / "images"
V = cq.Vector


# ---------------------------------------------------------------------------
# Small helpers
# ---------------------------------------------------------------------------
def cyl(d, h, z0=0.0, x=0.0, y=0.0):
    return cq.Solid.makeCylinder(d / 2, h, V(x, y, z0), V(0, 0, 1))


def cyl_dir(d, h, p, direction):
    return cq.Solid.makeCylinder(d / 2, h, V(*p), V(*direction))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def tube(od, id_, z0, z1):
    return cyl(od, z1 - z0, z0).cut(cyl(id_, z1 - z0 + 0.2, z0 - 0.1))


def rsquare(size, r, z0, z1):
    return (cq.Workplane("XY").workplane(offset=z0).rect(size, size).extrude(z1 - z0)
            .edges("|Z").fillet(r).val())


def csk(d_head, z_top, x=0.0, y=0.0, angle=90.0):
    """Countersink cone, base d_head on the face z_top, pointing down (-z)."""
    h = d_head / 2 / math.tan(math.radians(angle / 2))
    return cq.Solid.makeCone(0.0, d_head / 2, h, V(x, y, z_top - h), V(0, 0, 1))


def csk_up(d_head, z_bottom, x=0.0, y=0.0, angle=90.0):
    """Countersink cone, base d_head on the face z_bottom, pointing up (+z)."""
    h = d_head / 2 / math.tan(math.radians(angle / 2))
    return cq.Solid.makeCone(d_head / 2, 0.0, h, V(x, y, z_bottom), V(0, 0, 1))


def polar(r, a_deg):
    a = math.radians(a_deg)
    return r * math.cos(a), r * math.sin(a)


def sector(r0, r1, a0, a1, z0, z1):
    """Annular sector prism (curved slot)."""
    am = 0.5 * (a0 + a1)
    wp = (cq.Workplane("XY").workplane(offset=z0)
          .moveTo(*polar(r0, a0)).lineTo(*polar(r1, a0))
          .threePointArc(polar(r1, am), polar(r1, a1))
          .lineTo(*polar(r0, a1))
          .threePointArc(polar(r0, am), polar(r0, a0)).close()
          .extrude(z1 - z0))
    return wp.val()


def radial_slot(r0, r1, a_deg, w, z0, z1):
    """Straight slot of width w with round ends, centres from radius r0 to r1."""
    cx, cy = polar(0.5 * (r0 + r1), a_deg)
    return (cq.Workplane("XY").workplane(offset=z0).center(cx, cy)
            .slot2D(r1 - r0 + w, w, a_deg).extrude(z1 - z0).val())


def fuse_all(shapes):
    out = shapes[0]
    for s in shapes[1:]:
        out = out.fuse(s)
    return out.clean()


def cut_all(body, shapes):
    for s in shapes:
        body = body.cut(s)
    return body


CORNERS = [(sx * P.CORNER_SCREW_XY, sy * P.CORNER_SCREW_XY) for sx in (1, -1) for sy in (1, -1)]
C1_HOLES = [(sx * P.C1["hole_half"], sy * P.C1["hole_half"]) for sx in (1, -1) for sy in (1, -1)]
TAP = {"M2": 1.6, "M2.5": 2.05, "M3": 2.5}          # tap drill diameters
CLEAR = {"M2": 2.4, "M2.5": 2.7, "M3": 3.3}          # clearance holes (medium)


# ---------------------------------------------------------------------------
# Gear teeth: closed profile from the verified half-space curve (gears.py)
# ---------------------------------------------------------------------------
_PROFILES = None


def profiles():
    global _PROFILES
    if _PROFILES is None:
        _PROFILES = gears.load_profiles()
    return _PROFILES


def profile_face(kind: str, rot0: float = 0.0, n_pts: int = 36) -> cq.Face:
    """Face bounded by the tooth profile of 'sun', 'planet' or 'ring' (the hole, for
    the ring). Flanks are splines through n_pts points of the generated curve, the
    tip lands are arcs; the space at angle 0 of the generated profile is turned
    by rot0."""
    pr = profiles()
    half = pr[kind + "_half"]
    r_tip, _, z = pr[kind + "_tip"]
    z = int(z)
    d = np.hypot(*np.diff(half, axis=0).T)
    s = np.concatenate(([0.0], np.cumsum(d)))
    t = np.linspace(0.0, s[-1], n_pts)
    up = np.column_stack((np.interp(t, s, half[:, 0]), np.interp(t, s, half[:, 1])))
    t_tip = half[-1] - half[-4]
    t_tip = t_tip / np.linalg.norm(t_tip)
    dn = (up * np.array([1, -1]))[::-1]
    tu0, tu1 = np.array([0.0, 1.0]), t_tip
    td0, td1 = -(tu1 * np.array([1, -1])), -(tu0 * np.array([1, -1]))
    pitch = 2 * math.pi / z

    def r(vec, ang):
        return gears.rot(vec[None, :], ang)[0]

    edges = []
    for i in range(z):
        a = rot0 + i * pitch
        U = gears.rot(up, a)
        D = gears.rot(dn, a + pitch)
        edges.append(cq.Edge.makeSpline([V(*p) for p in U], tangents=[V(*r(tu0, a)), V(*r(tu1, a))]))
        a0 = math.atan2(U[-1, 1], U[-1, 0])
        a1 = math.atan2(D[0, 1], D[0, 0])
        while a1 < a0:
            a1 += 2 * math.pi
        am = 0.5 * (a0 + a1)
        edges.append(cq.Edge.makeThreePointArc(V(*U[-1]), V(r_tip * math.cos(am), r_tip * math.sin(am)),
                                               V(*D[0])))
        edges.append(cq.Edge.makeSpline([V(*p) for p in D],
                                        tangents=[V(*r(td0, a + pitch)), V(*r(td1, a + pitch))]))
    return cq.Face.makeFromWires(cq.Wire.assembleEdges(edges))


def gear_prism(kind, z0, z1, rot0=0.0):
    f = profile_face(kind, rot0)
    return cq.Solid.extrudeLinear(f, V(0, 0, z1 - z0)).translate(V(0, 0, z0))


# Mesh phase used in the assembly (same as gears.mesh_check): sun tooth at angle 0,
# planet 0 at +x with a space facing the sun, ring tooth at angle 0.
SUN_ROT = math.pi / P.Z_SUN
RING_ROT = math.pi / P.Z_RING


# ---------------------------------------------------------------------------
# Part records
# ---------------------------------------------------------------------------
@dataclass
class Part:
    pn: str
    title: str
    material: str
    finish: str
    process: str
    qty: int
    solid: cq.Shape                      # in part coordinates
    placements: list                     # cq.Location per instance (assembly coordinates)
    density: float = 0.0                 # g/mm^3 (0 = use mass)
    mass_each: float = 0.0               # g, for bought parts
    kind: str = "MTS"                    # MTS (made to spec) / OTS (off the shelf)
    color: tuple = (0.6, 0.6, 0.62)
    datum: str = ""
    exports: tuple = ("step",)
    notes: str = ""
    step_solid: cq.Shape | None = None   # what goes to the shop if not the finished part (ring blank)
    simple: cq.Shape | None = None       # teeth replaced by pitch cylinders (envelope assembly)
    files: list = field(default_factory=list)

    def mass(self):
        return self.mass_each if self.density == 0 else self.solid.Volume() * self.density

    def instances(self):
        return [self.solid.moved(loc) for loc in self.placements]


AL6061 = P.AL6061["rho"]
AL7075 = P.AL7075["rho"]
STEEL = P.STEEL["rho"]
SS = 7.9e-3
PRINT = 1.27e-3 * 0.75          # PETG/ASA, printed with 4 walls and 40 % infill (approx.)
NDFEB = 7.5e-3

C_HOUSING = (0.23, 0.24, 0.27)
C_RING = (0.78, 0.76, 0.70)
C_ALU = (0.80, 0.81, 0.83)
C_STEEL = (0.62, 0.64, 0.67)
C_PRINT = (0.95, 0.55, 0.15)
C_PCB = (0.10, 0.45, 0.25)
C_MAG = (0.35, 0.35, 0.40)
C_MOTOR = (0.12, 0.12, 0.12)
C_BRG = (0.70, 0.72, 0.75)


def z_loc(z, x=0.0, y=0.0, ang_deg=0.0):
    return cq.Location(V(x, y, z), V(0, 0, 1), ang_deg)


# ---------------------------------------------------------------------------
# Made-to-spec parts
# ---------------------------------------------------------------------------
def main_housing(v: str) -> Part:
    """QDD48-101: square tube with the motor bulkhead and the electronics bay."""
    s = P.stack(v)
    m = P.VARIANTS[v].motor
    zr, zf = s["housing_rear"], s["main_housing_front"]
    zb0, zb1 = s["bulkhead_rear"], s["bulkhead_front"]
    z_sq = s["window_rear"] - 2.0 - P.FRONT_SQUARE_LEAD     # square again before the cap seat
    body = fuse_all([rsquare(P.HOUSING_SQ, P.HOUSING_CORNER_R, zr, zb1 + 0.01),
                     cyl(P.MID_ROUND_D, z_sq - zb1 + 0.02, zb1 - 0.01),
                     rsquare(P.HOUSING_SQ, P.HOUSING_CORNER_R, z_sq, zf),
                     tube(P.REGISTER_OD, P.REGISTER_ID, zf - 0.01, zf + P.REGISTER_H)])
    body = body.cut(cyl(P.MOTOR_BORE_D, zf + P.REGISTER_H + 1.0, zb1))
    # electronics bay: square pocket, leaving four corner bosses for the moteus-c1
    pocket = rsquare(P.BAY_POCKET, P.BAY_POCKET_R, zr - 1.0, zb0)
    h_boss = zb0 - s["c1_pcb_front"]
    for (x, y) in C1_HOLES:
        sx, sy = math.copysign(1, x), math.copysign(1, y)
        boss = cyl(P.C1_STANDOFF_D, h_boss, s["c1_pcb_front"], x, y).fuse(
            box(min(x, sx * 21), max(x, sx * 21), min(y, sy * 21), max(y, sy * 21), s["c1_pcb_front"], zb0))
        pocket = pocket.cut(boss)
    body = body.cut(pocket)
    holes = [cyl(TAP["M2.5"], 5.0, s["c1_pcb_front"] - 0.01, x, y) for (x, y) in C1_HOLES]
    # bulkhead: centre hole, motor screws, motor-lead slot
    holes.append(cyl(m.bulkhead_centre_d, P.BULKHEAD_T + 0.2, zb0 - 0.1))
    holes += [radial_slot(r0, r1, a, m.base_hole_d, zb0 - 0.1, zb1 + 0.1) for (r0, r1, a) in m.base_slots]
    holes += [cyl(m.base_hole_d, P.BULKHEAD_T + 0.2, zb0 - 0.1, *polar(r, a)) for (r, a) in m.base_holes]
    holes.append(sector(*P.MOTOR_WIRE_SLOT, zb0 - 0.1, zb1 + 0.1))
    # cable windows in all four walls of the bay (open to the rear face; the cover closes them)
    holes.append(box(-P.BAY_WINDOW_W / 2, P.BAY_WINDOW_W / 2, -30, 30, zr - 1.0, s["c1_pcb_rear"]))
    holes.append(box(-30, 30, -P.BAY_WINDOW_W / 2, P.BAY_WINDOW_W / 2, zr - 1.0, s["c1_pcb_rear"]))
    # rear cover screws, ring-housing corner screws
    holes += [cyl(TAP["M2"], 5.0, zr - 0.01, sx * P.COVER_SCREW_XY, sy * P.COVER_SCREW_XY)
              for sx in (1, -1) for sy in (1, -1)]
    holes += [cyl(TAP["M2.5"], P.CORNER_TAP_DEPTH + 0.01, zf - P.CORNER_TAP_DEPTH, x, y) for (x, y) in CORNERS]
    # MA600 window in the +x wall and the cap screws
    holes.append(box(15.0, 30.0, -P.MA600_WINDOW_W / 2, P.MA600_WINDOW_W / 2, s["window_rear"], s["window_front"]))
    zc = 0.5 * (s["window_rear"] + s["window_front"])
    holes += [cyl_dir(TAP["M2.5"], 5.0, (P.HOUSING_SQ / 2 + 0.01, sy * P.MA600_CAP_SCREW_Y, zc), (-1, 0, 0))
              for sy in (1, -1)]
    # mounting holes, 2x M3 on the -x, +y and -y faces
    zm = zf - P.SIDE_MOUNT_BEHIND_FRONT
    e = P.HOUSING_SQ / 2 + 0.01
    for t in (1, -1):
        holes.append(cyl_dir(TAP["M3"], P.SIDE_MOUNT_DEPTH, (-e, t * P.SIDE_MOUNT_Y, zm), (1, 0, 0)))
        holes.append(cyl_dir(TAP["M3"], P.SIDE_MOUNT_DEPTH, (t * P.SIDE_MOUNT_Y, e, zm), (0, -1, 0)))
        holes.append(cyl_dir(TAP["M3"], P.SIDE_MOUNT_DEPTH, (t * P.SIDE_MOUNT_Y, -e, zm), (0, 1, 0)))
    body = cut_all(body, holes).clean()
    return Part(f"QDD48-101{v}", f"Main housing ({v})", "6061-T6 aluminium",
                "Type II anodize, black; mask the register spigot (46 g6)",
                "CNC milling, 3+ set-ups", 1, body, [z_loc(0.0)], density=AL6061, color=C_HOUSING,
                datum="z = 0 on the motor mounting face (front face of the bulkhead)",
                notes=f"Bay standoffs {h_boss:.1f} mm tall.")


def ring_housing(v: str = "G") -> Part:
    """QDD48-102: internal ring gear + seat for the two output bearings, one part."""
    s = P.stack("G")
    L = s["ring_housing_len"]
    t_len = s["bearing_rear"] - s["ring_housing_rear"]
    outer = fuse_all([rsquare(P.HOUSING_SQ, P.HOUSING_CORNER_R, 0.0, t_len),
                      cyl(P.NOSE_D, L - t_len + 0.01, t_len - 0.01)])
    common = [cyl(P.OUT_BRG.D, L - t_len + 0.1, t_len)]
    body = outer.cut(gear_prism("ring", -0.1, L + 0.1, RING_ROT))
    blank = outer.cut(cyl(P.RING_TIP_D - 0.4, L + 0.2, -0.1))         # pre-bore for the EDM wire
    simple = outer.cut(cyl(P.MODULE * P.Z_RING, L + 0.2, -0.1))                 # pitch circle
    body = body.cut(common[0])
    groove = tube(P.REGISTER_OD, P.REGISTER_GROOVE_ID, -0.1, P.REGISTER_H + 0.1)
    holes = [groove]                           # the groove goes into the STEP blank and the simple model too
    for (x, y) in CORNERS:                     # countersunk from the flange's front face
        holes.append(cyl(CLEAR["M2.5"], t_len + 0.2, -0.1, x, y))
        holes.append(csk(5.0, t_len + 0.001, x, y))
    holes += [cyl(TAP["M2"], 4.0, L - 4.0 + 0.01, *polar(P.LIP_SCREW_R, a)) for a in (0, 90, 180, 270)]
    zm = t_len / 2
    e = P.HOUSING_SQ / 2 + 0.01
    for t in (1, -1):
        holes.append(cyl_dir(TAP["M3"], P.SIDE_MOUNT_DEPTH, (e, t * P.SIDE_MOUNT_Y, zm), (-1, 0, 0)))
        holes.append(cyl_dir(TAP["M3"], P.SIDE_MOUNT_DEPTH, (-e, t * P.SIDE_MOUNT_Y, zm), (1, 0, 0)))
        holes.append(cyl_dir(TAP["M3"], P.SIDE_MOUNT_DEPTH, (t * P.SIDE_MOUNT_Y, e, zm), (0, -1, 0)))
        holes.append(cyl_dir(TAP["M3"], P.SIDE_MOUNT_DEPTH, (t * P.SIDE_MOUNT_Y, -e, zm), (0, 1, 0)))
    body = cut_all(body, holes).clean()
    blank = cut_all(blank.cut(common[0]), holes).clean()
    simple = cut_all(simple.cut(common[0]), holes).clean()
    return Part("QDD48-102", "Ring housing (ring gear 72T + bearing seat)", "7075-T6 aluminium",
                "Chemical film (MIL-DTL-5541 Type II) or bare. Do not anodize.",
                "CNC milling/turning, then wire-EDM teeth (QDD48-102_ring_72T_internal.dxf)", 1, body,
                [z_loc(P.stack(v)["ring_housing_rear"])], density=AL7075, color=C_RING,
                datum="z = 0 on the rear face (the face with the register groove)",
                step_solid=blank, simple=simple,
                notes="STEP = blank as it leaves the CNC shop (centre pre-bored for the EDM wire); "
                      "teeth from the DXF.")


def lip_plate(v: str = "G") -> Part:
    """QDD48-103: thin stainless plate that holds the output bearings in."""
    body = tube(P.LIP_OD, P.LIP_ID, 0.0, P.LIP_T)
    body = cut_all(body, [cyl(CLEAR["M2"], P.LIP_T + 0.2, -0.1, *polar(P.LIP_SCREW_R, a))
                          for a in (0, 90, 180, 270)])
    s = P.stack("G")
    return Part("QDD48-103", "Bearing lip plate", "304 stainless steel sheet, 1.0 mm", "Deburr",
                "Laser or waterjet cut (QDD48-103_lip_plate.dxf)", 1, body,
                [z_loc(P.stack(v)["ring_housing_front"])], density=SS, color=C_STEEL,
                datum="z = 0 on the face against the ring housing", exports=("step", "dxf"))


def rear_cover(v: str) -> Part:
    """QDD48-104: printed rear cover of the electronics bay."""
    s = P.stack(v)
    body = rsquare(P.HOUSING_SQ, P.HOUSING_CORNER_R, 0.0, P.REAR_COVER_T)
    for sx in (1, -1):
        for sy in (1, -1):
            x, y = sx * P.COVER_SCREW_XY, sy * P.COVER_SCREW_XY
            body = body.cut(cyl(CLEAR["M2"], P.REAR_COVER_T + 0.2, -0.1, x, y))
            body = body.cut(csk_up(4.0, -1e-3, x, y))
    body = body.clean()
    return Part(f"QDD48-104", "Rear cover", "PETG or ASA (or PA12, MJF/SLS)", "As printed",
                "3D print, flat side down, 4 walls, 40 % infill", 1, body, [z_loc(s["cover_rear"])],
                density=PRINT, color=C_PRINT, datum="z = 0 on the outer (rear) face",
                exports=("step", "stl"))


def ma600_cap(v: str) -> Part:
    """QDD48-105: printed cap over the +x window; carries the MA600 board on a shelf."""
    s = P.stack(v)
    x0 = P.HOUSING_SQ / 2
    D = P.MA600_CAP_DEPTH
    zr, zf = s["window_rear"] - 2.0, s["main_housing_front"] - 0.2
    yw = P.MA600_WINDOW_W / 2
    body = (cq.Workplane("XY").box(D, 2 * (yw + 6.5), zf - zr, centered=False)
            .translate((x0, -(yw + 6.5), zr)).edges("|X").fillet(1.0).val())
    body = body.cut(box(x0 - 0.1, x0 + D - 1.5, -yw, yw, s["window_rear"], s["window_front"]))
    body = body.cut(box(x0 - 0.1, x0 + D - 1.5, -4.0, 4.0, zr - 0.1, s["window_rear"] + 0.1))  # cable exit
    b = P.MA600_BOARD
    shelf_z0 = s["ma600_board_front"]
    shelf = box(P.MA600_SHELF_R_MIN, x0 + D - 1.0, -(yw - 0.4), yw - 0.4, shelf_z0, shelf_z0 + P.MA600_SHELF_T)
    body = body.fuse(shelf).clean()
    x_holes = P.RING_MAGNET["OD"] / 2 + P.MA600_GAP + b["W"] / 2
    zc = 0.5 * (s["window_rear"] + s["window_front"])
    holes = [cyl(1.7, P.MA600_SHELF_T + 0.2, shelf_z0 - 0.1, x_holes, sy * b["hole_pitch"] / 2) for sy in (1, -1)]
    for sy in (1, -1):
        holes.append(cyl_dir(CLEAR["M2.5"], D + 0.2, (x0 - 0.1, sy * P.MA600_CAP_SCREW_Y, zc), (1, 0, 0)))
        holes.append(cyl_dir(4.6, 1.2, (x0 + D - 1.0, sy * P.MA600_CAP_SCREW_Y, zc), (1, 0, 0)))
    body = cut_all(body, holes).clean()
    return Part(f"QDD48-105{v}", f"MA600 encoder cap ({v})", "PETG or ASA (or PA12, MJF/SLS)", "As printed",
                "3D print, outer face down, supports under the shelf", 1, body, [z_loc(0.0)],
                density=PRINT, color=C_PRINT, datum="assembly coordinates (z = 0 on the motor face)",
                exports=("step", "stl"),
                notes="MA600 board fixed to the shelf with 2x M2 x 3 from the chip side.")


def carrier_shaft(v: str = "G") -> Part:
    """QDD48-201: output shaft of the planet carrier; carries the bearings and the pins."""
    s = P.stack("G")
    L = s["carrier_front"] - s["carrier_rear"]
    body = cyl(P.CARRIER_SHOULDER_D, P.CARRIER_SHOULDER_L, 0.0).fuse(
        cyl(P.CARRIER_SHAFT_D, L - P.CARRIER_SHOULDER_L, P.CARRIER_SHOULDER_L))
    pins = [polar(P.CENTER_DIST, 360.0 * i / P.N_PLANETS) for i in range(P.N_PLANETS)]
    body = fuse_all([body] + [cyl(P.PLANET_BOSS_D, P.PLANET_BOSS_H + 0.01, -P.PLANET_BOSS_H, x, y)
                              for x, y in pins])
    holes = [cyl(P.PIN_D, P.PLANET_BOSS_H + P.PIN_DEPTH_CARRIER + 1.0, -P.PLANET_BOSS_H - 0.01, x, y)
             for x, y in pins]
    holes.append(cyl(P.OUTPUT_PILOT_D, P.OUTPUT_PILOT_H + 0.11, L - P.OUTPUT_PILOT_H - 0.1))
    holes += [cyl(TAP["M2.5"], 6.5, L - 6.5 + 0.01, *polar(P.OUTPUT_SCREW_PCD / 2, a)) for a in (45, 135, 225, 315)]
    dd, dr, da = P.OUTPUT_DOWEL
    holes.append(cyl(dd, 4.0 + 0.01, L - 4.0, *polar(dr, da)))
    body = cut_all(body, holes).clean()
    return Part("QDD48-201", "Carrier shaft", "7075-T6 aluminium",
                "Chemical film or bare (no anodize on the 30 k5 bearing seat)", "CNC turning + milling",
                1, body, [z_loc(P.stack(v)["carrier_rear"])], density=AL7075, color=C_ALU,
                datum="z = 0 on the rear face (planet side, under the bosses)")


def rear_plate(v: str = "G") -> Part:
    """QDD48-202: rear plate of the carrier; supports the pins and carries the ring magnet."""
    s = P.stack("G")
    T = P.REAR_PLATE_T
    c = P.REAR_PLATE_CHAMFER
    body = (cq.Workplane("XY").circle(P.PLATE_D / 2).extrude(T).faces("<Z").edges().chamfer(c).val())
    body = body.fuse(cyl(P.RING_MAGNET["ID"], P.MAGNET_SPIGOT_H + 0.01, -P.MAGNET_SPIGOT_H))
    pins = [polar(P.CENTER_DIST, 360.0 * i / P.N_PLANETS) for i in range(P.N_PLANETS)]
    body = fuse_all([body] + [cyl(P.PLANET_BOSS_D, P.PLANET_BOSS_H + 0.01, T - 0.01, x, y) for x, y in pins])
    holes = [cyl(P.SUN_CLEAR_BORE, T + P.MAGNET_SPIGOT_H + 1.0, -P.MAGNET_SPIGOT_H - 0.5)]
    holes += [cyl(P.PIN_D, T + P.PLANET_BOSS_H + P.MAGNET_SPIGOT_H + 0.4, -P.MAGNET_SPIGOT_H - 0.2, x, y)
              for x, y in pins]
    body = cut_all(body, holes).clean()
    return Part("QDD48-202", "Carrier rear plate", "7075-T6 aluminium (must be non-magnetic)",
                "Chemical film or bare", "CNC turning + drilling", 1, body, [z_loc(P.stack(v)["rear_plate_rear"])],
                density=AL7075, color=C_ALU, datum="z = 0 on the rear face (magnet side, under the spigot)")


OUTPUT_PILOT_LEN = P.OUTPUT_PILOT_H - 0.2     # pilot never bottoms in the 1.5 deep recess


def output_plate(v: str = "G") -> Part:
    """QDD48-203: the output flange your link bolts to."""
    s = P.stack("G")
    boss_h = s["output_plate_rear"] - s["carrier_front"]
    T = P.OUTPUT_PLATE_T
    body = fuse_all([cyl(P.OUTPUT_PLATE_D, T, 0.0),
                     cyl(P.OUTPUT_BOSS_D, boss_h + 0.01, -boss_h),
                     cyl(P.OUTPUT_PILOT_D, OUTPUT_PILOT_LEN + 0.01, -boss_h - OUTPUT_PILOT_LEN)])
    holes = []
    for a in (45, 135, 225, 315):
        x, y = polar(P.OUTPUT_SCREW_PCD / 2, a)
        holes.append(cyl(CLEAR["M2.5"], T + boss_h + 0.2, -boss_h - 0.1, x, y))
        holes.append(csk(5.0, T + 0.001, x, y))
    dd, dr, da = P.OUTPUT_DOWEL
    holes.append(cyl(dd, T + boss_h + 0.2, -boss_h - 0.1, *polar(dr, da)))
    holes += [cyl(TAP["M3"], T + 0.2, -0.1, *polar(P.USER_SCREW_PCD / 2, a)) for a in (0, 90, 180, 270)]
    holes.append(cyl(P.USER_PILOT_D, 2.0 + 0.01, T - 2.0))
    body = cut_all(body, holes).clean()
    return Part("QDD48-203", "Output plate", "7075-T6 aluminium",
                "Clear chemical film (MIL-DTL-5541 Type II) or bare", "CNC turning + drilling", 1, body,
                [z_loc(P.stack(v)["output_plate_rear"])], density=AL7075, color=C_HOUSING,
                datum="z = 0 on the rear face of the flange (the boss and pilot are at z < 0)")


def planet(v: str = "G") -> Part:
    """QDD48-204: planet gear, 30 teeth, two MR84ZZ inside."""
    s = P.stack("G")
    body = gear_prism("planet", 0.0, P.FACE_WIDTH).cut(cyl(P.PLANET_BORE, P.FACE_WIDTH + 0.2, -0.1)).clean()
    locs = []
    for i in range(P.N_PLANETS):
        psi = 360.0 * i / P.N_PLANETS
        x, y = polar(P.CENTER_DIST, psi)
        locs.append(z_loc(P.stack(v)["planet_rear"], x, y, psi))
    simple = tube(P.MODULE * P.Z_PLANET, P.PLANET_BORE, 0.0, P.FACE_WIDTH)
    return Part("QDD48-204", "Planet gear 30T", P.STEEL["name"], "None",
                "Wire EDM, teeth and bore in one set-up (QDD48-204_planet_30T.dxf)", 3, body, locs,
                density=STEEL, color=C_STEEL, datum="z = 0 on one face; symmetric", simple=simple)


def sun_rod(v: str) -> Part:
    """QDD48-205: sun gear on a rod that is bonded into the rotor hub."""
    s = P.stack(v)
    L = s["sun_front"] - s["sun_rear"]
    zt = s["sun_teeth_rear"] - s["sun_rear"]
    body = gear_prism("sun", zt, L, SUN_ROT).fuse(cyl(P.SUN_SHANK_D, zt + 0.01, 0.0)).clean()
    body = (cq.Workplane("XY").add(body).faces("<Z").edges().chamfer(0.2).val())
    simple = cyl(P.MODULE * P.Z_SUN, L - zt, zt).fuse(cyl(P.SUN_SHANK_D, zt + 0.01, 0.0))
    return Part(f"QDD48-205{v}", f"Sun rod 12T ({v})", P.STEEL["name"], "None",
                "Wire-EDM the teeth along the full rod, then turn the shank (QDD48-205_sun_12T.dxf)",
                1, body, [z_loc(s["sun_rear"])], density=STEEL, color=C_STEEL,
                datum="z = 0 on the rear end of the rod", simple=simple)


def rotor_hub(v: str) -> Part:
    """QDD48-206: couples the motor's rotor to the sun rod."""
    s = P.stack(v)
    m = P.VARIANTS[v].motor
    bore = P.SUN_SHANK_D + P.HUB_BOND_GAP
    if P.VARIANTS[v].hub_style == "cup":
        od = m.bell_d + 2 * P.HUB_CUP_WALL
        body = fuse_all([cyl(od, P.HUB_T, 0.0),
                         tube(od, m.bell_d + 0.02, -P.HUB_CUP_SKIRT, 0.01),
                         cyl(P.HUB_BOSS_D, P.HEAD_H + 0.01, P.HUB_T - 0.01)])
        holes = [radial_slot(r0, r1, a, m.top_hole_d, -0.1, P.HUB_T + 0.1) for (r0, r1, a) in m.top_slots]
        # lightening windows between the slots
        holes += [sector(11.5, m.bell_d / 2 - 1.5, a - 25, a + 25, -0.1, P.HUB_T + 0.1) for a in (0, 90, 180, 270)]
    else:
        body = fuse_all([cyl(P.HUB_DISC_D, P.HUB_T, 0.0),
                         cyl(P.HUB_BOSS_D, P.HEAD_H + 0.01, P.HUB_T - 0.01)])
        holes = [cyl(m.top_hole_d, P.HUB_T + 0.2, -0.1, *polar(r, a)) for (r, a) in m.top_holes]
    holes.append(cyl(bore, 20.0, -5.0))
    body = cut_all(body, holes).clean()
    return Part(f"QDD48-206{v}", f"Rotor hub ({v})", "7075-T6 aluminium", "Bare",
                "CNC turning + milling", 1, body, [z_loc(s["motor_top"])], density=AL7075, color=C_ALU,
                datum="z = 0 on the face that sits on the motor's rotor",
                notes="Sun rod bonded in with Loctite 638.")


def c1_magnet_holder(v: str) -> Part:
    """QDD48-207: holds the moteus-c1's encoder magnet on the motor axis."""
    s = P.stack(v)
    m = P.VARIANTS[v].motor
    L = s["c1_holder_front"] - s["c1_mag_rear"]
    body = cyl(8.0, L, 0.0)
    body = body.cut(cyl(P.C1_MAGNET["d"] + 0.05, P.C1_MAGNET["t"] + 0.01, -0.01))
    bore = (P.SUN_SHANK_D + P.HUB_BOND_GAP) if m.hollow_id > 0 else (m.rear_shaft_d + 0.02)
    floor_top = P.C1_MAGNET["t"] + P.C1_MAGNET_HOLDER_FLOOR
    body = body.cut(cyl(bore, L - floor_top + 0.01, floor_top)).clean()
    return Part(f"QDD48-207{v}", f"c1 encoder magnet holder ({v})", "6061-T6 aluminium (non-magnetic)",
                "Bare", "CNC turning", 1, body, [z_loc(s["c1_mag_rear"])], density=AL6061, color=C_ALU,
                datum="z = 0 on the magnet end",
                notes="On the sun rod's tail (G) or the motor's rear shaft (T); Loctite 638.")


def centring_jig() -> Part:
    """QDD48-901: centres the sun (and so the motor) on the bearing bore during assembly."""
    s = P.stack("G")
    z_nose = s["bearing_rear"] - 5.7
    nose_l = s["bearing_rear"] - z_nose
    body = fuse_all([cyl(P.PLATE_D, nose_l + 0.01, 0.0),
                     cyl(P.OUT_BRG.D - 0.01, P.N_OUT_BRG * P.OUT_BRG.B, nose_l),
                     cyl(30.0, 12.0, nose_l + P.N_OUT_BRG * P.OUT_BRG.B - 0.01)])
    depth = s["carrier_rear"] - z_nose
    body = body.cut(cyl(P.JIG_SUN_BORE, depth + 0.01, -0.01)).clean()
    return Part("QDD48-901", "Sun centring jig (assembly tool)", "6061-T6 aluminium", "Bare",
                "CNC turning", 1, body, [], density=AL6061, color=C_ALU,
                datum="z = 0 on the nose end", exports=("step", "stl"),
                notes="37 g6 in the bearing bore, 7.32 H7 bore over the sun tips. Fits G and T.")


def press_sleeve() -> Part:
    """QDD48-902: presses the output bearings onto the carrier shaft by their inner rings."""
    body = tube(32.0, 30.4, 0.0, 20.0)
    return Part("QDD48-902", "Bearing press sleeve (assembly tool)", "6061-T6 aluminium or printed PA12",
                "Bare", "Turning (or 3D print)", 1, body, [], density=AL6061, color=C_ALU,
                datum="z = 0 on the pressing end", exports=("step", "stl"))


# ---------------------------------------------------------------------------
# Off-the-shelf parts (simplified, for fit checks and the assembly model)
# ---------------------------------------------------------------------------
def ots_parts(v: str) -> list[Part]:
    s = P.stack(v)
    m = P.VARIANTS[v].motor
    out = []

    def ots(pn, title, solid, locs, mass, color):
        out.append(Part(pn, title, "", "", "bought", len(locs), solid, locs, mass_each=mass, kind="OTS",
                        color=color))

    motor = cyl(m.bell_d, m.height, 0.0)
    if m.hollow_id > 0:
        motor = motor.cut(cyl(m.hollow_id, m.height + 0.2, -0.1))
    if m.rear_shaft_d > 0:
        motor = motor.fuse(cyl(m.rear_shaft_d, m.rear_shaft_len + 0.01, -m.rear_shaft_len))
    ots("MOTOR", m.name, motor, [z_loc(0.0)], m.mass, C_MOTOR)
    c1 = fuse_all([box(-19, 19, -19, 19, s["c1_pcb_rear"], s["c1_pcb_front"]),
                   box(-15, 15, -15, 15, s["c1_top"], s["c1_pcb_rear"] + 0.01),
                   box(-1.5, 1.5, -1.5, 1.5, s["c1_pcb_front"] - 0.01, s["c1_chip"])])
    c1 = cut_all(c1, [cyl(2.7, 2.0, s["c1_pcb_rear"] - 0.2, x, y) for x, y in C1_HOLES])
    ots("MOTEUS-C1", "mjbots moteus-c1 controller", c1, [z_loc(0.0)], P.C1["mass"], C_PCB)
    b = P.MA600_BOARD
    xi = P.RING_MAGNET["OD"] / 2 + P.MA600_GAP
    xc = xi + b["chip_edge"] + b["chip"] / 2
    ma = fuse_all([box(xi, xi + b["W"], -b["L"] / 2, b["L"] / 2, s["ma600_board_rear"], s["ma600_board_front"]),
                   box(xc - b["chip"] / 2, xc + b["chip"] / 2, -b["chip"] / 2, b["chip"] / 2,
                       s["ma600_chip_rear"], s["ma600_board_rear"] + 0.01),
                   box(xi + b["W"] - b["conn_d"], xi + b["W"], -b["conn_w"] / 2, b["conn_w"] / 2,
                       s["ma600_board_rear"] - b["conn_h"], s["ma600_board_rear"] + 0.01)])
    ma = cut_all(ma, [cyl(b["hole_d"], 3.0, s["ma600_board_rear"] - 0.5, xi + b["W"] / 2, sy * b["hole_pitch"] / 2)
                      for sy in (1, -1)])
    ots("MA600", "mjbots MA600 breakout (outline assumed)", ma, [z_loc(0.0)], 1.5, C_PCB)
    rm = P.RING_MAGNET
    ots("MAG-RING", "Ring magnet 32 x 22 x 4, diametric", tube(rm["OD"], rm["ID"], 0.0, rm["T"]),
        [z_loc(s["ring_mag_rear"])], rm["mass"], C_MAG)
    ots("MAG-C1", "Magnet disc 6 x 2.5, diametric", cyl(P.C1_MAGNET["d"], P.C1_MAGNET["t"]),
        [z_loc(s["c1_mag_rear"])], 0.53, C_MAG)
    ob = P.OUT_BRG
    ots("BRG-OUT", ob.code, tube(ob.D, ob.d, 0.0, ob.B),
        [z_loc(s["bearing_rear"] + i * ob.B) for i in range(P.N_OUT_BRG)], ob.mass, C_BRG)
    pb = P.PLANET_BRG
    locs = []
    for i in range(P.N_PLANETS):
        x, y = polar(P.CENTER_DIST, 360.0 * i / P.N_PLANETS)
        locs += [z_loc(s["planet_rear"] + j * pb.B, x, y) for j in range(P.N_PLANET_BRG)]
    ots("BRG-PLANET", pb.code, tube(pb.D, pb.d, 0.0, pb.B), locs, pb.mass, C_BRG)
    pin_z0 = s["carrier_rear"] + P.PIN_DEPTH_CARRIER - P.PIN_L
    locs = [z_loc(pin_z0, *polar(P.CENTER_DIST, 360.0 * i / P.N_PLANETS)) for i in range(P.N_PLANETS)]
    ots("PIN-4x13.8", "Needle roller 4 x 13.8 (ISO 3096 G2)", cyl(P.PIN_D, P.PIN_L), locs, 1.35, C_STEEL)
    dd, dr, da = P.OUTPUT_DOWEL
    ots("PIN-3x8", "Dowel pin ISO 8734 3 m6 x 8", cyl(dd, 8.0),
        [z_loc(s["output_face"] - 8.0 - 0.3, *polar(dr, da))], 0.44, C_STEEL)
    return out


# ---------------------------------------------------------------------------
# Assembly, checks, exports
# ---------------------------------------------------------------------------
def variant_parts(v: str) -> list[Part]:
    return [main_housing(v), ring_housing(v), lip_plate(v), rear_cover(v), ma600_cap(v),
            carrier_shaft(v), rear_plate(v), output_plate(v), planet(v), sun_rod(v), rotor_hub(v),
            c1_magnet_holder(v)] + ots_parts(v)


def interference(parts: list[Part], tol=1e-3) -> list[dict]:
    inst = []
    for p in parts:
        for i, sld in enumerate(p.instances()):
            inst.append((f"{p.pn}#{i + 1}" if len(p.placements) > 1 else p.pn, sld))
    found = []
    for i in range(len(inst)):
        bi = inst[i][1].BoundingBox()
        for j in range(i + 1, len(inst)):
            bj = inst[j][1].BoundingBox()
            if (bi.xmax < bj.xmin or bj.xmax < bi.xmin or bi.ymax < bj.ymin or bj.ymax < bi.ymin
                    or bi.zmax < bj.zmin or bj.zmax < bi.zmin):
                continue
            vol = inst[i][1].intersect(inst[j][1]).Volume()
            if vol > tol:
                found.append(dict(a=inst[i][0], b=inst[j][0], volume_mm3=round(vol, 4)))
    return found


def _clean_mesh(shape):
    from OCP.BRepTools import BRepTools
    BRepTools.Clean_s(shape.wrapped)


def _fname(p: Part, suffix=""):
    name = f"{p.pn}_{p.title.split(' (')[0].lower().replace(' ', '_').replace('/', '_')}{suffix}"
    return "".join(ch for ch in name if ch.isalnum() or ch in "_-.")


def export_part(p: Part, done: set):
    """STEP for the shop; STL for printed parts and jigs, and (in stl/prototype/) for
    every other part, for a resin-printed fit check."""
    if p.pn in done or p.kind != "MTS":
        return
    done.add(p.pn)
    for d in ("step", "stl", "stl/prototype"):
        (MFG / d).mkdir(parents=True, exist_ok=True)
    if p.step_solid is not None:
        name = _fname(p, "_blank")
        cq.exporters.export(cq.Workplane("XY").add(p.step_solid), str(MFG / "step" / f"{name}.step"), "STEP")
    else:
        name = _fname(p)
        cq.exporters.export(cq.Workplane("XY").add(p.solid), str(MFG / "step" / f"{name}.step"), "STEP")
    p.files.append(f"step/{name}.step")
    printed = "stl" in p.exports
    sub = "stl" if printed else "stl/prototype"
    name = _fname(p)
    _clean_mesh(p.solid)
    cq.exporters.export(cq.Workplane("XY").add(p.solid), str(MFG / sub / f"{name}.stl"), "STL",
                        tolerance=0.02, angularTolerance=0.3)
    p.files.append(f"{sub}/{name}.stl")
    if "dxf" in p.exports:
        write_lip_dxf(MFG / "dxf" / f"{p.pn}_lip_plate.dxf")
        p.files.append(f"dxf/{p.pn}_lip_plate.dxf")


def write_lip_dxf(path: Path):
    import ezdxf
    path.parent.mkdir(parents=True, exist_ok=True)
    doc = ezdxf.new("R2010", setup=True)
    doc.units = ezdxf.units.MM
    msp = doc.modelspace()
    doc.layers.add("CUT", color=7)
    doc.layers.add("NOTES", color=3)
    msp.add_circle((0, 0), P.LIP_OD / 2, dxfattribs={"layer": "CUT"})
    msp.add_circle((0, 0), P.LIP_ID / 2, dxfattribs={"layer": "CUT"})
    for a in (0, 90, 180, 270):
        msp.add_circle(polar(P.LIP_SCREW_R, a), CLEAR["M2"] / 2, dxfattribs={"layer": "CUT"})
    for i, t in enumerate([f"QDD48-103 rev {P.REVISION} bearing lip plate, 304 stainless 1.0 mm, qty 1 per actuator",
                           "Units mm, 1:1. Cut layer CUT. Deburr both sides. Flat within 0.05."]):
        msp.add_text(t, height=1.2, dxfattribs={"layer": "NOTES"}).set_placement((-26, -28 - 2 * i))
    doc.saveas(path)


def build_assembly(v: str, parts: list[Part], simple: bool = False) -> cq.Assembly:
    a = cq.Assembly(name=f"QDD48-{v}")
    for p in parts:
        shape = p.simple if (simple and p.simple is not None) else p.solid
        for i, loc in enumerate(p.placements):
            nm = f"{p.pn}" + (f"_{i + 1}" if len(p.placements) > 1 else "")
            a.add(shape, name=nm, loc=loc, color=cq.Color(*p.color, 1.0))
    return a


def section_image(v: str, parts: list[Part], path: Path):
    """Half section on the x-z plane (y = 0), the +x side shows the MA600 encoder."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    s = P.stack(v)
    big = box(-60, 60, 0.0, 60, -60, 90)          # keep y <= 0, look from -y
    fig = plt.figure(figsize=(10.5, 8.6), dpi=160)
    ax = fig.add_axes([0.07, 0.07, 0.52, 0.86])
    labels = []
    for p in parts:
        for sld in p.instances():
            bb = sld.BoundingBox()
            if bb.ymin > 1e-6 or bb.ymax < -1e-6:
                continue
            try:
                cutp = sld.cut(big)
            except Exception:
                continue
            tris = []
            for f in cutp.Faces():
                c = f.Center()
                if abs(c.y) > 1e-5:
                    continue
                n = f.normalAt(c)
                if abs(abs(n.y) - 1) > 1e-6:
                    continue
                vs, ts = f.tessellate(0.02, 0.2)
                pts = np.array([[q.x, q.z] for q in vs])
                tris += [pts[list(t)] for t in ts]
            if tris:
                ax.add_collection(PolyCollection(tris, facecolors=[p.color], edgecolors=[p.color],
                                                 linewidths=0.25))
                labels.append(p)
    ax.set_aspect("equal")
    ax.set_xlim(-30, 34)
    ax.set_ylim(s["cover_rear"] - 3, s["output_face"] + 3)
    for name, z in (("output face", s["output_face"]), ("motor face (z = 0)", 0.0),
                    ("rear cover", s["cover_rear"])):
        ax.axhline(z, color="#999", lw=0.4, ls=":")
        ax.text(-29.5, z + 0.4, name, fontsize=6, color="#555")
    ax.set_title(f"QDD48-{v}: section through the axis ({P.VARIANTS[v].motor.name})\n"
                 f"length {s['length']:.1f} mm, 48 x 48 mm", fontsize=9)
    ax.set_xlabel("x (mm), +x = MA600 encoder side")
    ax.set_ylabel("z (mm)")
    handles = []
    seen = set()
    import matplotlib.patches as mpatches
    for p in labels:
        key = p.pn.rstrip("GT") if p.kind == "MTS" else p.title
        if key in seen:
            continue
        seen.add(key)
        handles.append(mpatches.Patch(color=p.color, label=f"{p.pn}  {p.title}"[:64]))
    fig.legend(handles=handles, fontsize=7, loc="center left", bbox_to_anchor=(0.62, 0.5), frameon=False)
    fig.savefig(path)
    plt.close(fig)


def run(variants=("G", "T")):
    t0 = time.time()
    masses, checks, catalogue = {}, {}, {}
    done = set()
    for v in variants:
        parts = variant_parts(v)
        print(f"[{v}] parts built in {time.time() - t0:.0f} s")
        for p in parts:
            if p.kind == "MTS" and not p.solid.isValid():
                print(f"  !! {p.pn} solid is not valid")
            export_part(p, done)
            if p.kind == "MTS":
                catalogue[p.pn] = dict(title=p.title, material=p.material, finish=p.finish,
                                       process=p.process, qty=p.qty, mass_g=round(p.mass(), 2),
                                       datum=p.datum, notes=p.notes, files=p.files or
                                       catalogue.get(p.pn, {}).get("files", []))
        checks[v] = interference(parts)
        print(f"[{v}] interference check done in {time.time() - t0:.0f} s: {len(checks[v])} overlaps")
        rows = [(p.pn, p.title, p.kind, p.qty, p.mass()) for p in parts]
        extra = dict(screws=4.0, cables_and_connectors=4.0, adhesive_and_grease=0.5)
        total = sum(q * m for _, _, _, q, m in rows) + sum(extra.values())
        masses[v] = dict(total_g=round(total, 1),
                         parts={pn: dict(title=t, kind=k, qty=q, each_g=round(m, 2)) for pn, t, k, q, m in rows},
                         allowances_g=extra)
        (MFG / "assembly").mkdir(parents=True, exist_ok=True)
        build_assembly(v, parts, simple=True).export(
            str(MFG / "assembly" / f"QDD48-{v}_envelope.step"))
        for p in parts:
            _clean_mesh(p.solid)
        build_assembly(v, parts).export(str(MFG / "assembly" / f"QDD48-{v}_assembly.glb"),
                                        tolerance=0.03, angularTolerance=0.3)
        IMG.mkdir(exist_ok=True)
        section_image(v, parts, IMG / f"section_{v}.png")
        print(f"[{v}] exports done in {time.time() - t0:.0f} s, mass {total:.0f} g")
    for p in (centring_jig(), press_sleeve()):
        export_part(p, done)
        catalogue[p.pn] = dict(title=p.title, material=p.material, finish=p.finish, process=p.process,
                               qty=p.qty, mass_g=round(p.mass(), 2), datum=p.datum, notes=p.notes,
                               files=p.files)
    CALC.mkdir(exist_ok=True)
    old = json.loads((CALC / "masses.json").read_text()) if (CALC / "masses.json").exists() else {}
    old.update(masses)
    (CALC / "masses.json").write_text(json.dumps(old, indent=1))
    old = json.loads((CALC / "cad_check.json").read_text()) if (CALC / "cad_check.json").exists() else {}
    old.update({v: dict(interferences=c) for v, c in checks.items()})
    (CALC / "cad_check.json").write_text(json.dumps(old, indent=1))
    old = json.loads((MFG / "parts.json").read_text()) if (MFG / "parts.json").exists() else {}
    old.update(catalogue)
    (MFG / "parts.json").write_text(json.dumps(dict(sorted(old.items())), indent=1))
    print(f"done in {time.time() - t0:.0f} s")
    return masses, checks


if __name__ == "__main__":
    args = sys.argv[1:]
    if args and args[0] == "images":
        for v in (args[1:] or ["G", "T"]):
            section_image(v, variant_parts(v), IMG / f"section_{v}.png")
    else:
        run(tuple(args) or ("G", "T"))
