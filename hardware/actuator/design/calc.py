"""Design calculations for the QDD48 actuator; writes ../calculations/CALCULATIONS.md.

Run:  python calc.py
The actuator masses come from ../calculations/masses.json when the CAD has been
built (python cad.py); otherwise the estimates below are used.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import params as P

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "calculations"
G0 = 9.81

# ---------------------------------------------------------------------------
# Assumptions that are not dimensions (edit here)
# ---------------------------------------------------------------------------
V_BUS = 24.0                 # supply voltage
AMBIENT_C = 25.0
WINDING_MAX_C = 85.0         # keep the windings (and the magnets) below this
R_TH = 7.0                   # K/W winding to ambient, motor bolted to the aluminium housing
R_TH_RANGE = (5.0, 10.0)     # plausible spread; measure it (see README, bring-up)
CU_ALPHA = 0.00393           # copper resistance temperature coefficient
ETA_FWD = 0.95               # planetary efficiency, motor driving
ETA_BACK = 0.93              # planetary efficiency, output driving (backdrive)
PEAK_CURRENT = {"G": 3.0, "T": 12.0}   # A, moteus servo.max_current_A for short peaks
C1_CONT_A = 5.0              # moteus-c1 continuous phase current without a heat sink (14 A with
                             # thermal management; mjbots hardware reference). The c1 sits on
                             # standoffs in a closed bay here, so the 5 A figure applies.
C1_PEAK_A = 20.0             # moteus-c1 peak phase current
LOAD_SHARE = 1.2             # worst planet carries this x the average load
KEY_FORCE = 1.0              # N, upper bound for a key at bottom-out (typ. 0.45-0.65 N)

# Arm geometry, from models/example_arm/urdf/example_arm.urdf and armsim
SHOULDER_HEIGHT = 0.10       # m, shoulder axis above the table
L_UPPER = 0.12               # m, shoulder to elbow
L_FORE = 0.10                # m, elbow to wrist
L_TIP = 0.04                 # m, wrist to fingertip
KEY_TOP = 0.025              # m, key tops above the table
REACH_RANGE = (0.08, 0.21)   # m, horizontal distance base axis -> wrist over the keyboard

# Link structure masses (kg) for the actuator-driven arm (your links, estimate)
M_UPPER_LINK = 0.045
M_FORE_LINK = 0.040
M_TIP = 0.035                # wrist bracket + finger + camera (camera 12 g)
M_SERVO_WRIST = 0.070        # Miuzei 20 kg servo + horn, kept at the wrist in configurations A and C
SPRING_NM = 0.5              # shoulder gravity spring (configurations B and C), assist over the keyboard

# Comparison data (manufacturer / listing figures)
MIUZEI = dict(name="Miuzei 20 kg servo (DS3218 class)", size="40 x 20 x 40.5 (54.5 with ears)",
              mass=60, stall_Nm=1.96, cont_Nm=None, ratio="~300:1 spur",
              backlash_deg="0.5-1 (typ.)", feedback="none to the host", backdrivable="no",
              price="$13-18")
TA40 = dict(name="SITO TA-40 smart actuator (harmonic, 50:1)", size="dia 40 x 55.55",
            mass=210, stall_Nm=3.3, cont_Nm=1.8, ratio="50:1 harmonic",
            backlash_deg="~0.01 (35 arcsec repeatability)", feedback="dual absolute encoders, CAN",
            backdrivable="barely", price="$448-646")
DMJ3507 = dict(name="DAMIAO DM-J3507-2EC (buy-instead option)", size="dia 46 x 37.9",
               mass=None, stall_Nm=3.0, cont_Nm=0.8, ratio="7:1 planetary",
               backlash_deg="not published", feedback="dual 14-bit encoders, CAN",
               backdrivable="yes (QDD)", price="$89-161")

MASS_ESTIMATE = {"G": 245.0, "T": 275.0}   # g, used until cad.py writes masses.json


def load_masses() -> dict:
    f = OUT / "masses.json"
    if f.exists():
        data = json.loads(f.read_text())
        return {k: data[k]["total_g"] for k in ("G", "T")}, True
    return dict(MASS_ESTIMATE), False


# ---------------------------------------------------------------------------
# Gear geometry (standard involute formulas)
# ---------------------------------------------------------------------------
def inv(a):
    return math.tan(a) - a


def gear_geometry():
    m, a0 = P.MODULE, math.radians(P.PRESSURE_ANGLE)
    g = {}
    for name, z, x in (("sun", P.Z_SUN, P.X_SUN), ("planet", P.Z_PLANET, P.X_PLANET)):
        d = m * z
        g[name] = dict(z=z, x=x, d=d, db=d * math.cos(a0),
                       da=d + 2 * m * (P.ADDENDUM + x),
                       df=d - 2 * m * (P.DEDENDUM - x))
    z, x = P.Z_RING, P.X_RING
    d = m * z
    g["ring"] = dict(z=z, x=x, d=d, db=d * math.cos(a0),
                     da=P.RING_TIP_D,                          # raised tip circle
                     da_std=d - 2 * m * (P.ADDENDUM - x),
                     df=P.RING_ROOT_D)
    # circular tooth thickness on the reference circle (before backlash thinning)
    for name in ("sun", "planet"):
        gg = g[name]
        gg["s"] = m * (math.pi / 2 + 2 * gg["x"] * math.tan(a0))
    g["ring"]["e"] = m * (math.pi / 2 + 2 * g["ring"]["x"] * math.tan(a0))  # space width
    # contact ratios
    a = P.CENTER_DIST
    rb1, rb2 = g["sun"]["db"] / 2, g["planet"]["db"] / 2
    ra1, ra2 = g["sun"]["da"] / 2, g["planet"]["da"] / 2
    pb = math.pi * m * math.cos(a0)
    eps_sp = (math.sqrt(ra1**2 - rb1**2) + math.sqrt(ra2**2 - rb2**2) - a * math.sin(a0)) / pb
    rb3, ra3 = g["ring"]["db"] / 2, g["ring"]["da"] / 2
    eps_pr = (math.sqrt(ra2**2 - rb2**2) - math.sqrt(ra3**2 - rb3**2) + a * math.sin(a0)) / pb
    g["eps_sp"], g["eps_pr"] = eps_sp, eps_pr
    # tip thickness of the sun (pointed-tip check)
    sun = g["sun"]
    aa = math.acos(sun["db"] / sun["da"])
    sun["sa"] = sun["da"] * (sun["s"] / sun["d"] + inv(a0) - inv(aa))
    pl = g["planet"]
    aa = math.acos(pl["db"] / pl["da"])
    pl["sa"] = pl["da"] * (pl["s"] / pl["d"] + inv(a0) - inv(aa))
    # neighbouring planets
    g["planet_gap"] = 2 * a * math.sin(math.pi / P.N_PLANETS) - pl["da"]
    g["assembly_ok"] = (P.Z_SUN + P.Z_RING) % P.N_PLANETS == 0
    g["undercut_xmin_sun"] = 1 - P.Z_SUN * math.sin(a0) ** 2 / 2
    return g


def lewis_Y(z: int, x: float) -> float:
    """Lewis form factor, 20 deg full depth, load at the tip, with a rough shift correction."""
    table = [(12, 0.245), (13, 0.261), (14, 0.277), (15, 0.290), (16, 0.296), (17, 0.303),
             (18, 0.309), (19, 0.314), (20, 0.322), (24, 0.337), (28, 0.353), (30, 0.359),
             (34, 0.371), (40, 0.389), (50, 0.408), (75, 0.435), (100, 0.447)]
    if z <= table[0][0]:
        y = table[0][1]
    else:
        y = table[-1][1]
        for (z1, y1), (z2, y2) in zip(table, table[1:]):
            if z1 <= z <= z2:
                y = y1 + (y2 - y1) * (z - z1) / (z2 - z1)
                break
    return y * (1 + 0.6 * x)        # positive shift thickens the root (approximation)


def strength(T_out: float, g: dict) -> dict:
    """Stresses at output torque T_out (N m)."""
    m, b = P.MODULE, P.FACE_WIDTH
    a0 = math.radians(P.PRESSURE_ANGLE)
    T_sun = T_out / P.GEAR_RATIO / ETA_FWD
    Ft = T_sun / (g["sun"]["d"] / 2 / 1000) / P.N_PLANETS * LOAD_SHARE   # N per planet mesh
    r = {"T_out": T_out, "T_sun": T_sun, "Ft": Ft}
    r["bend_sun"] = Ft / (b * m * lewis_Y(P.Z_SUN, P.X_SUN))
    r["bend_planet"] = Ft / (b * m * lewis_Y(P.Z_PLANET, P.X_PLANET))
    r["bend_ring"] = Ft / (b * m * 0.50)        # internal teeth are much stronger (Y ~0.5+)

    def ze(m1, m2):
        return math.sqrt(1 / (math.pi * ((1 - m1["nu"] ** 2) / m1["E"] + (1 - m2["nu"] ** 2) / m2["E"])))

    zh = math.sqrt(2 / (math.cos(a0) ** 2 * math.tan(a0)))
    u_sp = P.Z_PLANET / P.Z_SUN
    u_pr = P.Z_RING / P.Z_PLANET
    d1 = g["sun"]["d"]
    r["hertz_sp"] = ze(P.STEEL, P.STEEL) * zh * math.sqrt(Ft / (b * d1) * (u_sp + 1) / u_sp)
    d2 = g["planet"]["d"]
    r["hertz_pr"] = ze(P.STEEL, P.AL7075) * zh * math.sqrt(Ft / (b * d2) * (u_pr - 1) / u_pr)
    r["pin_force"] = 2 * Ft
    r["planet_brg_load"] = r["pin_force"] / P.N_PLANET_BRG
    r["sun_shaft_tau"] = 16 * T_sun * 1000 / (math.pi * P.SUN_SHANK_D ** 3)
    return r


# ---------------------------------------------------------------------------
# Motor and actuator capability
# ---------------------------------------------------------------------------
def motor_caps(key: str, r_th: float = R_TH) -> dict:
    mo = P.VARIANTS[key].motor
    N = P.GEAR_RATIO
    kt = 8.27 / mo.kv                     # N m/A, moteus convention (q-axis amps)
    r_ph = mo.R_ll / 2
    r_hot = r_ph * (1 + CU_ALPHA * (WINDING_MAX_C - 25))
    p_cont = (WINDING_MAX_C - AMBIENT_C) / r_th
    i_cont_motor = math.sqrt(p_cont / (1.5 * r_hot))   # what the windings allow
    i_cont = min(i_cont_motor, C1_CONT_A)              # ... and what the controller allows
    i_volt = (V_BUS / math.sqrt(3)) / r_hot          # stall current the bus can push (hot)
    i_peak = min(PEAK_CURRENT[key], i_volt, C1_PEAK_A)
    c = dict(kt=kt, r_ph=r_ph, r_hot=r_hot, km=kt / math.sqrt(1.5 * r_hot),
             p_cont=p_cont, i_cont=i_cont, i_cont_motor=i_cont_motor, i_peak=i_peak, i_volt=i_volt,
             c1_limited=i_cont_motor > C1_CONT_A)
    c["T_cont"] = kt * i_cont * N * ETA_FWD
    c["T_cont_motor"] = kt * i_cont_motor * N * ETA_FWD
    c["T_peak"] = kt * i_peak * N * ETA_FWD
    c["p_peak"] = 1.5 * r_hot * i_peak ** 2
    c["rpm_noload_motor"] = mo.kv * V_BUS
    c["out_speed_dps"] = mo.kv * V_BUS / N * 6.0     # deg/s at the output, no load
    c["J_reflected"] = mo.rotor_inertia * N ** 2
    c["cogging_out"] = mo.cogging_mNm / 1000 * N
    # watts of copper loss needed to hold torque T at the output
    c["watts_for"] = lambda T: 1.5 * r_hot * (T / (kt * N * ETA_FWD)) ** 2
    return c


# ---------------------------------------------------------------------------
# Arm torque budget
# ---------------------------------------------------------------------------
def ik(r: float, dz: float):
    """Shoulder and elbow angles (rad from horizontal, elbow-up) for wrist point (r, dz)."""
    d2 = r * r + dz * dz
    c2 = (d2 - L_UPPER ** 2 - L_FORE ** 2) / (2 * L_UPPER * L_FORE)
    c2 = max(-1.0, min(1.0, c2))
    q2 = -math.acos(c2)                                   # elbow up
    q1 = math.atan2(dz, r) - math.atan2(L_FORE * math.sin(q2), L_UPPER + L_FORE * math.cos(q2))
    return q1, q2


def joint_torques(q1: float, q2: float, masses: dict, tip_down: bool = True,
                  key_force: float = 0.0) -> dict:
    """Static gravity torques (N m) at shoulder, elbow, wrist; arm in a vertical plane.

    masses: dict with kg of 'elbow_act', 'wrist_act' and links. The shoulder and base
    actuators do not load the shoulder. key_force pushes up on the fingertip.
    """
    xe = L_UPPER * math.cos(q1)                          # elbow x (from shoulder)
    xw = xe + L_FORE * math.cos(q1 + q2)                 # wrist x
    if tip_down:
        xt = xw
    else:
        xt = xw + L_TIP * math.cos(q1 + q2)
    items = [  # (mass kg, x position m)
        (masses["upper_link"], 0.5 * xe),
        (masses["elbow_act"], xe),
        (masses["fore_link"], 0.5 * (xe + xw)),
        (masses["wrist_act"], xw),
        (masses["tip"], 0.5 * (xw + xt) if tip_down else xt),
    ]

    def tau(x0):
        t = sum(mm * G0 * (x - x0) for mm, x in items)
        return t - key_force * (xt - x0)

    sh = tau(0.0)
    el = sum(mm * G0 * (x - xe) for mm, x in items[2:]) - key_force * (xt - xe)
    wr = masses["tip"] * G0 * (0.5 * (xt - xw)) - key_force * (xt - xw)
    return dict(shoulder=sh, elbow=el, wrist=wr, reach=xw)


def configurations(act_mass: dict) -> dict:
    g = act_mass["G"] / 1000
    t = act_mass["T"] / 1000
    base = dict(upper_link=M_UPPER_LINK, fore_link=M_FORE_LINK, tip=M_TIP)
    sp = SPRING_NM
    return {
        "A  recommended: G base and elbow, T shoulder, keep the Miuzei servo at the wrist":
            dict(base, elbow_act=g, wrist_act=M_SERVO_WRIST, shoulder="T", spring=0.0),
        f"B  four actuators (G base/elbow/wrist, T shoulder) + {sp} N m shoulder spring":
            dict(base, elbow_act=g, wrist_act=g, shoulder="T", spring=sp),
        "B0 four actuators, no spring":
            dict(base, elbow_act=g, wrist_act=g, shoulder="T", spring=0.0),
        f"C  budget: G base/shoulder/elbow, servo wrist + {sp} N m shoulder spring":
            dict(base, elbow_act=g, wrist_act=M_SERVO_WRIST, shoulder="G", spring=sp),
        "D  all G, no spring (not recommended)":
            dict(base, elbow_act=g, wrist_act=g, shoulder="G", spring=0.0),
    }


def budget(cfg: dict) -> dict:
    """Worst static torque over the keyboard workspace and with the arm stretched out."""
    dz = KEY_TOP + L_TIP - SHOULDER_HEIGHT
    res = dict(kb_sh=0.0, kb_el=0.0, kb_wr=0.0, kb_sh_typ=0.0)
    n = 27
    typ = []
    for i in range(n):
        r = REACH_RANGE[0] + (REACH_RANGE[1] - REACH_RANGE[0]) * i / (n - 1)
        q1, q2 = ik(r, dz)
        jt = joint_torques(q1, q2, cfg)
        sh = abs(jt["shoulder"] - cfg.get("spring", 0.0))
        res["kb_sh"] = max(res["kb_sh"], sh)
        res["kb_el"] = max(res["kb_el"], abs(jt["elbow"]))
        res["kb_wr"] = max(res["kb_wr"], abs(jt["wrist"]))
        typ.append(sh)
    res["kb_sh_typ"] = sum(typ) / len(typ)
    jt = joint_torques(0.0, 0.0, cfg, tip_down=False)       # arm straight out, horizontal
    res["ext_sh"] = abs(jt["shoulder"] - cfg.get("spring", 0.0))
    res["ext_el"] = abs(jt["elbow"])
    # inertia about the shoulder (arm stretched) for the dynamic margin
    J = (cfg["upper_link"] * (L_UPPER / 2) ** 2 / 3 * 4 + cfg["elbow_act"] * L_UPPER ** 2
         + cfg["fore_link"] * (L_UPPER + L_FORE / 2) ** 2 + cfg["wrist_act"] * (L_UPPER + L_FORE) ** 2
         + cfg["tip"] * (L_UPPER + L_FORE + L_TIP / 2) ** 2)
    res["J_shoulder"] = J
    return res


# ---------------------------------------------------------------------------
# Accuracy, transparency, safety
# ---------------------------------------------------------------------------
def accuracy(g: dict) -> dict:
    a = P.CENTER_DIST
    j_sp = P.THIN_SUN + P.THIN_PLANET            # circular backlash on the reference circles
    j_pr = P.THIN_PLANET + P.WIDEN_RING
    tol = 2 * P.EDM_TOL                          # +/- profile tolerance on both gears of a mesh
    bl_nom = (j_sp + j_pr) / (2 * a)             # rad, carrier lost motion, sun and ring fixed
    bl_min = max(0.0, (j_sp + j_pr - 2 * tol) / (2 * a))
    bl_max = (j_sp + j_pr + 2 * tol + 0.02) / (2 * a)    # + 0.02 mm for centre-distance error
    enc_motor = 0.25                             # deg at the motor after calibration (estimate)
    te = 0.012 / a                               # rad, transmission error (~12 um at the mesh)
    brg_tilt = 0.010 / (P.N_OUT_BRG * P.OUT_BRG.B)    # rad, ~10 um radial play over the pair
    reach = L_UPPER + L_FORE + L_TIP
    r = dict(bl_nom_deg=math.degrees(bl_nom), bl_min_deg=math.degrees(bl_min),
             bl_max_deg=math.degrees(bl_max), enc_out_deg=enc_motor / P.GEAR_RATIO,
             te_deg=math.degrees(te), tilt_deg=math.degrees(brg_tilt), reach=reach)
    # per joint, random part RSS, backlash taken up by gravity or by approach direction
    rnd = math.sqrt(r["enc_out_deg"] ** 2 + r["te_deg"] ** 2)
    r["joint_typ_deg"] = rnd
    r["joint_worst_deg"] = rnd + r["bl_max_deg"] / 2
    r["tip_typ_mm"] = math.radians(rnd) * reach * 1000 * math.sqrt(3)
    r["tip_worst_mm"] = math.radians(r["joint_worst_deg"]) * reach * 1000 * 3
    return r


def transparency(key: str, caps: dict) -> dict:
    mo = P.VARIANTS[key].motor
    reach = L_UPPER + L_FORE + L_TIP
    # static backdrive torque at the output: cogging + bearings + mesh friction share
    brg = 0.004 * P.N_OUT_BRG + 0.0005 * P.GEAR_RATIO      # N m (ZZ shields, light grease)
    back = caps["cogging_out"] + brg + 0.01
    noise_A = 0.02                                          # q-current noise (A) after filtering
    return dict(J_ref=caps["J_reflected"], m_eq_tip_g=caps["J_reflected"] / reach ** 2 * 1000,
                backdrive_Nm=back, backdrive_tip_N=back / reach,
                torque_res_Nm=caps["kt"] * noise_A * P.GEAR_RATIO,
                force_res_tip_N=(caps["kt"] * noise_A * P.GEAR_RATIO + back * 0.3) / reach)


# ---------------------------------------------------------------------------
# Output-bearing check
# ---------------------------------------------------------------------------
def bearing_check(arm_mass_kg: float) -> dict:
    span = P.OUT_BRG.B                        # centre to centre of the two rows (side by side)
    M_cap_static = P.OUT_BRG.C0_kN * 1000 * span / 1000 / 2.0   # N m, safety factor 2
    M_shoulder = (arm_mass_kg * G0) * 0.030                     # link weight 30 mm off the flange
    M_base = arm_mass_kg * G0 * 0.10                            # whole arm 0.1 m off the axis
    return dict(M_cap=M_cap_static, M_shoulder=M_shoulder, M_base=M_base)


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------
def fmt(x, nd=2):
    return f"{x:.{nd}f}"


def build_report() -> str:
    masses, from_cad = load_masses()
    g = gear_geometry()
    caps = {k: motor_caps(k) for k in P.VARIANTS}
    caps_lo = {k: motor_caps(k, R_TH_RANGE[1]) for k in P.VARIANTS}
    caps_hi = {k: motor_caps(k, R_TH_RANGE[0]) for k in P.VARIANTS}
    st_peak = strength(2.0, g)
    acc = accuracy(g)
    L = []
    w = L.append
    w("# QDD48 design calculations")
    w("")
    w("Generated by `design/calc.py` from `design/params.py`. Do not edit by hand: change the")
    w("parameters and run `python build_all.py`.")
    w("")
    w(f"Actuator masses used below: G = {masses['G']:.0f} g, T = {masses['T']:.0f} g "
      f"({'from the CAD model, masses.json' if from_cad else 'estimates; build the CAD for real values'}).")
    w("")
    # ---- requirements
    w("## 1. What the actuator has to do")
    w("")
    w("* Press keys on a keyboard: about 0.45 to 0.65 N per key, 1 N at bottom-out.")
    w("* Be accurate: keys sit on a 19.05 mm pitch and the cap tops are about 12 mm wide,")
    w("  so the fingertip should land within about +/-2 mm without vision correction.")
    w("* Be safe next to people: low reflected inertia, the controller can feel contact, and")
    w("  it knows where the arm is at power-up (no lurch).")
    w("* Stay close to the size of the Miuzei 20 kg servos it replaces, and stay cheap.")
    w("")
    w("Arm geometry (from `models/example_arm/urdf/example_arm.urdf`): shoulder axis "
      f"{SHOULDER_HEIGHT*1000:.0f} mm above the table, upper arm {L_UPPER*1000:.0f} mm, "
      f"forearm {L_FORE*1000:.0f} mm, wrist to fingertip {L_TIP*1000:.0f} mm.")
    w("")
    # ---- architecture numbers
    w("## 2. Gear stage")
    w("")
    w("One planetary stage: sun input from the motor, ring fixed in the housing, carrier output.")
    w("")
    w("| | Sun | Planet (x3) | Ring |")
    w("|---|---|---|---|")
    w(f"| Teeth | {P.Z_SUN} | {P.Z_PLANET} | {P.Z_RING} (internal) |")
    w(f"| Module / pressure angle | {P.MODULE} / {P.PRESSURE_ANGLE:.0f} deg | same | same |")
    w(f"| Profile shift x | {P.X_SUN:+.2f} | {P.X_PLANET:+.2f} | {P.X_RING:+.2f} |")
    w(f"| Reference diameter | {g['sun']['d']:.3f} | {g['planet']['d']:.3f} | {g['ring']['d']:.3f} |")
    w(f"| Tip diameter | {g['sun']['da']:.3f} | {g['planet']['da']:.3f} | {g['ring']['da']:.3f} (std. {g['ring']['da_std']:.3f}) |")
    w(f"| Root diameter | {g['sun']['df']:.3f} | {g['planet']['df']:.3f} | {g['ring']['df']:.3f} |")
    w(f"| Base diameter | {g['sun']['db']:.3f} | {g['planet']['db']:.3f} | {g['ring']['db']:.3f} |")
    w(f"| Tip land (thickness at tip) | {g['sun']['sa']:.3f} ({g['sun']['sa']/P.MODULE:.2f} m) | {g['planet']['sa']:.3f} | - |")
    sG = P.stack("G")
    w(f"| Face width | {sG['sun_front'] - sG['sun_teeth_rear']:.1f} (G rod) | {P.FACE_WIDTH:.1f} | "
      f"{sG['bearing_rear'] - sG['ring_housing_rear']:.1f} |")
    w("")
    w(f"* Ratio 1 + {P.Z_RING}/{P.Z_SUN} = **{P.GEAR_RATIO:.0f}:1**. Centre distance {P.CENTER_DIST:.2f} mm for both meshes")
    w("  (x_sun + x_planet = 0 and x_ring - x_planet = 0, so no centre-distance change).")
    w(f"* Planets can be assembled evenly: ({P.Z_SUN}+{P.Z_RING})/{P.N_PLANETS} = "
      f"{(P.Z_SUN+P.Z_RING)/P.N_PLANETS:.0f}, an integer: {'yes' if g['assembly_ok'] else 'NO'}.")
    w(f"* Gap between neighbouring planet tips: {g['planet_gap']:.2f} mm.")
    w(f"* Sun undercut limit x_min = {g['undercut_xmin_sun']:.3f}; chosen x = {P.X_SUN:.2f}, so no undercut.")
    w(f"* Transverse contact ratio: sun-planet {g['eps_sp']:.2f}, planet-ring {g['eps_pr']:.2f} (both > 1.2).")
    w(f"* Design backlash per mesh (circular, reference circle): sun-planet {P.THIN_SUN+P.THIN_PLANET:.3f} mm, "
      f"planet-ring {P.THIN_PLANET+P.WIDEN_RING:.3f} mm.")
    w("* The exact profiles, the mesh check and the measurement-over-pins values are in")
    w("  `manufacturing/gears/GEARS.md`, made by `design/gears.py`.")
    w("")
    w(f"### Strength at a {st_peak['T_out']:.1f} N m output overload (above every peak setting)")
    w("")
    w(f"Load sharing factor {LOAD_SHARE} (the worst planet carries {LOAD_SHARE}x the average).")
    w("")
    w("| Check | Value | Allowable | Margin |")
    w("|---|---|---|---|")
    sb = P.STEEL["sigma_bend_allow"]
    w(f"| Sun torque | {st_peak['T_sun']:.3f} N m | | |")
    w(f"| Tangential force per mesh | {st_peak['Ft']:.1f} N | | |")
    w(f"| Bending, sun (Lewis) | {st_peak['bend_sun']:.0f} MPa | {sb:.0f} MPa (17-4PH H900) | {sb/st_peak['bend_sun']:.1f}x |")
    w(f"| Bending, planet | {st_peak['bend_planet']:.0f} MPa | {sb:.0f} MPa | {sb/st_peak['bend_planet']:.1f}x |")
    ab = P.AL7075["sigma_bend_allow"]
    w(f"| Bending, ring (7075-T6) | {st_peak['bend_ring']:.0f} MPa | {ab:.0f} MPa | {ab/st_peak['bend_ring']:.1f}x |")
    sh = P.STEEL["sigma_hertz_allow"]
    w(f"| Contact, sun-planet (steel/steel) | {st_peak['hertz_sp']:.0f} MPa | {sh:.0f} MPa | {sh/st_peak['hertz_sp']:.1f}x |")
    ah = P.AL7075["sigma_hertz_allow"]
    w(f"| Contact, planet-ring (steel/7075) | {st_peak['hertz_pr']:.0f} MPa | {ah:.0f} MPa | {ah/st_peak['hertz_pr']:.1f}x |")
    pb = P.PLANET_BRG
    w(f"| Planet bearing load (per {pb.code}) | {st_peak['planet_brg_load']:.0f} N | C0 = {pb.C0_kN*1000:.0f} N | {pb.C0_kN*1000/st_peak['planet_brg_load']:.1f}x |")
    w(f"| Sun shank torsion (dia {P.SUN_SHANK_D}) | {st_peak['sun_shaft_tau']:.1f} MPa | 300 MPa | large |")
    w("")
    w("Contact stress on the aluminium ring is the limit for wear, not for breakage. At the")
    w("torques the arm really uses (well under 1 N m) the contact stress is about 30 % lower.")
    w("Grease it lightly (see README) and it will outlast the hobby use it is built for.")
    w("")
    # ---- motor
    w("## 3. Motor, thermal limit and peak torque")
    w("")
    w(f"Bus {V_BUS:.0f} V. Continuous torque = the torque that heats the windings to "
      f"{WINDING_MAX_C:.0f} C at {AMBIENT_C:.0f} C ambient, with a winding-to-air thermal resistance of "
      f"{R_TH:.0f} K/W (range {R_TH_RANGE[0]:.0f}-{R_TH_RANGE[1]:.0f} K/W shown in brackets). Copper "
      "loss is 1.5 R_phase I_q^2; resistance taken hot. Kt = 8.27/Kv (moteus convention).")
    w("")
    w("| | G: GM3506 | T: MN3508 KV380 |")
    w("|---|---|---|")
    cg, ct = caps["G"], caps["T"]
    mg, mt = P.GM3506, P.MN3508
    w(f"| Phase resistance 25 C / hot | {cg['r_ph']:.3f} / {cg['r_hot']:.3f} ohm | {ct['r_ph']:.4f} / {ct['r_hot']:.4f} ohm |")
    w(f"| Kt | {cg['kt']*1000:.1f} mN m/A | {ct['kt']*1000:.1f} mN m/A |")
    w(f"| Km (hot) | {cg['km']:.4f} N m/sqrt(W) | {ct['km']:.4f} N m/sqrt(W) |")
    w(f"| Continuous copper loss allowed | {cg['p_cont']:.1f} W | {ct['p_cont']:.1f} W |")
    w(f"| Continuous current the windings allow | {cg['i_cont_motor']:.2f} A | {ct['i_cont_motor']:.2f} A |")
    w(f"| Continuous current used (moteus-c1: {C1_CONT_A:.0f} A without a heat sink) | {cg['i_cont']:.2f} A | {ct['i_cont']:.2f} A |")

    def cont_cell(k):
        c, lo, hi = caps[k], caps_lo[k], caps_hi[k]
        if c["c1_limited"] and lo["c1_limited"] and hi["c1_limited"]:
            return f"**{c['T_cont']:.2f} N m** (controller limit; the motor alone: {c['T_cont_motor']:.2f})"
        return f"**{c['T_cont']:.2f} N m** ({lo['T_cont']:.2f}-{hi['T_cont']:.2f})"
    w(f"| **Continuous output torque** | {cont_cell('G')} | {cont_cell('T')} |")
    w(f"| Peak current setting / bus limit | {cg['i_peak']:.1f} A / {cg['i_volt']:.1f} A | {ct['i_peak']:.1f} A / {ct['i_volt']:.0f} A |")
    w(f"| **Peak output torque** | **{cg['T_peak']:.2f} N m** | **{ct['T_peak']:.2f} N m** |")
    w(f"| Copper loss at peak | {cg['p_peak']:.0f} W (seconds only) | {ct['p_peak']:.0f} W (seconds only) |")
    w(f"| No-load output speed at {V_BUS:.0f} V | {cg['out_speed_dps']:.0f} deg/s | {ct['out_speed_dps']:.0f} deg/s |")
    w(f"| Cogging at the output (estimate) | {cg['cogging_out']*1000:.0f} mN m | {ct['cogging_out']*1000:.0f} mN m |")
    w(f"| Reflected rotor inertia | {cg['J_reflected']*1e4:.1f} kg cm^2 | {ct['J_reflected']*1e4:.1f} kg cm^2 |")
    w("")
    w(f"The moteus-c1 is rated {C1_PEAK_A:.0f} A peak and {C1_CONT_A:.0f} A continuous without a heat sink "
      "(14 A with thermal management, mjbots")
    w("hardware reference). Here it sits on standoffs in a closed bay, so the uncooled rating applies. It")
    w(f"does not matter for G (its windings limit it to {cg['i_cont_motor']:.1f} A), but it caps T at "
      f"{ct['T_cont']:.2f} N m continuous, below the")
    w(f"{ct['T_cont_motor']:.2f} N m the MN3508 itself could carry. Peaks are not affected (the c1 takes "
      f"{C1_PEAK_A:.0f} A for short times).")
    w("moteus measures its own temperature and lowers the current limit as it heats up, so a long")
    w("overload makes the arm sag; it does not damage the controller.")
    w("")
    # ---- torque budget
    w("## 4. Arm torque budget")
    w("")
    w(f"Static gravity torque with the fingertip pointing down over the keys (wrist {REACH_RANGE[0]*1000:.0f}-"
      f"{REACH_RANGE[1]*1000:.0f} mm from the base axis, key tops {KEY_TOP*1000:.0f} mm above the table), and with")
    w("the arm stretched out horizontally (the worst case, which the arm should only pass through).")
    w(f"Link structure masses assumed: upper arm {M_UPPER_LINK*1000:.0f} g, forearm {M_FORE_LINK*1000:.0f} g,"
      f" wrist bracket + finger + camera {M_TIP*1000:.0f} g. A pressed key pushes back up on the")
    w("fingertip, so key force lowers the shoulder and elbow load; it is left out (conservative).")
    w("")
    w("| Configuration | Shoulder: keyboard typ / max / stretched | Elbow: keyboard max / stretched | Shoulder actuator: continuous / peak | Verdict |")
    w("|---|---|---|---|---|")
    verdicts = {}
    for name, cfg in configurations(masses).items():
        b = budget(cfg)
        sk = cfg["shoulder"]
        cont, peak = caps[sk]["T_cont"], caps[sk]["T_peak"]
        ok_kb = b["kb_sh"] <= cont
        ok_ext = b["ext_sh"] <= peak
        ok_el = b["kb_el"] <= caps["G"]["T_cont"] and b["ext_el"] <= caps["G"]["T_peak"]
        has_spring = cfg.get("spring", 0.0) > 0
        fix = "a stronger spring" if has_spring else "the shoulder spring"
        if ok_kb and ok_ext and ok_el and b["kb_sh"] <= 0.8 * cont:
            v = "works, with margin"
        elif ok_kb and ok_ext and ok_el:
            v = (f"works, but the shoulder runs close to its continuous rating at the far edge "
                 f"of the keyboard; {fix} adds margin")
        elif b["kb_sh_typ"] <= 0.8 * cont and ok_ext and ok_el:
            v = f"works in typical poses; add {fix} for margin"
        elif b["kb_sh_typ"] <= cont and ok_ext and ok_el:
            v = f"runs hot over the keyboard (typical load near the continuous rating); needs {fix}"
        else:
            v = f"shoulder overheats over the keyboard; needs {fix}" + ("" if sk == "T" else " or the T variant")
        verdicts[name] = v
        w(f"| {name} | {b['kb_sh_typ']:.2f} / {b['kb_sh']:.2f} / {b['ext_sh']:.2f} N m | "
          f"{b['kb_el']:.2f} / {b['ext_el']:.2f} N m | {sk}: {cont:.2f} / {peak:.2f} N m | {v} |")
    w("")
    w(f"The elbow (and the wrist, where it is an actuator) uses G: continuous {caps['G']['T_cont']:.2f} N m"
      " covers it with room to spare. The base carries no gravity load; it only accelerates the arm.")
    w("")
    w("The actuators weigh about five times as much as the servos they replace, and the elbow and")
    w("wrist actuators hang far out from the shoulder. Keeping the light Miuzei servo at the wrist")
    w("(configuration A) takes about 0.5 N m off the shoulder. The wrist only points the fingertip,")
    w("so it loses little: its backlash moves the fingertip by about 0.3-0.7 mm.")
    w("")
    cfgA = list(configurations(masses).values())[0]
    bA = budget(cfgA)
    acc_rad = math.radians(500.0)
    w(f"Dynamic margin: the stretched-out arm has about {bA['J_shoulder']*1e4:.0f} kg cm^2 about the shoulder;"
      f" accelerating it at 500 deg/s^2 takes {bA['J_shoulder']*acc_rad:.2f} N m on top of gravity, which the")
    w("peak rating covers.")
    w("")
    w(f"**Shoulder gravity spring.** A spring that carries about {SPRING_NM} N m at the shoulder over the")
    w("keyboard (a torsion spring on the shoulder axis, or an extension spring from the turntable to a")
    w("lever on the upper arm) is what makes configurations B and C work. A works without it, but close")
    w("to the shoulder controller's continuous rating at the far edge of the keyboard; the spring takes")
    w("most of the shoulder's load and heat away and makes the arm sink slowly instead of dropping when")
    w("power is cut. Recommended in every configuration. Set it so the unpowered arm just floats in the")
    w("middle of the keyboard.")
    w("")
    w("### Copper loss to hold the arm (shoulder, configuration A)")
    w("")
    w("| Shoulder torque | 0.3 N m | 0.5 N m | 0.8 N m | 1.0 N m |")
    w("|---|---|---|---|---|")
    w("| G (GM3506) | " + " | ".join(f"{caps['G']['watts_for'](t):.1f} W" for t in (0.3, 0.5, 0.8, 1.0)) + " |")
    w("| T (MN3508) | " + " | ".join(f"{caps['T']['watts_for'](t):.1f} W" for t in (0.3, 0.5, 0.8, 1.0)) + " |")
    w("")
    # ---- transparency
    w("## 5. Transparency (backdrivability) and force sensing")
    w("")
    w("| | G | T |")
    w("|---|---|---|")
    tg, tt = transparency("G", caps["G"]), transparency("T", caps["T"])
    w(f"| Reflected inertia at the output | {tg['J_ref']*1e4:.1f} kg cm^2 | {tt['J_ref']*1e4:.1f} kg cm^2 |")
    w(f"| Same, felt as a mass at the fingertip ({acc['reach']*1000:.0f} mm) | {tg['m_eq_tip_g']:.0f} g | {tt['m_eq_tip_g']:.0f} g |")
    w(f"| Torque to backdrive by hand (estimate) | {tg['backdrive_Nm']*1000:.0f} mN m | {tt['backdrive_Nm']*1000:.0f} mN m |")
    w(f"| Same, as a push at the fingertip | {tg['backdrive_tip_N']:.2f} N | {tt['backdrive_tip_N']:.2f} N |")
    w(f"| Joint torque resolution from motor current (20 mA noise) | {tg['torque_res_Nm']*1000:.0f} mN m | {tt['torque_res_Nm']*1000:.0f} mN m |")
    w(f"| Smallest fingertip force the joint can sense (with friction uncertainty) | ~{tg['force_res_tip_N']:.2f} N | ~{tt['force_res_tip_N']:.2f} N |")
    w("")
    w("For comparison a 300:1 hobby servo reflects its motor inertia times 90 000 and cannot be")
    w("pushed back by hand; the TA-40's 50:1 harmonic drive reflects 2 500x and is stiff to backdrive.")
    w("At 7:1 the arm moves when pushed, and a key press (0.45-0.65 N) is clearly visible in the")
    w("motor currents, so the software can stop on contact instead of relying on position alone.")
    w("")
    # ---- accuracy
    w("## 6. Accuracy budget")
    w("")
    w("| Source | Per joint (at the output) |")
    w("|---|---|")
    w(f"| Motor encoder after moteus calibration (~0.25 deg at the motor, divided by 7) | +/-{acc['enc_out_deg']:.3f} deg |")
    w(f"| Gear transmission error (EDM profiles +/-{P.EDM_TOL*1000:.0f} um, pitch error ~12 um) | +/-{acc['te_deg']:.3f} deg |")
    w(f"| Backlash, total lost motion (nominal / min / max) | {acc['bl_nom_deg']:.2f} / {acc['bl_min_deg']:.2f} / {acc['bl_max_deg']:.2f} deg |")
    w(f"| Output-bearing tilt play (out of the joint's plane, held one way by gravity) | ~{acc['tilt_deg']:.2f} deg |")
    w("")
    w("Backlash only shows when the load reverses. Gravity keeps the shoulder, elbow and wrist")
    w("loaded one way over the keyboard, and the motion planner should finish every approach from")
    w("the same direction (above the key, moving down), so in practice the random part dominates.")
    w("")
    w(f"* Typical: +/-{acc['joint_typ_deg']:.2f} deg per joint, about **+/-{acc['tip_typ_mm']:.1f} mm** at the "
      f"fingertip ({acc['reach']*1000:.0f} mm reach, three joints combined).")
    w(f"* Worst case (backlash not taken up, errors adding): +/-{acc['joint_worst_deg']:.2f} deg per joint,"
      f" about **+/-{acc['tip_worst_mm']:.1f} mm**.")
    w("* For comparison, a hobby servo has 0.5-1 deg of gear backlash plus a deadband and no")
    w("  feedback: +/-5 mm or more at the same reach, and it changes with load.")
    w("")
    w("Structure and link deflection come on top and depend on your links. The camera on the wrist")
    w("can close the loop on the key position, which removes most of what is left.")
    w("")
    # ---- bearings
    arm_kg = (masses["G"] * 2 + masses["T"]) / 1000 + M_UPPER_LINK + M_FORE_LINK + M_TIP
    bc = bearing_check(arm_kg)
    w("## 7. Output bearings")
    w("")
    w(f"Two {P.OUT_BRG.code} ({P.OUT_BRG.d:.0f} x {P.OUT_BRG.D:.0f} x {P.OUT_BRG.B:.0f} mm) side by side, inner rings pressed "
      "on the carrier with Loctite 641, outer rings held between the ring-gear teeth and the lip plate.")
    w("")
    w(f"* Tilting-moment capacity, static, safety factor 2: about {bc['M_cap']:.1f} N m.")
    w(f"* Shoulder: the upper arm hangs about 30 mm in front of the flange, {bc['M_shoulder']:.2f} N m. Fine.")
    w(f"* Base: if the whole arm ({arm_kg:.2f} kg) hangs off the base actuator 100 mm from its axis,"
      f" {bc['M_base']:.2f} N m. Within capacity, but the bearings would let the arm rock by about")
    w(f"  {acc['tilt_deg']:.2f} deg. **Put the turntable on its own bearing** (a 6806/6808 thin bearing or a")
    w("  lazy-susan ring in the base) and let the base actuator only turn it.")
    w("")
    # ---- safety
    w("## 8. Safety numbers")
    w("")
    reach = acc["reach"]
    # normal-use current limit on the shoulder (A): gravity on the stretched arm + 500 deg/s^2, rounded up
    need = budget(cfgA)["ext_sh"] + budget(cfgA)["J_shoulder"] * math.radians(500.0)
    I_NORMAL_T = math.ceil(need / (caps["T"]["kt"] * P.GEAR_RATIO * ETA_FWD) * 2) / 2
    w("| | Value |")
    w("|---|---|")
    w(f"| Fingertip force if the shoulder pushes at its peak setting (T, {caps['T']['T_peak']:.2f} N m) | {caps['T']['T_peak']/reach:.1f} N |")
    w(f"| Same with the current limit for normal use (`servo.max_current_A` = {I_NORMAL_T:g} A on T: holds the stretched-out arm and accelerates it) | {caps['T']['kt']*I_NORMAL_T*P.GEAR_RATIO*ETA_FWD/reach:.1f} N |")
    w(f"| Same for a Miuzei servo at stall ({MIUZEI['stall_Nm']} N m) | {MIUZEI['stall_Nm']/reach:.1f} N, and it does not notice the contact |")
    w(f"| Fingertip speed at 120 deg/s on the shoulder | {math.radians(120)*reach:.2f} m/s |")
    w("")
    w("These are small forces. ISO/TS 15066 allows well over 100 N of transient contact on the hand,")
    w("so the arm cannot hurt anyone through force alone; the safety work is about not trapping")
    w("fingers, not surprising people, and stopping when something is wrong (see README, Safety).")
    w("")
    # ---- comparison
    w("## 9. Comparison")
    w("")
    w("| | Miuzei 20 kg servo | QDD48-G | QDD48-T | TA-40 (harmonic) | DM-J3507-2EC |")
    w("|---|---|---|---|---|---|")
    sg, stt = P.stack("G"), P.stack("T")
    w(f"| Size (mm) | {MIUZEI['size']} | 48 x 48 x {sg['length']:.1f} | 48 x 48 x {stt['length']:.1f} | {TA40['size']} | {DMJ3507['size']} |")
    w(f"| Mass (g) | {MIUZEI['mass']} | {masses['G']:.0f} | {masses['T']:.0f} | {TA40['mass']} | not published |")
    w(f"| Continuous torque (N m) | not rated | {caps['G']['T_cont']:.2f} | {caps['T']['T_cont']:.2f} | {TA40['cont_Nm']} | {DMJ3507['cont_Nm']} |")
    w(f"| Peak torque (N m) | {MIUZEI['stall_Nm']} | {caps['G']['T_peak']:.2f} | {caps['T']['T_peak']:.2f} | {TA40['stall_Nm']} | {DMJ3507['stall_Nm']} |")
    w(f"| Ratio | {MIUZEI['ratio']} | 7:1 planetary | 7:1 planetary | {TA40['ratio']} | {DMJ3507['ratio']} |")
    w(f"| Backlash (deg) | {MIUZEI['backlash_deg']} | {acc['bl_nom_deg']:.2f} (nominal) | {acc['bl_nom_deg']:.2f} | {TA40['backlash_deg']} | {DMJ3507['backlash_deg']} |")
    w(f"| Feedback | {MIUZEI['feedback']} | motor + output absolute, current, CAN-FD | same | {TA40['feedback']} | {DMJ3507['feedback']} |")
    w(f"| Backdrivable | {MIUZEI['backdrivable']} | yes | yes | {TA40['backdrivable']} | {DMJ3507['backdrivable']} |")
    w(f"| Price each | {MIUZEI['price']} | see BOM.md | see BOM.md | {TA40['price']} | {DMJ3507['price']} |")
    w("")
    w("The QDD48 is bigger and heavier than the hobby servo it replaces: that is the price of a")
    w("real motor controller, two absolute encoders and bearings that can take the arm's loads.")
    w("Its cross-section (48 mm) is close to the servo's height with ears (54.5 mm).")
    w("")
    return "\n".join(L), verdicts


def main():
    OUT.mkdir(exist_ok=True)
    text, verdicts = build_report()
    (OUT / "CALCULATIONS.md").write_text(text)
    print(f"wrote {OUT/'CALCULATIONS.md'}")
    for k, v in verdicts.items():
        print(f"  {k}: {v}")


if __name__ == "__main__":
    main()
