"""Bill of materials for the QDD48 actuators; writes ../BOM.md, ../bom_ots.csv, ../bom_mts.csv.

Run:  python bom.py        (after cad.py, which writes ../manufacturing/parts.json)

What is here and what comes from elsewhere
------------------------------------------
* Bought (OTS) parts, their links and prices: the tables below. Motors, bearings and
  screws are read from params.py, so the quantities follow the design.
* Made (MTS) parts: ../manufacturing/parts.json (written by cad.py) plus the drawings,
  DXF profiles and STL files found in ../manufacturing.
* Prices are US dollars before shipping and tax, from the listings found in December 2026.
  A price with est=True is my estimate, not a listing. The made-part prices are all
  estimates for an online machining service in China at the quantities of one arm;
  replace them with your quotes (MTS_EST below) and run this again.
"""
from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import params as P

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
MFG = ROOT / "manufacturing"
PRICE_DATE = "December 2026"

# How many of each actuator variant an arm uses. "A" is the recommended configuration
# (CALCULATIONS.md, section 4); "C" is the budget one (all G, needs the shoulder spring).
CONFIGS = {
    "A": dict(G=2, T=1, text="QDD48-G at the base and elbow, QDD48-T at the shoulder, "
                             "your Miuzei servo stays at the wrist"),
    "C": dict(G=3, T=0, text="QDD48-G at the base, shoulder and elbow, Miuzei servo at the wrist, "
                             "0.5 N m gravity spring at the shoulder"),
}
MAIN = "A"


@dataclass
class Item:
    id: str
    item: str
    spec: str
    per: dict = field(default_factory=dict)   # quantity per actuator, by variant
    once: int = 0                             # quantity per arm, whatever the actuators
    pack: int = 1                             # pieces you get for one price
    usd: tuple = (0.0, 0.0)                   # price for one pack: low, high
    est: bool = False                         # price is an estimate, not a listing
    links: tuple = ()                         # (label, url)
    notes: str = ""
    kit_covers: int = 0                       # pieces the moteus-c1 developer kit already supplies
    group: str = "actuator"                   # actuator, screws, system, consumable, alternative

    def need(self, cfg: dict) -> int:
        n = sum(self.per.get(v, 0) * cfg.get(v, 0) for v in ("G", "T")) + self.once
        return max(0, n - self.kit_covers)

    def packs(self, cfg: dict) -> int:
        return math.ceil(self.need(cfg) / self.pack) if self.need(cfg) else 0

    def cost(self, cfg: dict) -> tuple:
        k = self.packs(cfg)
        return (k * self.usd[0], k * self.usd[1])

    def share(self, v: str) -> tuple:
        """Cost of what one actuator of variant v uses (pieces x price per piece)."""
        q = self.per.get(v, 0)
        return (q * self.usd[0] / self.pack, q * self.usd[1] / self.pack)


GM, MN = P.GM3506, P.MN3508
MJ = "https://mjbots.com/products/"
RD = "https://reach.dog/shop/mjbots-robotic-systems/products/"
MJBLOG = "https://blog-575.pages.dev/"      # mirror of the mjbots blog that search engines index

# ---------------------------------------------------------------------------
# Bought parts, per actuator
# ---------------------------------------------------------------------------
ACTUATOR = [
    Item("O1", f"Motor, {GM.name} (QDD48-G)", "hollow shaft, 22 poles, 5.6 ohm line to line; the plain "
         "version (if yours has the AS5048A encoder board fitted, take it off)",
         per=dict(G=1), usd=GM.price_usd, links=(("iFlight", GM.links[0]), ("iFlight EU", GM.links[1]))),
    Item("O2", f"Motor, {MN.name} (QDD48-T)", "KV380, 14 poles, 4 x M3 on a 25 mm circle",
         per=dict(T=1), usd=MN.price_usd, links=(("T-Motor", MN.links[0]), ("GetFPV", MN.links[1]))),
    Item("O3", "Motor controller, mjbots moteus-c1", "38 x 38 mm, 10-51 V, 20 A peak / 5 A continuous "
         "(uncooled), CAN-FD, on-board magnetic encoder, AUX2 port for the MA600",
         per=dict(G=1, T=1), usd=(69, 69), kit_covers=1,
         links=(("mjbots", MJ + "moteus-c1"), ("reach.dog", RD + "moteus-c1")),
         notes="Each comes with one XT30 plug and one PH3 housing with crimps. One of them is in the "
               "developer kit (S1)."),
    Item("O4", "Output encoder, mjbots MA600 breakout", "MagAlpha MA600 off-axis angle sensor, with a "
         "150 mm GH6-to-GH7 cable to the c1's AUX2 port",
         per=dict(G=1, T=1), usd=(24, 24),
         links=(("mjbots", MJ + "ma600-breakout"), ("reach.dog", RD + "ma600-breakout"),
                ("setup guide", MJBLOG + "2025/02/27/configuring-an-off-axis-ma600-encoder-with-moteus")),
         notes="The small disc magnet that comes with it is not used here."),
    Item("O5", "Ring magnet for the output encoder", f"{P.RING_MAGNET['OD']:g} x {P.RING_MAGNET['ID']:g} x "
         f"{P.RING_MAGNET['T']:g} mm, NdFeB, diametrically magnetised (the mjbots off-axis magnet)",
         per=dict(G=1, T=1), usd=(15, 25), est=True,
         links=(("mjbots store", "https://mjbots.com/"), ("mjbots blog: magnet sizes", MJBLOG + "tags/magnet")),
         notes="Brittle: do not let it snap onto steel. I found no other stock source in this size; "
               "a custom ring from a magnet maker is the fallback."),
    Item("O6", "Motor encoder magnet", f"{P.C1_MAGNET['d']:g} x {P.C1_MAGNET['t']:g} mm disc, NdFeB, "
         "diametrically magnetised; N35SH (high temperature) preferred",
         per=dict(G=1, T=1), usd=(0.4, 2.0),
         links=(("Digi-Key 9049 (N35SH)", "https://www.digikey.com/en/products/detail/radial-magnets-inc/9049/6030786"),
                ("Digi-Key 8995 (N35)", "https://www.digikey.com/en/products/detail/radial-magnets-inc/8995/5126077")),
         notes="The standard magnet for on-axis encoder chips; buy a few spares."),
    Item("O7", f"Output bearing {P.OUT_BRG.code}", f"{P.OUT_BRG.d:g} x {P.OUT_BRG.D:g} x {P.OUT_BRG.B:g} mm "
         "thin-section deep-groove ball bearing, shielded",
         per=dict(G=P.N_OUT_BRG, T=P.N_OUT_BRG), usd=(4, 20),
         links=(("VXB", "https://vxb.com/products/6706zz-thin-section-ball-bearing-30x37x4"),
                ("Simply Bearings", "https://www.simplybearings.co.uk/products/61706-2z-eu"),
                ("McMaster", "https://mcmaster.com/products/bearings/bearing-trade-number~6706")),
         notes="Radial play adds to the output tilt (CALCULATIONS.md section 6): prefer a named brand "
               "or P5 / C2 clearance."),
    Item("O8", f"Planet bearing {P.PLANET_BRG.code}", f"{P.PLANET_BRG.d:g} x {P.PLANET_BRG.D:g} x "
         f"{P.PLANET_BRG.B:g} mm miniature ball bearing, shielded",
         per=dict(G=P.N_PLANETS * P.N_PLANET_BRG, T=P.N_PLANETS * P.N_PLANET_BRG), pack=10, usd=(10, 17),
         links=(("minibearings", "https://minibearings.com/products/4x8x3-bearings-mr84azzseco"),
                ("Newegg", "https://www.newegg.com/p/325-003X-01573")),
         notes="Price is for a pack of 10."),
    Item("O9", "Needle roller 4 x 13.8 (planet pins)", "ISO 3096 / DIN 5402, grade G2, ground and hardened "
         "(INA NRB-4X13.80 or equal)",
         per=dict(G=P.N_PLANETS, T=P.N_PLANETS), usd=(0.94, 1.5),
         links=(("123bearing (INA)", "https://www.123bearing.com/accessories/balls-needles/needles/nrb-4x13.80-ina"),
                ("Lily Bearing", "https://www.lily-bearing.com/products/rn-4x13-8-bf-g2/")),
         notes="The MR84 inner rings slide onto these; do not substitute an unground pin."),
    Item("O10", "Dowel pin 3 m6 x 8", "ISO 8734 / DIN 6325, hardened and ground",
         per=dict(G=1, T=1), pack=25, usd=(6, 15), est=True,
         links=(("Zoro (100 pack)", "https://www.zoro.com/zoro-select-standard-dowel-pin-3-mm-nominal-dia-8-mm-l-steel-100-pk-m390800300008/i/G0416665"),
                ("Fusion Fixings (UK)", "https://www.fusionfixings.co.uk/products/m3-x-8mm-dowel-pin-hard-ground-din-6325")),
         notes="Torque key between the output plate and the carrier."),
]

# Screws: quantities from params.FASTENERS, links by kind. Price per 10 (Accu sells from 1 piece).
# One listing per standard and size found; a screw links to the listing of its own size and
# length if there is one, else to the nearest one in the same series (pick the size there).
SCREW_LINKS = {
    "ISO 10642": (("M2.5 x 8", "https://accu-components.com/us/countersunk-socket-head-screws/5415-SSK-M2-5-8-A2"),
                  ("M2 x 5", "https://accu-components.com/us/countersunk-socket-head-screws/5405-SSK-M2-5-A2")),
    "ISO 7380": (("M2 x 4", "https://accu-components.com/us/socket-button-screws/8081-SSB-M2-4-A2"),
                 ("M2 x 5", "https://accu-components.com/us/socket-button-screws/8082-SSB-M2-5-A2")),
    "ISO 4762": (("M2.5 x 20", "https://accu-components.com/us/metric-cap-head-screws/2789-SSC-M2-5-20-A2"),),
    "ISO 7045": (("M2 x 3", "https://accu-components.com/us/phillips-pan-head-screws/65514-SIP-M2-3-A4"),
                 ("M2 x 3, Zoro 50 pack", "https://www.zoro.com/zoro-select-m2-040-x-3-mm-phillips-pan-machine-screw-plain-18-8-stainless-steel-50-pk-mppx02003-050p1/i/G2508825/")),
    "DIN 7984": (("M3 x 5", "https://accu-components.com/us/low-head-cap-screws/8720-SSCL-M3-5-A2"),
                 ("M3 x 10", "https://accu-components.com/us/low-head-cap-screws/8723-SSCL-M3-10-A2")),
}


def screw_links(item: str, std: str) -> tuple:
    size = item.split(" ")[0]                       # M2.5
    size_len = " ".join(item.split(" ")[:3])        # M2.5 x 12
    cands = SCREW_LINKS.get(std, ())
    exact = [c for c in cands if c[0].startswith(size_len)]
    same = [c for c in cands if c[0].split(" ")[0] == size]
    pick = exact or same[:1] or cands[:1]
    out = []
    for label, url in pick:
        if label.startswith(size_len):
            out.append((f"Accu {label}" if "Zoro" not in label else label, url))
        else:
            out.append((f"Accu {label.split(',')[0]} (same series: pick {size_len})", url))
    return tuple(out)
SCREW_PRICE_10 = (2.0, 5.0)


def screw_items() -> list[Item]:
    out = []
    for i, f in enumerate(x for x in P.FASTENERS if not x["item"].startswith(("Dowel", "Needle"))):
        std = next((k for k in SCREW_LINKS if k in f["item"]), None)
        per = {v: f["qty"] for v in f["variants"]}
        out.append(Item(f"F{i + 1}", f["item"].split(",")[0], ", ".join(f["item"].split(", ")[1:]),
                        per=per, pack=10, usd=SCREW_PRICE_10, est=True, group="screws",
                        links=screw_links(f["item"], std), notes=f["where"]))
    return out


# ---------------------------------------------------------------------------
# Once per arm: electronics, wiring, safety
# ---------------------------------------------------------------------------
SYSTEM = [
    Item("S1", "mjbots moteus-c1 developer kit", "a moteus-c1, the mjcanfd-usb-1x USB to CAN-FD adapter, "
         "a 24 V 5 A power supply with an XT30 plug, a PH3 cable, an mj5208 test motor and a desk stand",
         once=1, usd=(149, 149), group="system",
         links=(("mjbots", MJ + "moteus-c1-developer-kit"), ("reach.dog", RD + "moteus-c1-developer-kit")),
         notes="The cheapest way to get the adapter and the supply, and a bench set to learn moteus on "
               "before the actuators exist. Its c1 is one of the three. Contents per the mjbots blog and "
               "dealer listings; check the product page."),
    Item("S2", "CAN cables, JST PH3", "pre-made PH3 to PH3 CAN-FD jumpers (several lengths), or crimp your own",
         once=3, usd=(3, 6), est=True, group="system",
         links=(("mjbots blog: PH3 cables and junction boards",
                 MJBLOG + "2024/03/22/external-daisy-chain-boards-and-new-ph3-cable-lengths"),),
         notes="Adapter to the first c1, then on to the next (through a PH3 junction board if your c1 "
               "has a single CAN connector)."),
    Item("S3", "CAN terminator, 120 ohm, JST PH3", "for the far end of the bus (the USB adapter terminates "
         "its own end)", once=1, usd=(3, 6), est=True, group="system",
         links=(("moteus electrical setup", "https://mjbots.github.io/moteus/guides/electrical-setup"),),
         notes="Or crimp a 120 ohm resistor into one of the spare PH3 housings."),
    Item("S4", "Power wiring", "XT30 plugs and sockets, 18 AWG silicone wire, or the mjbots XT30 junction "
         "board", once=1, usd=(10, 20), est=True, group="system",
         links=(("mjbots blog: junction boards", MJBLOG + "tags/connectors"),),
         notes="Star from the supply (through the e-stop) to the three c1s. Never plug or unplug an XT30 "
               "with power on."),
    Item("S5", "Emergency stop switch", "22 mm twist-release mushroom button, 1 NC contact rated >= 10 A, "
         "in a small box; wired in series with the 24 V line", once=1, usd=(9, 30), est=True, group="system",
         links=(("Walmart (budget)", "https://www.walmart.com/c/kp/mushroom-stop-button"),
                ("Zoro (Dayton 1NC)", "https://www.zoro.com/dayton-emergency-stop-push-button-22-mm-1nc-red-30g257/i/G4982871/")),
         notes="Cuts power to the actuators; the arm then sinks (with the spring) or drops (without)."),
]
ALTERNATIVES = [
    Item("S1a", "mjbots mjcanfd-usb-1x (without the kit)", "USB-C to CAN-FD, JST PH3, termination built in",
         usd=(39, 39), group="alternative", links=(("reach.dog", RD + "mjcanfd-usb-1x"),),
         notes="Only if you skip the developer kit. The pi3hat does not fit a Raspberry Pi 5."),
    Item("S1b", "24 V power supply (without the kit)", "Mean Well GST120A24, 24 V 5 A desktop brick "
         "(or LRS-150-24 open frame, cheaper but needs mains wiring in a box)",
         usd=(13, 45), group="alternative",
         links=(("Jameco GST120A24", "https://www.jameco.com/z/GST120A24-R7B-MEAN-WELL-24-Volt-5-Amp-120-Watt-3-Wire-Regulated-Switching-Desktop-Power-Adapter-DIN4-Plug-Level-VI_2223611.html"),
                ("TRC LRS-150-24", "https://trcelectronics.com/products/mean-well-lrs-150-24")),
         notes="Only if you skip the developer kit."),
]

# ---------------------------------------------------------------------------
# Adhesives and grease
# ---------------------------------------------------------------------------
LOCTITE_USES = {k.split(" (")[0]: (k, w) for k, w in P.ADHESIVES}
CONSUMABLES = [
    Item("C1", "Loctite 638, 10 ml", LOCTITE_USES["Loctite 638"][0].split(" (")[1].rstrip(")"),
         once=1, usd=(15, 25), est=True, group="consumable",
         links=(("RS", "https://ph.rs-online.com/web/p/retaining-compounds/8211425"),),
         notes=LOCTITE_USES["Loctite 638"][1]),
    Item("C2", "Loctite 641, 10 ml", LOCTITE_USES["Loctite 641"][0].split(" (")[1].rstrip(")"),
         once=1, usd=(20, 30), est=True, group="consumable",
         links=(("element14", "https://au.element14.com/c/chemicals-adhesives/adhesives-glues/threadlock-retaining-compounds"),),
         notes=LOCTITE_USES["Loctite 641"][1]),
    Item("C3", "Loctite 648, 10 ml", LOCTITE_USES["Loctite 648"][0].split(" (")[1].rstrip(")"),
         once=1, usd=(20, 35), est=True, group="consumable",
         links=(("element14", "https://au.element14.com/c/chemicals-adhesives/adhesives-glues/threadlock-retaining-compounds"),),
         notes=LOCTITE_USES["Loctite 648"][1] + " (Loctite 638 does this job too; see section 7)"),
    Item("C4", "Loctite 243, 10 ml", LOCTITE_USES["Loctite 243"][0].split(" (")[1].rstrip(")"),
         once=1, usd=(12, 18), group="consumable",
         links=(("RS", "https://uk.rs-online.com/web/p/thread-lock/0693848"),),
         notes=LOCTITE_USES["Loctite 243"][1]),
    Item("C5", "Gear grease, Super Lube 21030 (3 oz)", "synthetic grease with PTFE, NLGI 2",
         once=1, usd=(8, 14), group="consumable",
         links=(("Home Depot", "https://homedepot.com/p/Super-Lube-3-oz-Tube-Synthetic-Grease-with-Syncolon-PTFE-21030/202932687"),
                ("Zoro", "https://zoro.com/super-lube-grease-syn-3oz-21030/i/G900541754")),
         notes="A thin film on the teeth and planet pins; too much adds drag (README, Assembly)."),
]

# ---------------------------------------------------------------------------
# Made parts: price estimates, USD each (online CNC / EDM service in China, quantities of one arm).
# Replace with your quotes.
# ---------------------------------------------------------------------------
MTS_EST = {
    "101": (45, 100),    # 6061, 3+ set-ups, H7 bore, g6 spigot, anodized
    "102": (70, 160),    # 7075 blank plus wire-EDM internal teeth (the most expensive part)
    "103": (3, 10),      # laser-cut 1 mm stainless
    "104": (1, 6),       # printed
    "105": (1, 6),       # printed
    "201": (20, 50),
    "202": (10, 30),
    "203": (12, 30),
    "204": (12, 30),     # wire EDM, 17-4PH H900, each (three per actuator)
    "205": (25, 60),     # wire-EDM teeth on a rod, then turned
    "206": (10, 25),
    "207": (5, 15),
    "901": (20, 45),
    "902": (2, 20),      # printed PA12 at the low end, turned aluminium at the high end
}
PROCESS_SHOPS = {
    "cnc": ("CNC machining", (("JLCCNC", "https://jlccnc.com/"), ("PCBWay", "https://www.pcbway.com/rapid-prototyping/"),
                              ("Xometry (US)", "https://www.xometry.com/"))),
    "edm": ("Wire EDM", (("JLCCNC EDM", "https://jlccnc.com/cnc-machining-service/edm"),
                         ("RapidDirect", "https://www.rapiddirect.com/services/wire-edm/"),
                         ("Xometry (US)", "https://www.xometry.com/capabilities/wire-edm-machining/"))),
    "sheet": ("Laser cutting", (("SendCutSend (US)", "https://sendcutsend.com/"), ("JLCCNC", "https://jlccnc.com/"))),
    "print": ("3-D printing", (("your printer", ""), ("JLC3DP", "https://jlc3dp.com/"))),
}

# Buying instead of building (section 8)
DM_J3507 = dict(
    price=(89, 161),
    links=(("Foxtech ($89)", "https://store.foxtech.com/dm-j3507-2ec-24v-mit-driven-brushless-servo-joint-motor"),
           ("Robotics Center ($120)", "https://www.roboticscenter.ai/store/product/damiao-dm-j3507-2ec"),
           ("OpenELAB ($146-161)", "https://openelab.com/products/damiao-brushless-servo-dm-j3507")),
)


# ---------------------------------------------------------------------------
def money(lo, hi=None, star=False):
    hi = lo if hi is None else hi
    cents = any(abs(x - round(x)) > 0.004 for x in (lo, hi)) and hi < 10
    f = (lambda x: f"${x:.2f}") if cents else (lambda x: f"${x:,.0f}")
    s = f(lo) if abs(hi - lo) < 0.005 else f"{f(lo)}-{f(hi)[1:]}"
    return s + ("*" if star else "")


def links_md(links):
    return ", ".join(f"[{a}]({u})" if u else a for a, u in links)


def add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def load_parts() -> dict:
    f = MFG / "parts.json"
    if not f.exists():
        raise SystemExit("manufacturing/parts.json is missing: run python cad.py first")
    return json.loads(f.read_text())


def part_files(pn: str, info: dict) -> dict:
    """STEP, drawing, profile DXF and STL for a part number like QDD48-205G."""
    key = pn.split("-")[1]                     # 205G
    base = key.rstrip("GT")                    # 205
    files = dict(step=[f for f in info["files"] if f.startswith("step/")],
                 stl=[f for f in info["files"] if f.startswith("stl/") and "/prototype/" not in f],
                 proto=[f for f in info["files"] if "/prototype/" in f])
    pdf = sorted((MFG / "drawings").glob(f"QDD48-{key}_*.pdf")) or sorted((MFG / "drawings").glob(f"QDD48-{base}_*.pdf"))
    files["pdf"] = [f"drawings/{p.name}" for p in pdf]
    dxf = sorted((MFG / "gears").glob(f"QDD48-{base}_*.dxf")) + sorted((MFG / "dxf").glob(f"QDD48-{base}_*.dxf"))
    files["dxf"] = [f"{p.parent.name}/{p.name}" for p in dxf]
    return files


def process_kind(info: dict) -> list[str]:
    p = info["process"].lower()
    kinds = []
    if "print" in p:
        kinds.append("print")
    if "cnc" in p or "turning" in p or "milling" in p:
        kinds.append("cnc")
    if "edm" in p:
        kinds.append("edm")
    if "laser" in p or "waterjet" in p:
        kinds.append("sheet")
    return kinds


def mts_rows(parts: dict, cfg: dict) -> list[dict]:
    rows = []
    for pn, info in parts.items():
        key = pn.split("-")[1]
        base = key.rstrip("GT")
        var = key[-1] if key[-1] in "GT" else ""
        tool = base.startswith("9")
        q = info["qty"]
        per = {v: (q if (var in ("", v)) and not tool else 0) for v in ("G", "T")}
        qty_cfg = 1 if tool else sum(per[v] * cfg[v] for v in ("G", "T"))
        lo, hi = MTS_EST[base]
        rows.append(dict(pn=pn, info=info, per=per, tool=tool, qty=qty_cfg, est=(lo, hi),
                         total=(qty_cfg * lo, qty_cfg * hi), files=part_files(pn, info),
                         kinds=process_kind(info)))
    return rows


def totals(cfg: dict, parts: dict) -> dict:
    screws = screw_items()
    t = {}
    t["ots_act"] = (0.0, 0.0)
    for it in ACTUATOR + screws:
        t["ots_act"] = add(t["ots_act"], it.cost(cfg))
    t["system"] = (0.0, 0.0)
    for it in SYSTEM:
        t["system"] = add(t["system"], it.cost(cfg))
    t["consumable"] = (0.0, 0.0)
    for it in CONSUMABLES:
        t["consumable"] = add(t["consumable"], it.cost(cfg))
    rows = mts_rows(parts, cfg)
    t["mts"] = (0.0, 0.0)
    t["tools"] = (0.0, 0.0)
    for r in rows:
        k = "tools" if r["tool"] else "mts"
        t[k] = add(t[k], r["total"])
    t["total"] = (0.0, 0.0)
    for k in ("ots_act", "system", "consumable", "mts", "tools"):
        t["total"] = add(t["total"], t[k])
    return t


def per_actuator(v: str, parts: dict) -> dict:
    ots = (0.0, 0.0)
    for it in ACTUATOR + screw_items():
        ots = add(ots, it.share(v))
    mts = (0.0, 0.0)
    for r in mts_rows(parts, dict(G=1 if v == "G" else 0, T=1 if v == "T" else 0)):
        if not r["tool"]:
            mts = add(mts, r["total"])
    return dict(ots=ots, mts=mts, total=add(ots, mts))


# ---------------------------------------------------------------------------
def write_csv(parts: dict):
    cfg = CONFIGS[MAIN]
    with open(ROOT / "bom_ots.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["id", "group", "item", "spec", "qty_per_G", "qty_per_T", "qty_once_per_arm",
                    f"buy_qty_config_{MAIN}", "pack_size", "price_per_pack_usd_low", "price_per_pack_usd_high",
                    "price_is_estimate", f"total_config_{MAIN}_usd_low", f"total_config_{MAIN}_usd_high",
                    "link_1", "link_2", "link_3", "notes"])
        for it in ACTUATOR + screw_items() + SYSTEM + CONSUMABLES + ALTERNATIVES:
            lk = [u for _, u in it.links][:3] + [""] * (3 - len(it.links[:3]))
            buy = it.packs(cfg) * it.pack if it.group != "alternative" else 0
            c = it.cost(cfg) if it.group != "alternative" else (0, 0)
            w.writerow([it.id, it.group, it.item, it.spec, it.per.get("G", 0), it.per.get("T", 0), it.once,
                        buy, it.pack, f"{it.usd[0]:.2f}", f"{it.usd[1]:.2f}", "yes" if it.est else "no",
                        f"{c[0]:.2f}", f"{c[1]:.2f}", *lk, it.notes])
    with open(ROOT / "bom_mts.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["part", "name", "qty_per_G", "qty_per_T", f"qty_config_{MAIN}", "material", "process",
                    "finish", "step_file", "drawing_pdf", "profile_dxf", "stl_file", "prototype_stl",
                    "est_each_usd_low", "est_each_usd_high", f"est_total_config_{MAIN}_usd_low",
                    f"est_total_config_{MAIN}_usd_high", "notes"])
        for r in mts_rows(parts, cfg):
            i, f = r["info"], r["files"]
            w.writerow([r["pn"], i["title"], r["per"]["G"], r["per"]["T"], r["qty"], i["material"],
                        i["process"], i["finish"], ";".join(f["step"]), ";".join(f["pdf"]), ";".join(f["dxf"]),
                        ";".join(f["stl"]), ";".join(f["proto"]), f"{r['est'][0]:.0f}", f"{r['est'][1]:.0f}",
                        f"{r['total'][0]:.0f}", f"{r['total'][1]:.0f}",
                        (i["notes"] + (" Assembly tool, one per workshop." if r["tool"] else "")).strip()])


def write_md(parts: dict) -> str:
    L = []
    w = L.append
    cfg = CONFIGS[MAIN]
    tA = totals(cfg, parts)
    tC = totals(CONFIGS["C"], parts)
    pa = {v: per_actuator(v, parts) for v in ("G", "T")}
    screws = screw_items()

    w("# QDD48 bill of materials")
    w("")
    w("Generated by `design/bom.py` from `design/params.py`, `manufacturing/parts.json` and the price list")
    w("in bom.py. Do not edit by hand: change those and run `python build_all.py`.")
    w("")
    w("What you buy (**OTS**, off the shelf) and what you have made (**MTS**, made to spec) for the QDD48")
    w("actuators, with links, quantities and costs. The same lists as spreadsheets:")
    w("[bom_ots.csv](bom_ots.csv) and [bom_mts.csv](bom_mts.csv).")
    w("")
    w(f"Prices are US dollars before shipping and tax, from the listings found in {PRICE_DATE}; they move,")
    w("so check before you buy. **A price marked \\* is my estimate**, not a listing. All made-part prices")
    w("are estimates for an online machining service in China at the quantities of one arm, not quotes;")
    w("see section 6 for getting real ones.")
    w("")
    # ---- 1 summary
    w("## 1. Cost summary")
    w("")
    w(f"Configuration {MAIN} (recommended in [CALCULATIONS.md](calculations/CALCULATIONS.md), section 4): "
      f"{cfg['text']}.")
    w("")
    w("| | Configuration A | Configuration C (budget) |")
    w("|---|---|---|")
    rows = [("Bought parts in the actuators (motors, controllers, encoders, magnets, bearings, pins, screws)", "ots_act"),
            ("Electronics, wiring and e-stop, once per arm", "system"),
            ("Adhesives and grease", "consumable"),
            ("Made parts for the actuators\\*", "mts"),
            ("Assembly tools QDD48-901 and 902\\*", "tools")]
    for label, k in rows:
        w(f"| {label} | {money(*tA[k])} | {money(*tC[k])} |")
    w(f"| **Total** | **{money(*tA['total'])}** | **{money(*tC['total'])}** |")
    w("")
    w(f"Configuration C: {CONFIGS['C']['text']}. Three identical actuators, cheaper motors and better")
    w("transparency, but it depends on the shoulder spring (CALCULATIONS.md, section 4).")
    w("")
    w("One actuator, without the shared electronics, tools and adhesives:")
    w("")
    w("| | QDD48-G | QDD48-T |")
    w("|---|---|---|")
    w(f"| Bought parts | {money(*pa['G']['ots'])} | {money(*pa['T']['ots'])} |")
    w(f"| Made parts\\* | {money(*pa['G']['mts'])} | {money(*pa['T']['mts'])} |")
    w(f"| **Total** | **{money(*pa['G']['total'])}** | **{money(*pa['T']['total'])}** |")
    w("")
    share = [tA["mts"][i] / tA["total"][i] * 100 for i in (0, 1)]
    w(f"Machining is the largest share ({share[0]:.0f}-{share[1]:.0f} % of configuration {MAIN}), and the "
      "gear parts")
    w("(ring housing 102, planets 204, sun rod 205, all wire-EDM) are most of it. Section 7 lists where to cut.")
    w("For scale: a Miuzei servo costs $13-18; one TA-40 costs $448-646.")
    w("")
    # ---- 2 OTS per actuator
    w("## 2. Bought parts (OTS), per actuator")
    w("")
    w("| # | Part | Specification | Per G | Per T | Price | Buy from | Notes |")
    w("|---|---|---|---|---|---|---|---|")
    for it in ACTUATOR:
        price = money(*it.usd, star=it.est) + (f" per {it.pack}" if it.pack > 1 else "")
        w(f"| {it.id} | {it.item} | {it.spec} | {it.per.get('G', 0) or '-'} | {it.per.get('T', 0) or '-'} | "
          f"{price} | {links_md(it.links)} | {it.notes} |")
    w("")
    w("### Screws, per actuator")
    w("")
    w(f"Price \\*: about {money(*SCREW_PRICE_10)} per 10 (Accu also sells single pieces). Where no listing of the")
    w("exact size was found, the link goes to the same series: pick the size there.")
    w("")
    w("| # | Screw | Standard, material | Per G | Per T | Where it goes | Buy from |")
    w("|---|---|---|---|---|---|---|")
    for it in screws:
        w(f"| {it.id} | {it.item} | {it.spec} | {it.per.get('G', 0) or '-'} | {it.per.get('T', 0) or '-'} | "
          f"{it.notes} | {links_md(it.links)} |")
    w("")
    w("The dowel pin (O10) and needle rollers (O9) are in the table above.")
    w("")
    # ---- 3 system
    w("## 3. Once per arm: electronics, wiring, safety")
    w("")
    w("| # | Part | Specification | Qty | Price | Buy from | Notes |")
    w("|---|---|---|---|---|---|---|")
    for it in SYSTEM:
        w(f"| {it.id} | {it.item} | {it.spec} | {it.once} | {money(*it.usd, star=it.est)} | {links_md(it.links)} | "
          f"{it.notes} |")
    w("")
    w("If you skip the developer kit:")
    w("")
    w("| # | Part | Specification | Price | Buy from | Notes |")
    w("|---|---|---|---|---|---|")
    for it in ALTERNATIVES:
        w(f"| {it.id} | {it.item} | {it.spec} | {money(*it.usd, star=it.est)} | {links_md(it.links)} | {it.notes} |")
    w("")
    w("You already have the Raspberry Pi 5 (the adapter plugs into a USB port) and the Miuzei servo for")
    w("the wrist. The arm's links, brackets and the shoulder spring belong to the arm design, not to this list.")
    w("")
    # ---- 4 consumables
    w("## 4. Adhesives and grease")
    w("")
    w("| # | Product | Type | Price | Buy from | Used for |")
    w("|---|---|---|---|---|---|")
    for it in CONSUMABLES:
        w(f"| {it.id} | {it.item} | {it.spec} | {money(*it.usd, star=it.est)} | {links_md(it.links)} | {it.notes} |")
    w("")
    # ---- 5 MTS
    w("## 5. Made parts (MTS)")
    w("")
    w("All files are in [manufacturing/](manufacturing/). For each part: the **STEP** model (geometry), the")
    w("**PDF drawing** (tolerances, fits, finishes; where they differ, the drawing governs), a **DXF**")
    w("profile where the part is cut by wire EDM or laser, and an **STL** for printed parts. The")
    w("`stl/prototype/` files are the machined parts as STL, for a printed fit check before you pay for metal.")
    w("")
    w(f"| Part | Name | Per G | Per T | Qty for {MAIN} | Material | Process | Files | Estimate each\\* |")
    w("|---|---|---|---|---|---|---|---|---|")
    for r in mts_rows(parts, cfg):
        i, f = r["info"], r["files"]
        fl = [f"[STEP]({'manufacturing/' + x})" for x in f["step"]]
        fl += [f"[PDF]({'manufacturing/' + x})" for x in f["pdf"]]
        fl += [f"[DXF]({'manufacturing/' + x})" for x in f["dxf"]]
        fl += [f"[STL]({'manufacturing/' + x})" for x in f["stl"]]
        qg = r["per"]["G"] or "-"
        qt = r["per"]["T"] or "-"
        if r["tool"]:
            qg = qt = "tool"
        w(f"| {r['pn']} | {i['title']} | {qg} | {qt} | {r['qty']} | {i['material']} | {i['process']}; "
          f"{i['finish'].rstrip('.')} | {' '.join(fl)} | {money(*r['est'])} |")
    w("")
    asm = {v: next(iter(sorted((MFG / "drawings").glob(f"QDD48-{v}_*.pdf"))), None) for v in ("G", "T")}
    asm_md = " and ".join(f"[QDD48-{v}](manufacturing/drawings/{f.name})" for v, f in asm.items() if f)
    w("Printed parts (104, 105) need no drawing: print the STL in PETG or ASA. The assembly drawings")
    w(f"({asm_md}) show how it all goes together; "
      f"[QDD48_drawing_set_rev{P.REVISION}.pdf](manufacturing/drawings/QDD48_drawing_set_rev{P.REVISION}.pdf) "
      "has every sheet in one file.")
    w("")
    # ---- 6 ordering
    w("## 6. Ordering the made parts")
    w("")
    for k in ("cnc", "edm", "sheet", "print"):
        name, shops = PROCESS_SHOPS[k]
        pns = [r["pn"].split("-")[1] for r in mts_rows(parts, cfg) if k in r["kinds"]]
        w(f"* **{name}** ({', '.join(pns)}): {links_md(shops)}.")
    w("")
    w("Send each shop the STEP and the PDF of every part (and the DXF for EDM and laser parts), with the")
    w("quantities above. Full instructions, the features to inspect and what to tell the EDM shop are in")
    w("[manufacturing/README.md](manufacturing/README.md). Quote all parts of one arm together: set-up")
    w("costs dominate at these quantities, so a fourth set of gears costs little more than three.")
    w("")
    # ---- 7 cost cuts
    w("## 7. Where to cut cost")
    w("")
    sav_c = (tA["total"][0] - tC["total"][0], tA["total"][1] - tC["total"][1])
    enc = next(i for i in ACTUATOR if i.id == "O4").usd[0] + sum(next(i for i in ACTUATOR if i.id == "O5").usd) / 2
    w("Ranked by what they save against what they cost you in function:")
    w("")
    w(f"1. **Configuration C instead of A** (all three actuators G, plus the shoulder spring): saves about "
      f"{money(*sorted(sav_c))}. One design instead of two, so all made parts come in threes; G is also the "
      "smoother, more transparent motor. Needs the spring (CALCULATIONS.md, section 4).")
    w("2. **Machine in China, all parts in one order.** The estimates above assume it; a US job shop is")
    w("   typically several times more for the same parts.")
    w(f"3. **No output encoder on the base** (skip O4 and O5 there): saves about ${enc:.0f}. The base")
    w("   carries no gravity load and can find its zero against a stop or with the camera at start-up;")
    w("   the other joints keep it, because it is what makes power-up lurch-free and backlash visible.")
    w("4. **Loctite 638 instead of 648** for the planet pins: one bottle less (about $20-35). Fine below")
    w("   the 85 C the actuator is designed for.")
    w("5. **Generic bearings** (6706ZZ about $3-5 instead of $10-20): saves up to about $90 per arm, at")
    w("   the price of more radial play (output tilt) and less consistent drag.")
    w("6. **Print 902 and the prototype**, not machine them: print the press sleeve 902 in PA12, and do a")
    w("   printed fit check of the whole actuator from `stl/prototype/` before paying for metal.")
    w("7. **Rev B with catalogue gears** instead of wire-EDM gears: the biggest possible saving on")
    w("   102/204/205, but it means redesigning the gear stage around stock gear sizes (and stock m0.5")
    w("   internal gears are rare). Ask if you want me to look into it.")
    w("")
    w("What I would not cut: the moteus-c1 (it is the safety and accuracy: current sensing, contact")
    w("detection, watchdog, calibration) and the ground needle-roller pins.")
    w("")
    # ---- 8 buy instead
    w("## 8. Buying instead of building: DAMIAO DM-J3507-2EC")
    w("")
    lo, hi = DM_J3507["price"]
    w(f"A ready-made 7:1 planetary quasi-direct-drive joint with its own driver and two 14-bit encoders,")
    w(f"{money(lo, hi)} each ({links_md(DM_J3507['links'])}). Three of them cost "
      f"{money(3 * lo, 3 * hi)}, plus a USB-CAN adapter: far less than building three QDD48s.")
    w("")
    w("What you give up: the moteus controller and its tools (calibration, tuning, Python library,")
    w("CAN-FD), the output encoder design and the 48 mm square mounting faces. Its mass, backlash and")
    w("continuous torque under your loads are not published; check them before you commit. If cost wins,")
    w("buy one, test it on the bench with the arm's software, and decide.")
    w("")
    return "\n".join(L)


def main():
    parts = load_parts()
    write_csv(parts)
    md = write_md(parts)
    (ROOT / "BOM.md").write_text(md)
    tA = totals(CONFIGS[MAIN], parts)
    print(f"wrote {ROOT / 'BOM.md'}, bom_ots.csv, bom_mts.csv")
    print(f"  configuration {MAIN}: {money(*tA['total'])} (made parts {money(*tA['mts'])})")


if __name__ == "__main__":
    main()
