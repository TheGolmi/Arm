"""Rebuild every generated file of the QDD48 actuator from params.py.

Run from anywhere:   python build_all.py              (all steps, about 5 minutes)
                     python build_all.py calc bom     (only the named steps)

Steps, in order (each one reads what the previous ones wrote):
  gears     gear profiles (DXF), gear check and GEARS.md            gears.py
  cad       STEP / STL / GLB models, parts.json, masses.json        cad.py
  calc      calculations/CALCULATIONS.md                            calc.py
  drawings  manufacturing PDF drawings                              drawings.py
  bom       BOM.md, bom_ots.csv, bom_mts.csv                        bom.py

Install the packages first:  pip install -r ../requirements.txt
"""
from __future__ import annotations

import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
STEPS = [("gears", "gears.py"), ("cad", "cad.py"), ("calc", "calc.py"),
         ("drawings", "drawings.py"), ("bom", "bom.py")]


def main(argv: list[str]) -> int:
    wanted = [a for a in argv if not a.startswith("-")]
    unknown = set(wanted) - {name for name, _ in STEPS}
    if unknown:
        print(f"unknown step(s): {', '.join(sorted(unknown))}; choose from "
              f"{', '.join(name for name, _ in STEPS)}")
        return 2
    t_all = time.time()
    for name, script in STEPS:
        if wanted and name not in wanted:
            continue
        print(f"== {name} ({script})", flush=True)
        t0 = time.time()
        r = subprocess.run([sys.executable, script], cwd=HERE)
        if r.returncode != 0:
            print(f"== {name} failed (exit {r.returncode}); stopping")
            return r.returncode
        print(f"== {name} done in {time.time() - t0:.0f} s", flush=True)
    print(f"all done in {time.time() - t_all:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
