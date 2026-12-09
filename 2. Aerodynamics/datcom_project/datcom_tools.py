# datcom_tools.py
import math, re, subprocess
from pathlib import Path
BASE_DIR = Path(__file__).resolve().parent
DATCOM_EXE = Path(BASE_DIR / "datcom/datcom").expanduser()


# ---------- geometry helpers ----------
def chords_from_planform(span, area, taper):
    """Root and tip chord for a straight-tapered wing."""
    c_root = 2 * area / (span * (1 + taper))
    return c_root, c_root * taper

def mac(c_root, taper):
    return (2 / 3) * c_root * (1 + taper + taper**2) / (1 + taper)


# ---------- input writer ----------
def build_input(span=1.2, area=0.25, taper=0.26, sweep_deg=21.0,
                mach=0.1, re_per_m=1.07e6,
                alphas=(-4, -2, 0, 2, 4, 6, 8, 10, 12),
                airfoil="NACA-W-4-2412", caseid="WING_ONLY"):
    c_root, c_tip = chords_from_planform(span, area, taper)
    cbar = mac(c_root, taper)
    semi = span / 2
    al = ",".join(f"{a:.1f}" for a in alphas)

    # Namelists start with a SPACE then '$' (column 2). Keep lines under 80 cols.
    return f"""DIM M
DERIV RAD
DAMP
 $FLTCON NMACH=1.0,MACH(1)={mach},NALT=1.0,ALT(1)=0.0,
  NALPHA={len(alphas)}.0,ALSCHD(1)={al},
  RNNUB(1)={re_per_m:.1f}$
 $OPTINS SREF={area},CBARR={cbar:.4f},BLREF={span}$
 $SYNTHS XCG=0.20,ZCG=0.0,XW=0.10,ZW=0.0,ALIW=0.0$
 $WGPLNF CHRDR={c_root:.4f},CHRDTP={c_tip:.4f},SSPN={semi},SSPNE={semi},
  SAVSI={sweep_deg},CHSTAT=0.0,TWISTA=0.0,TYPE=1.0$
{airfoil}
CASEID {caseid}
SAVE
NEXT CASE
"""

# ---------- runner ----------
def run_datcom(input_text, workdir):
    workdir = Path(workdir)
    workdir.mkdir(parents=True, exist_ok=True)

    (workdir / "case.inp").write_text(input_text)
    (workdir / "for005.dat").write_text(input_text)    # for builds that expect this name
    (workdir / "datcom.out").unlink(missing_ok=True)   # avoid reading stale results

    proc = subprocess.run(
        [str(DATCOM_EXE)],
        input="case.inp\n",          # answers the filename prompt (ignored by builds that don't ask)
        cwd=workdir, text=True, capture_output=True, timeout=120,
    )
    out = workdir / "datcom.out"
    if not out.exists():
        raise RuntimeError(f"No datcom.out produced.\nstdout:\n{proc.stdout}\nstderr:\n{proc.stderr}")
    return out.read_text()


# ---------- parser ----------
def _to_float(tok):
    try:
        return float(tok)
    except ValueError:
        return float("nan")          # e.g. NA / NDM entries

def parse_static_table(text):
    """Return {column: [values per alpha]} for the first ALPHA/CD/CL/CM table."""
    lines = text.splitlines()
    for i, line in enumerate(lines):
        toks = line.split()
        if {"ALPHA", "CD", "CL", "CM"} <= set(toks):
            cols = toks[toks.index("ALPHA"):]      # drop leading carriage-control token
            rows = []
            for nxt in lines[i + 1:]:
                if not nxt.strip():
                    if rows:
                        break
                    continue
                parts = nxt.split()
                try:
                    float(parts[0])
                except ValueError:
                    if rows:
                        break
                    continue                        # units row (DEG etc.)
                vals = [_to_float(p) for p in parts]
                if len(vals) < len(cols):
                    if rows:
                        break
                    continue
                # ALPHA, CD, CL, CM must all be real numbers; otherwise this is not data
                if any(v != v for v in vals[:4]):   # v != v is True only for nan
                    break
                rows.append(vals[:len(cols)])
            if not rows:
                raise ValueError(
                    "Found header but no full-width data rows:\n" + "\n".join(lines[i:i + 12]))
            return {c: [r[k] for r in rows] for k, c in enumerate(cols)}
    raise ValueError("Static coefficient table not found in datcom.out")

def check_for_errors(text):
    markers = ("NAMELIST INPUT ERROR", "EXECUTION TERMINATING", "** ERROR **")
    bad = [l for l in text.splitlines() if any(m in l for m in markers)]
    if bad:
        raise RuntimeError("DATCOM reported problems:\n" + "\n".join(bad[:15]))