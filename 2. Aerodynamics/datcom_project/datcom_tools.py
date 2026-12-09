# datcom_tools.py
import math, re, subprocess
from pathlib import Path
import csv
BASE_DIR = Path(__file__).resolve().parent
DATCOM_EXE = Path(BASE_DIR / "datcom/datcom").expanduser()


# ---------- geometry helpers ----------
def chords_from_planform(span, area, taper):
    """Root and tip chord for a straight-tapered wing."""
    c_root = 2 * area / (span * (1 + taper))
    return c_root, c_root * taper

def mac(c_root, taper):
    return (2 / 3) * c_root * (1 + taper + taper**2) / (1 + taper)

def tail_planform(area, aspect_ratio, taper):
    """Return (span, root chord, tip chord) of a tail surface."""
    span = math.sqrt(aspect_ratio * area)
    c_root = 2 * area / (span * (1 + taper))
    return span, c_root, c_root * taper

def interp(x, xs, ys):
    """Plain linear interpolation (no numpy needed)."""
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + t * (ys[i] - ys[i - 1])
    return ys[-1]

def _fmt(vals, nd=4):
    return ",".join(f"{v:.{nd}f}" for v in vals)

# Fuselage shape: stations as fractions of length, radius as fractions of r_max.
# Round nose, constant section, tapered tail cone. Replace with your own.
BODY_X_FRAC = [0.00, 0.02, 0.06, 0.11, 0.18, 0.27, 0.55, 0.75, 0.88, 1.00]
BODY_R_FRAC = [0.00, 0.33, 0.58, 0.78, 0.92, 1.00, 1.00, 0.67, 0.50, 0.33]


# ---------- input writer ----------
def build_input(
    # wing (your design values)
    span=1.2, area=0.25, taper=0.26, sweep_deg=21.0, airfoil_w="NACA-W-4-2412",
    # flight condition
    mach=0.1, re_per_m=1.07e6, alphas=(-4, -2, 0, 2, 4, 6, 8, 10, 12),
    # fuselage (assumed)
    fus_len=1.1, r_max=0.06, xw=0.25,
    # CG as fraction of wing MAC
    cg_frac=0.25,
    # horizontal tail
    vh=0.40, ar_h=4.0, taper_h=0.6, incidence_h=0.0, airfoil_h="NACA-H-4-0009",
    # vertical tail
    vv=0.030, ar_v=1.5, taper_v=0.6, sweep_v=15.0, airfoil_v="NACA-V-4-0009",
    # tail arm: wing MAC quarter-chord to tail quarter-chord (m)
    tail_arm=0.55,
    caseid="WING_BODY_TAILS",
):
    # --- wing ---
    c_root, c_tip = chords_from_planform(span, area, taper)
    cbar = mac(c_root, taper)
    semi = span / 2
    y_mac = span / 6 * (1 + 2 * taper) / (1 + taper)
    # assumes SAVSI is leading-edge sweep (CHSTAT=0.0)
    x_le_mac = xw + y_mac * math.tan(math.radians(sweep_deg))
    x_qc_wing = x_le_mac + 0.25 * cbar
    x_cg = x_le_mac + cg_frac * cbar

    # --- fuselage ---
    bx = [f * fus_len for f in BODY_X_FRAC]
    br = [f * r_max for f in BODY_R_FRAC]

    # --- horizontal tail (tail volume coefficient) ---
    s_h = vh * area * cbar / tail_arm
    b_h, ch_r, ch_t = tail_planform(s_h, ar_h, taper_h)
    x_h = x_qc_wing + tail_arm - 0.25 * ch_r          # apex of HT
    r_at_h = interp(x_h + 0.5 * ch_r, bx, br)
    sspn_h = b_h / 2
    sspne_h = sspn_h - r_at_h

    # --- vertical tail ---
    s_v = vv * area * span / tail_arm
    h_v, cv_r, cv_t = tail_planform(s_v, ar_v, taper_v)   # h_v = exposed height
    x_v = x_qc_wing + tail_arm - 0.25 * cv_r
    r_at_v = interp(x_v + 0.5 * cv_r, bx, br)
    sspne_v = h_v
    sspn_v = h_v + r_at_v

    for name, x_end in (("horizontal tail", x_h + ch_r), ("vertical tail", x_v + cv_r)):
        if x_end > fus_len + 0.01:
            raise ValueError(f"{name} extends {x_end - fus_len:.3f} m past the fuselage; "
                             "increase fus_len or reduce tail_arm.")

    al = _fmt(alphas, 1)
    text = f"""DIM M
DERIV RAD
DAMP
 $FLTCON NMACH=1.0,MACH(1)={mach},NALT=1.0,ALT(1)=0.0,
  NALPHA={len(alphas)}.0,ALSCHD(1)={al},
  RNNUB(1)={re_per_m:.1f}$
 $OPTINS SREF={area},CBARR={cbar:.4f},BLREF={span}$
 $SYNTHS XCG={x_cg:.4f},ZCG=0.0,XW={xw:.4f},ZW=0.0,ALIW=0.0,
  XH={x_h:.4f},ZH=0.0,ALIH={incidence_h:.1f},
  XV={x_v:.4f},ZV=0.0,VERTUP=.TRUE.$
 $BODY NX={len(bx)}.0,
  X(1)={_fmt(bx)},
  R(1)={_fmt(br)}$
 $WGPLNF CHRDR={c_root:.4f},CHRDTP={c_tip:.4f},SSPN={semi},SSPNE={semi - r_max:.4f},
  SAVSI={sweep_deg},CHSTAT=0.0,TWISTA=0.0,TYPE=1.0$
{airfoil_w}
 $HTPLNF CHRDR={ch_r:.4f},CHRDTP={ch_t:.4f},SSPN={sspn_h:.4f},SSPNE={sspne_h:.4f},
  SAVSI=0.0,CHSTAT=0.25,TWISTA=0.0,TYPE=1.0$
{airfoil_h}
 $VTPLNF CHRDR={cv_r:.4f},CHRDTP={cv_t:.4f},SSPN={sspn_v:.4f},SSPNE={sspne_v:.4f},
  SAVSI={sweep_v},CHSTAT=0.0,TWISTA=0.0,TYPE=1.0$
{airfoil_v}
CASEID {caseid}
SAVE
NEXT CASE
"""
    _validate_input(text)
    geom = dict(
        span=span, area=area, taper=taper, sweep_deg=sweep_deg, mach=mach, re_per_m=re_per_m,
        c_root=c_root, c_tip=c_tip, mac=cbar, x_wing_apex=xw, x_cg=x_cg, cg_frac=cg_frac,
        fus_len=fus_len, r_max=r_max, tail_arm=tail_arm,
        vh=vh, s_htail=s_h, b_htail=b_h, htail_c_root=ch_r, htail_c_tip=ch_t,
        x_htail=x_h, incidence_h=incidence_h,
        vv=vv, s_vtail=s_v, h_vtail=h_v, vtail_c_root=cv_r, vtail_c_tip=cv_t, x_vtail=x_v,
    )
    return (text, geom)


def _validate_input(text):
    """Catch the formatting mistakes DATCOM's old namelist reader dislikes."""
    for n, line in enumerate(text.splitlines(), 1):
        if len(line) > 80:
            raise ValueError(f"Input line {n} is {len(line)} columns (limit 80): {line}")
        if re.search(r"\d[eE][+-]?\d", line):
            raise ValueError(f"Exponent notation on input line {n}: {line}")

# ---------- wing only ----------
# ---------- input writer ----------
def wo_build_input(span=1.2, area=0.25, taper=0.26, sweep_deg=21.0,
                mach=0.1, re_per_m=1.07e6,
                alphas=(-4, -2, 0, 2, 4, 6, 8, 10, 12),
                airfoil="NACA-W-4-2412", caseid="WING_ONLY"):
    c_root, c_tip = chords_from_planform(span, area, taper)
    cbar = mac(c_root, taper)
    semi = span / 2
    al = ",".join(f"{a:.1f}" for a in alphas)

    # Namelists start with a SPACE then '$' (column 2). Keep lines under 80 cols.
    text= f"""DIM M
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
    geom = dict(
        span=span, area=area, taper=taper, sweep_deg=sweep_deg, mach=mach, re_per_m=re_per_m,
        c_root=c_root, c_tip=c_tip, mac=cbar,
    )
    return (text, geom)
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

def parse_table(text, required, which=0):
    lines = text.splitlines()
    heads = [i for i, l in enumerate(lines) if set(required) <= set(l.split())]
    if not heads:
        raise ValueError(f"No table with columns {required} found")
    i = heads[which]

    hdr = [(m.group(), m.end()) for m in re.finditer(r"\S+", lines[i])]
    if hdr and hdr[0][0] in ("0", "1"):      # carriage-control character
        hdr = hdr[1:]
    names = [n for n, _ in hdr]
    ends = [e for _, e in hdr]
    table = {n: [] for n in names}

    n_rows = 0
    for nxt in lines[i + 1:]:
        toks = [(m.group(), m.end()) for m in re.finditer(r"\S+", nxt)]
        if len(toks) < 2:                    # blank line or lone '0' line
            if n_rows:
                break
            continue
        try:
            vals = [(float(t), e) for t, e in toks]
        except ValueError:                   # text line: the table is over
            if n_rows:
                break
            continue
        row = {n: float("nan") for n in names}
        for v, e in vals:
            k = min(range(len(ends)), key=lambda j: abs(e - ends[j]))
            row[names[k]] = v
        for n in names:
            table[n].append(row[n])
        n_rows += 1

    if not n_rows:
        raise ValueError("Header found but no data rows:\n" + "\n".join(lines[i:i + 12]))
    return table

def parse_static_table(text, which=0):
    return parse_table(text, ["ALPHA", "CD", "CL", "CM"], which)

def parse_dynamic_table(text, which=0):
    return parse_table(text, ["ALPHA", "CLQ", "CMQ", "CLP"], which)

def parse_downwash_table(text, which=0):
    return parse_table(text, ["ALPHA", "EPSLON"], which)

def first_valid(vals):
    """For quantities DATCOM prints only once (CYB, CNB, CLQ, CMQ)."""
    return next((v for v in vals if v == v), float("nan"))

def check_for_errors(text):
    markers = ("NAMELIST INPUT ERROR", "EXECUTION TERMINATING", "** ERROR **")
    bad = [l for l in text.splitlines() if any(m in l for m in markers)]
    if bad:
        raise RuntimeError("DATCOM reported problems:\n" + "\n".join(bad[:15]))

def list_tables(text, required=("ALPHA", "CD", "CL", "CM")):
    """Print where each matching table sits and its ALPHA values, so you can pick one."""
    lines = text.splitlines()
    found = 0
    for i, line in enumerate(lines):
        if set(required) <= set(line.split()):
            alphas = []
            for nxt in lines[i + 1:i + 30]:
                p = nxt.split()
                if not p:
                    if alphas:
                        break
                    continue
                try:
                    alphas.append(float(p[0]))
                except ValueError:
                    if alphas:
                        break
            print(f"table {found}: line {i + 1}, ALPHA = {alphas}")
            found += 1
    if not found:
        print("no matching tables")

def show_raw(text, required, before=8, after=14):
    lines = text.splitlines()
    for i, l in enumerate(lines):
        if set(required) <= set(l.split()):
            print(f"===== header at line {i + 1} =====")
            print("\n".join(lines[max(0, i - before): i + after + 1]))

def interp_zero(x, y):
    for i in range(1, len(x)):
        if y[i - 1] * y[i] <= 0 and y[i] != y[i - 1]:
            return x[i - 1] - y[i - 1] * (x[i] - x[i - 1]) / (y[i] - y[i - 1])
    return None


def _clean(v):
    """nan -> empty cell, so spreadsheets and pandas read it as missing."""
    return "" if isinstance(v, float) and v != v else v


def write_table_csv(path, table, extra=None):
    """Write {column: [values]} to CSV. `extra` = {name: scalar} prepended to every row."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    extra = extra or {}
    cols = list(table)
    n = len(table[cols[0]])
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(list(extra) + cols)
        for i in range(n):
            w.writerow([_clean(v) for v in extra.values()] + [_clean(table[c][i]) for c in cols])


def write_dict_csv(path, d):
    """Two-column parameter,value CSV."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["parameter", "value"])
        for k, v in d.items():
            w.writerow([k, _clean(v)])


def append_row_csv(path, row):
    """Append one dict as a row; writes the header if the file is new.
    If you add columns later, delete the old file first so headers match."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    new = not path.exists()
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow({k: _clean(v) for k, v in row.items()})


def summarize(s, d, w, alpha_ref=0.0):
    """Key numbers at alpha_ref (deg). CYB, CNB, CLQ, CMQ are printed once by DATCOM,
    so they are taken from the first row, not at alpha_ref."""
    at = lambda tab, key: interp(alpha_ref, tab["ALPHA"], tab[key])
    cla, cma = at(s, "CLA"), at(s, "CMA")
    return {
        "alpha_ref_deg": alpha_ref,
        "CL": at(s, "CL"), "CD": at(s, "CD"), "CM": at(s, "CM"),
        "CL_over_CD": at(s, "CL") / at(s, "CD"),
        "CL_alpha": cla, "Cm_alpha": cma, "static_margin_MAC": -cma / cla,
        "CY_beta": first_valid(s["CYB"]), "Cn_beta": first_valid(s["CNB"]),
        "Cl_beta": at(s, "CLB"),
        "CL_q": first_valid(d["CLQ"]), "Cm_q": first_valid(d["CMQ"]),
        "CL_alphadot": at(d, "CLAD"), "Cm_alphadot": at(d, "CMAD"),
        "Cl_p": at(d, "CLP"), "CY_p": at(d, "CYP"), "Cn_p": at(d, "CNP"),
        "Cn_r": at(d, "CNR"), "Cl_r": at(d, "CLR"),
        "deps_dalpha": at(w, "D(EPSLON)/D(ALPHA)"),
    }


def export_case(name, txt, geom, outdir="results", alpha_ref=0.0):
    """Parse one datcom.out and write:
         results/<name>/static_coefficients.csv
         results/<name>/dynamic_derivatives.csv
         results/<name>/downwash.csv
         results/<name>/geometry.csv
         results/summary_all_cases.csv   (one appended row per case, for comparisons)
    Returns the summary dict."""
    s = parse_static_table(txt)
    d = parse_dynamic_table(txt)
    w = parse_downwash_table(txt)

    case_dir = Path(outdir) / name
    write_table_csv(case_dir / "static_coefficients.csv", s)
    write_table_csv(case_dir / "dynamic_derivatives.csv", d)
    write_table_csv(case_dir / "downwash.csv", w)
    write_dict_csv(case_dir / "geometry.csv", geom)

    summ = summarize(s, d, w, alpha_ref)
    row = {"case": name, **{k: geom[k] for k in
           ("incidence_h", "cg_frac", "vh", "vv", "sweep_deg", "taper")}, **summ}
    append_row_csv(Path(outdir) / "summary_all_cases.csv", row)
    return summ


def trim_point(s, cl_req=None):
    """Trim (CM = 0) condition from a static table, or None if outside the alpha range."""
    a = interp_zero(s["ALPHA"], s["CM"])
    if a is None:
        return None
    cl, cd = interp(a, s["ALPHA"], s["CL"]), interp(a, s["ALPHA"], s["CD"])
    cla, cma = interp(a, s["ALPHA"], s["CLA"]), interp(a, s["ALPHA"], s["CMA"])
    out = {"trim_alpha_deg": a, "trim_CL": cl, "trim_CD": cd,
           "trim_L_over_D": cl / cd, "static_margin_MAC": -cma / cla}
    if cl_req is not None:
        out["CL_required"] = cl_req
        out["CL_error"] = cl - cl_req
    return out