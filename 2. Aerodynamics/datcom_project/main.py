from datcom_tools import *

trim = True
wo = False

OUT = "results"
mass = 2.0                                           # kg  <- your real value
cl_req = mass * 9.81 / (0.5 * 1.225 * 15.6**2 * 0.25)
print(f"CL required for cruise: {cl_req:.3f}")

# ---- 1. baseline case: full set of CSVs ----
if wo == False:
    txt, geom = build_input()
    txt = run_datcom(txt, "runs/wbt")
    check_for_errors(txt)
    export_case("wbt", txt, geom, outdir=OUT, alpha_ref=0.0)

if trim == True:
# ---- 2. trim sweep over tail incidence: one CSV + per-case folders ----
    for ih in (-4, -3.5, -3, -2, -1, 0, 1):
        inp, geom = build_input(incidence_h=ih,)
        txt = run_datcom(inp, f"runs/trim/ih{ih}")
        check_for_errors(txt)

        s = parse_static_table(txt)
        tp = trim_point(s, cl_req)
        if tp is None:
            print(f"ALIH {ih:+}: no trim inside the alpha range")
            append_row_csv(f"{OUT}/trim_sweep.csv", {"ALIH_deg": ih, "trimmed": 0})
            continue

        export_case(f"ih{ih}", txt, geom, outdir=OUT+"/trim", alpha_ref=tp["trim_alpha_deg"])
        append_row_csv(f"{OUT}/trim/trim_sweep.csv", {"ALIH_deg": ih, "trimmed": 1, **tp})
        print(f"ALIH {ih:+}: trim alpha {tp['trim_alpha_deg']:.2f}, CL {tp['trim_CL']:.3f}, "
            f"L/D {tp['trim_L_over_D']:.1f}, SM {tp['static_margin_MAC']:.3f}")