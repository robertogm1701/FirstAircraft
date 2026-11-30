"""
VTOL Constraint Diagram (Matching Plot)
========================================
Propeller-driven VTOL — Fixed-wing cruise mode sizing.

By: Samuel Melendez

Axes:
  x : Wing Loading   W/S  [N/m²]
  y : Power Loading  W/P  [N/W]  (inverse gives P/W in W/N)

All SI units unless noted.
"""

from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.lines import Line2D

BASE_DIR = Path(__file__).resolve().parent

print("\n── Running Preliminary Desgin ──────────────────────────────")

# ── Aesthetics ────────────────────────────────────────────────────────────────
plt.rcParams.update({
    "font.family": "monospace",
    "axes.facecolor": "#0d1117",
    "figure.facecolor": "#0d1117",
    "axes.edgecolor": "#30363d",
    "axes.labelcolor": "#e6edf3",
    "xtick.color": "#8b949e",
    "ytick.color": "#8b949e",
    "grid.color": "#21262d",
    "grid.linewidth": 0.8,
    "text.color": "#e6edf3",
})

# ═══════════════════════════════════════════════════════════════════════════════
# 1. DESIGN PARAMETERS
# ═══════════════════════════════════════════════════════════════════════════════
# Atmosphere
g        = 9.81         # Gravity                      [m/s²]
R        = 287.05       # Specific gas constant (air)  [J/kg*K]
T_sl     = 288.15       # Sea-level temperature        [K]
rho_sl   = 1.225        # Sea-level air density        [kg/m³]
L        = 0.0065       # Lapse rate                   [K/m]
h        = 122          # Service ceiling              [m]
h_c      = 80           # Nominal cruise altitude      [m]
T_ceil   = T_sl - L*h   # Temperature at service ceiling [K]
T_c      = T_sl - L*h_c   # Temperature at service ceiling [K]
rho_ceil = rho_sl*(T_ceil/T_sl)**(g/(R*L)-1)  # Density at service ceiling  [kg/m³]
rho_c    = rho_sl*(T_c/T_sl)**(g/(R*L)-1)  # Density at service ceiling  [kg/m³]
sigma    = rho_ceil/rho_sl #Relative density at ceiling
sigma_c  = rho_c/rho_sl #Relative density at cruise

# Aerodynamics
AR       = 7         # Wing aspect ratio
e        = 0.80         # Oswald efficiency factor
K        = 1 / (np.pi * e * AR)   # Induced drag factor
CLmax    = 1.2          # Max lift coefficient (clean)
CL_TO    = 0.99          # Lift coefficient at takeoff
CD0      = 0.03         # Zero-lift drag coefficient
CD0_LG   = 0.006        # Landing-gear drag coefficient (0.006~0.012)
CD0_TO   = CD0 + CD0_LG # Zero-lift drag coefficient at takeoff
CD_TO    = CD0_TO + K*CL_TO**2 #Drag coefficient at take-off
LD_max   = 1/(2*np.sqrt(K*CD0)) #Maximum lift to drag ratio

# Propulsion
eta_cruise = 0.82       # Propeller efficiency — cruise
eta_climb  = 0.75       # Propeller efficiency — climb
eta_TO     = 0.65       # Propeller efficiency — takeoff

# Performance requirements
V_stall  = 13           # Stall speed               [m/s]
#V_stall  = np.sqrt((2*g*2)/(CLmax*0.7*rho_c*0.24))           # Stall speed               [m/s]
V_c      = 1.2*V_stall   # Cruise speed   [m/s] 0.7*V_max 
V_max    = 1.3*V_c  # Maximum cruise speed  (1.2~1.3 Vc)    [m/s]
V_TO     = 1.1*V_stall  # Takoff speed      (1.1~1.3 Vs) [m/s]
V_R      = 1.1*V_stall  # Speed at rotation (1.1~1.2 Vs) [m/s]
S_TO     = 25       # Takeoff ground roll       [m]
RC       = 3.0          # Rate of climb             [m/s]
RC_ceil  = 0.5          # Rate of climb at ceiling  [m/s] (service ceiling def.)
mu_r     = 0.04         # Rolling friction coefficient (0.03~0.05)
phi_turn = 30.0         # Bank angle for sustained turn [deg]

# ═══════════════════════════════════════════════════════════════════════════════
# 2. SWEEP RANGE
# ═══════════════════════════════════════════════════════════════════════════════
WS = np.linspace(10, 1500, 2000)   # Wing loading range [N/m²]

# ═══════════════════════════════════════════════════════════════════════════════
# 3. CONSTRAINT FUNCTIONS
# ═══════════════════════════════════════════════════════════════════════════════

def dynamic_pressure(V, rho=rho_ceil):
    return 0.5 * rho * V**2


def CL_CD_min_drag(rho, WS_arr):
    """Speed and L/D at minimum drag (best climb) condition."""
    V_md = np.sqrt(2 * WS_arr / rho * np.sqrt(K / CD0))
    CL_md = np.sqrt(CD0 / K)
    CD_md = 2 * CD0
    LD_md = CL_md / CD_md
    return V_md, LD_md


# ── Stall speed ───────────────────────────────────────────────────────────────
def stall_constraint(V_s=V_stall, rho=rho_c, CLmax_=CLmax):
    """Returns the max allowable W/S — a vertical line on the plot."""
    WS_stall = 0.5 * rho * V_s**2 * CLmax_
    return WS_stall


# ── Maximum speed ─────────────────────────────────────────────────────────────
def max_speed_constraint(WS_arr, V=V_max, rho_0=rho_sl, eta=eta_cruise, rho=rho_c):
    WP = eta / ((0.5*rho_0*V**3*CD0*(1/WS_arr))+(((2*K)/(rho*sigma_c*V))*WS_arr))
    return WP


# ── Takeoff run ───────────────────────────────────────────────────────────────
def takeoff_constraint(WS_arr, S_to=S_TO, rho=rho_sl, eta=eta_TO,
                       CL_to=CL_TO, mu=mu_r):
    CD_G = (CD_TO-mu*CL_to)
    CL_R = CLmax/(1.1**2) #Lift coefficient at take-off rotation
    WP = ((1-np.exp(0.6*rho*g*CD_G*S_to*(1/WS_arr)))/(mu-((mu+(CD_G/CL_R))*(np.exp(0.6*rho*g*CD_G*S_to*(1/WS_arr))))))*(eta/V_TO)
    return WP


# ── Rate of climb ─────────────────────────────────────────────────────────────
def climb_constraint(WS_arr, rc=RC, rho=rho_sl, eta=eta_climb):
    WP = 1/((rc/eta)+(np.sqrt((2/(rho*np.sqrt(3*CD0/K)))*WS_arr)*(1.155/(LD_max*eta))))
    return WP


# ── Service ceiling ───────────────────────────────────────────────────────────
def ceiling_constraint(WS_arr, rc=RC_ceil, rho=rho_ceil, eta=eta_climb):
    WP = sigma/((rc/eta)+(np.sqrt((2/(rho*np.sqrt(3*CD0/K)))*WS_arr)*(1.155/(LD_max*eta))))
    return WP


# ── Sustained turn ────────────────────────────────────────────────────────────
def turn_constraint(WS_arr, phi=phi_turn, V=V_c,
                    rho=rho_c, eta=eta_cruise):
    """
    Sustained level turn at bank angle phi.
    Load factor n = 1/cos(phi).
    """
    n = 1 / np.cos(np.radians(phi))
    q = dynamic_pressure(V, rho)
    WP = eta / (V*((q*CD0/WS_arr)+K*n**2*(WS_arr/q)))
    return WP


# ═══════════════════════════════════════════════════════════════════════════════
# 4. EVALUATE CONSTRAINTS
# ═══════════════════════════════════════════════════════════════════════════════
WS_stall = stall_constraint()

WP_Vmax  = max_speed_constraint(WS)
WP_TO    = takeoff_constraint(WS)
WP_RC    = climb_constraint(WS)
WP_ceil  = ceiling_constraint(WS)
WP_turn  = turn_constraint(WS)

# ═══════════════════════════════════════════════════════════════════════════════
# 5. FEASIBLE REGION
# ═══════════════════════════════════════════════════════════════════════════════
# Feasible = below ALL W/P curves AND left of stall W/S
WP_feasible = np.minimum.reduce([WP_Vmax, WP_TO, WP_RC, WP_ceil, WP_turn])
feasible_mask = WS <= WS_stall

# ═══════════════════════════════════════════════════════════════════════════════
# 6. DESIGN POINT (adjust to your preference inside the feasible region)
# ═══════════════════════════════════════════════════════════════════════════════
WS_design = 105 #100   # [N/m²]  — edit this
WP_design = 0.06 #0.07    # [N/W]   — edit this

# ═══════════════════════════════════════════════════════════════════════════════
# 7. PLOT
# ═══════════════════════════════════════════════════════════════════════════════
COLORS = {
    "stall":   "#ff6b6b",
    "Vmax":    "#ffa94d",
    "TO":      "#ffe066",
    "RC":      "#69db7c",
    "ceil":    "#4dabf7",
    "turn":    "#da77f2",
    "feasible":"#238636",
    "design":  "#ffffff",
}

fig, ax = plt.subplots(figsize=(11, 7))

lw = 2.0

# Constraint curves
ax.plot(WS, WP_Vmax, color=COLORS["Vmax"],  lw=lw, label="Max speed")
ax.plot(WS, WP_TO,   color=COLORS["TO"],    lw=lw, label="Takeoff run")
ax.plot(WS, WP_RC,   color=COLORS["RC"],    lw=lw, label="Rate of climb")
ax.plot(WS, WP_ceil, color=COLORS["ceil"],  lw=lw, label="Service ceiling")
ax.plot(WS, WP_turn, color=COLORS["turn"],  lw=lw, label=f"Sustained turn ({phi_turn}°)")

# Stall vertical line
ax.axvline(WS_stall, color=COLORS["stall"], lw=lw, ls="--",
           label=f"Stall speed ({V_stall} m/s)")

# Feasible region shading
ax.fill_between(WS[feasible_mask], 0,
                WP_feasible[feasible_mask],
                color=COLORS["feasible"], alpha=0.12, label="Feasible region")

# Boundary of feasible region
ax.plot(WS[feasible_mask], WP_feasible[feasible_mask],
        color=COLORS["feasible"], lw=2.5, ls="-")

# Design point
ax.scatter(WS_design, WP_design, color=COLORS["design"], s=120,
           zorder=10, marker="*")
ax.annotate(f"  Design point\n  W/S={WS_design} N/m²\n  W/P={WP_design} N/W",
            xy=(WS_design, WP_design),
            xytext=(WS_design + 20, WP_design - 0.15),
            color=COLORS["design"], fontsize=8.5,
            arrowprops=dict(arrowstyle="->", color="#8b949e", lw=0.8))

# Formatting
ax.set_xlim(WS[0], WS_stall * 1.1)
ax.set_ylim(0, 0.50)
ax.set_xlabel("Wing Loading   W/S  [N/m²]", fontsize=11)
ax.set_ylabel("Power Loading   W/P  [N/W]", fontsize=11)
ax.set_title("Aircaft Constraint Diagram (Matching Plot)\nPropeller-driven fixed-wing",
             fontsize=13, pad=14, color="#e6edf3")
ax.grid(True, which="both")
ax.legend(loc="upper left", fontsize=9, framealpha=1,
          edgecolor="#30363d", facecolor="#000000")

'''
# Secondary y-axis: P/W in W/N  (= hp/lb scaled)
ax2 = ax.twinx()
ax2.set_ylim(ax.get_ylim())
ax2.set_ylabel("Power-to-Weight   P/W  [W/N]", fontsize=10, color="#8b949e")
pw_ticks = ax.get_yticks()
ax2.set_yticks(pw_ticks)
ax2.set_yticklabels(
    [f"{1/v:.1f}" if v > 0 else "∞" for v in pw_ticks],
    color="#8b949e", fontsize=8
)
ax2.tick_params(axis="y", colors="#8b949e")
ax2.spines["right"].set_color("#30363d")
'''

plt.tight_layout()
plt.savefig(BASE_DIR / "plot.png", dpi=180,bbox_inches="tight", facecolor="#0d1117")
print("Saved → plot.png")

# ═══════════════════════════════════════════════════════════════════════════════
# 8. PRINT SUMMARY
# ═══════════════════════════════════════════════════════════════════════════════
print("\n── Constraint Summary at Design Point ──────────────────────────────")
print("\n")
print(f"  Stall W/S limit       : {WS_stall:.1f}  N/m²")
print(f"  Design W/S            : {WS_design:.1f}  N/m²  "
      f"({'OK' if WS_design <= WS_stall else 'EXCEEDS stall limit'})")
print("\n")
print(f"  W/P from max speed    : {float(max_speed_constraint(WS_design)):.4f}  N/W")
print(f"  W/P from takeoff run  : {float(takeoff_constraint(WS_design)):.4f}  N/W")
print(f"  W/P from rate of climb: {float(climb_constraint(WS_design)):.4f}  N/W")
print(f"  W/P from ceiling      : {float(ceiling_constraint(WS_design)):.4f}  N/W")
print(f"  W/P from turn         : {float(turn_constraint(WS_design)):.4f}  N/W")
print(f"  Active constraint W/P : {float(WP_feasible[np.argmin(np.abs(WS - WS_design))]):.4f}  N/W")
print(f"  Design W/P            : {WP_design:.4f}  N/W")
print("\n")
print("\n── Other parameters ──────────────────────────────")
print("\n")
print(f"  Stall Speed   : {V_stall:.2f}  m/s")
print(f"  Cruise Speed  : {V_c:.2f}  m/s")
print(f"  Max Speed     : {V_max:.2f}  m/s")
print("\n")
print("─────────────────────────────────────────────────────────────────────")

# ═══════════════════════════════════════════════════════════════════════════════
# OPTIONAL: Display Graph
# ═══════════════════════════════════════════════════════════════════════════════
plt.show()

def results():
    return WS_design,WP_design, V_stall, V_c, V_max