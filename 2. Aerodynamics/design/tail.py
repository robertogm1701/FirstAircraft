"""
Tail (horizontal + vertical stabilizer + rudder) sizing script.
Direct Python/NumPy/Matplotlib translation of tail.m
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

deg2rad = np.deg2rad
rad2deg = np.rad2deg

# ---------------------------------------------------------------------------
# Input parameters
# ---------------------------------------------------------------------------
mTO = 9.5             # Maximum takeoff weight (kg)
Dfmax = 0.23          # Maximum fuselage diameter (m)
Vc = 12.1             # Cruise speed (m/s)
alpha_f = 3           # Fuselage angle of attack (deg)
S_wing = 0.951327     # Wing reference area (m^2)
C_wing = 0.43942      # Wing chord (m)
AR_wing = 5.02        # Wing aspect ratio
lambda_wing = 0.74    # Wing taper ratio
CL_alpha = 6.28       # Lift curve slope of the wing airfoil (1/rad)
root_Ch = 19 * 2.54 / 100
MAC = root_Ch * 2 / 3 * ((1 + lambda_wing + lambda_wing**2) / (1 + lambda_wing))
print(f"MAC = {MAC:.4f}")
h_cg = 0.2728         # CG location in terms of MAC
V_H = 0.8             # Horizontal tail volume coefficient
rho = 0.905           # Air density at 500 m (kg/m^3)
W_avg = mTO * 9.81    # Average weight (N)

# Tail moment arm (l_opt)
Kc = 1.2  # modify
l_opt = (4 * C_wing * S_wing * V_H) / (np.pi * Dfmax)  # Optimal moment arm (m)
print(f"l_opt = {l_opt:.4f}")

# Tail planform area (Sh)
Sh = (C_wing * S_wing * V_H) / l_opt

# Cruise lift coefficient (CL)
CL = (2 * W_avg) / (rho * Vc**2 * S_wing)

# Aspect ratio and taper ratio of the horizontal tail
AR_tail = (2 / 3) * AR_wing
lambda_tail = lambda_wing

# Horizontal tail span and mean aerodynamic chord
b_tail = np.sqrt(AR_tail * Sh)        # Tail span
MAC_tail = Sh / b_tail                # Tail mean aerodynamic chord

# Root and tip chords
C_root_tail = (1.5 * (1 + lambda_tail) * MAC_tail) / (1 + lambda_tail + lambda_tail**2)
C_tip_tail = lambda_tail * C_root_tail

# Output the results
print("Horizontal Tail Design Results:")
print("--------------------------------")
print(f"Tail Moment Arm (l_opt): {l_opt:.3f} m")
print(f"Tail Planform Area (Sh): {Sh:.3f} m^2")
print(f"Tail Span (b_tail): {b_tail:.3f} m")
print(f"Tail Root Chord (C_root_tail): {C_root_tail:.3f} m")
print(f"Tail Tip Chord (C_tip_tail): {C_tip_tail:.3f} m")
print(f"Tail Aspect Ratio (AR_tail): {AR_tail:.3f}")
print(f"Tail Taper Ratio (lambda_tail): {lambda_tail:.3f}")

# ---------------------------------------------------------------------------
# Top view of the aircraft
# ---------------------------------------------------------------------------
fig1, ax1 = plt.subplots()

# Wing
wing_span = np.sqrt(AR_wing * S_wing)
ax1.fill(
    [-wing_span / 2, -wing_span / 2, wing_span / 2, wing_span / 2],
    [0.75 * C_wing + 0.5, 0.5 - 0.25 * C_wing, 0.5 - 0.25 * C_wing, 0.75 * C_wing + 0.5],
    color="b", alpha=0.5, label="Wing",
)

# Horizontal tail
ax1.fill(
    [-b_tail / 2, b_tail / 2, b_tail / 2, -b_tail / 2],
    [2, 2, 2 - C_root_tail, 2 - C_root_tail],
    color="r", alpha=0.5, label="Horizontal Tail",
)

# Fuselage (simplified as a line)
fuselage_length = 2
ax1.plot([0, 0], [fuselage_length, 0], "k", linewidth=3, label="Fuselage")

ax1.set_title("Top View of Aircraft")
ax1.set_xlabel("Span (m)")
ax1.set_ylabel("Chord (m)")
ax1.legend()
ax1.grid(True)
ax1.set_aspect("equal", adjustable="datalim")

# ---------------------------------------------------------------------------
# Vertical tail
# ---------------------------------------------------------------------------
Lv = l_opt              # Vertical tail moment arm (m) -- overwritten below, as in the .m file
b = 2.36                # Wing span (m)
Vv = 0.04               # Vertical tail volume coefficient
Av = 30                 # Sweep angle (deg)
lambda_vt = 0.67        # Taper ratio of the vertical tail
bv = 0.327
ARv = 1.5
MACv = 0.218
ARv = bv / MACv         # (overrides the 1.5 above, same as the .m file)
Sv = 0.051              # m^2

# Root chord of vertical stabilizer (m)
Cvroot = MACv / (2 / 3) * ((1 + lambda_vt + lambda_vt**2) / (1 + lambda_vt))

# Tip chord
Cvtip = lambda_vt * Cvroot

Clv = 2 * np.pi * deg2rad(1)                 # Vertical tail lift coefficient
Lv = 0.5 * rho * Vc**2 * Sv * Clv            # Vertical tail lift (N), uses Sv = 0.051

# Vertical stabilizer planform area (m^2) -- redefined here as in the .m file
Sv = MACv * bv

print("\nVertical Tail Design Results:")
print("--------------------------------")
print(f"Vertical Tail Planform Area (Sv): {Sv:.2f} m^2")
print(f"Vertical Tail Span (bv): {bv:.2f} m")
print(f"Vertical Tail Root Chord (Cvroot): {Cvroot:.2f} m")
print(f"Vertical Tail Tip Chord (Cvtip): {Cvtip:.2f} m")
print(f"Vertical Tail Lift (Lv): {Lv:.2f} N")

# ---------------------------------------------------------------------------
# Side view (vertical stabilizer only)
# ---------------------------------------------------------------------------
fig2, ax2 = plt.subplots()

fuselage_length = 2
ax2.plot([0, fuselage_length], [0, 0], "k", linewidth=3)

x_coords = [fuselage_length, fuselage_length, fuselage_length - Cvtip, fuselage_length - Cvroot]
y_coords = [0, bv, bv, 0]
ax2.fill(x_coords, y_coords, color="b", alpha=0.5)

ax2.set_title("Side View of Aircraft with Vertical Stabilizer")
ax2.set_xlabel("Length (m)")
ax2.set_ylabel("Height (m)")
ax2.grid(True)
ax2.set_aspect("equal", adjustable="datalim")

# ---------------------------------------------------------------------------
# Rudder design
# ---------------------------------------------------------------------------
fig3, ax3 = plt.subplots()

fuselage_length = 2
ax3.plot([0, fuselage_length], [0, 0], "k", linewidth=3)

x_coords_vt = [fuselage_length, fuselage_length, fuselage_length - Cvtip, fuselage_length - Cvroot]
y_coords_vt = [0, bv, bv, 0]
ax3.fill(x_coords_vt, y_coords_vt, color="b", alpha=0.5)

lambda_rudder = 0.5      # (unused in the .m file)
fr = 0.6                 # Rudder height as fraction of vertical stabilizer height
b_r = fr * bv            # Rudder span (height) (m)

Croot_rudder = 0.4 * Cvroot
Sr = Croot_rudder * Cvroot
Ctip_rudder = Croot_rudder

delta_r = 15                                   # Rudder deflection (deg)
Cl_rudder = 2 * np.pi * deg2rad(delta_r)       # Rudder lift coefficient
L_rudder = 0.5 * rho * Vc**2 * Sr * Cl_rudder  # Rudder lift (N)

x_coords_rudder = [fuselage_length, fuselage_length,
                   fuselage_length - Ctip_rudder, fuselage_length - Croot_rudder]
y_coords_rudder = [0, b_r, b_r, 0]
ax3.fill(x_coords_rudder, y_coords_rudder, color="r", alpha=0.5)

ax3.set_title("Side View of Aircraft with Vertical Stabilizer and Rudder")
ax3.set_xlabel("Length (m)")
ax3.set_ylabel("Height (m)")
ax3.grid(True)
ax3.set_aspect("equal", adjustable="datalim")

# ---------------------------------------------------------------------------
# Slipstream velocity, side force, and deflection angle
# ---------------------------------------------------------------------------
ks = 0.5                    # Slipstream factor
S_effective = ks * Sv       # Effective vertical stabilizer area (m^2)
alpha_deg = 5               # Effective angle of attack due to slipstream (deg)
d_cg = 1                    # Distance from the center of gravity (m)

alpha = deg2rad(alpha_deg)

Vs = ks * Vc                # Slipstream velocity
C_L = CL_alpha * alpha      # Lift coefficient for vertical stabilizer

F_p = 0.5 * rho * Vs**2 * S_effective * C_L   # Side force from slipstream
M_y = F_p * d_cg                              # Yawing moment (N*m)

# Required deflection angle (formula kept exactly as in the .m file)
delta_v = M_y / (0.5 * rho * Vc**2 * Sv * CL_alpha * Lv)
delta_v_deg = rad2deg(delta_v)

print(f"Slipstream velocity (Vs): {Vs:.2f} m/s")
print(f"Side force generated by propeller slipstream (F_p): {F_p:.2f} N")
print(f"Required vertical stabilizer deflection angle: {delta_v_deg:.2f} degrees")

# ---------------------------------------------------------------------------
# 3D plot of the entire aircraft
# ---------------------------------------------------------------------------
fig4 = plt.figure()
ax4 = fig4.add_subplot(111, projection="3d")

# Fuselage as a cylinder (MATLAB's cylinder(r, 50) -> 2 x 51 grid)
fuselage_length = 2
fuselage_radius = 0.115     # Half of Dfmax
theta = np.linspace(0, 2 * np.pi, 51)
x_fuse = np.tile(fuselage_radius * np.cos(theta), (2, 1))
y_fuse = np.tile(fuselage_radius * np.sin(theta), (2, 1))
z_fuse = np.tile(np.array([[0.0], [1.0]]), (1, 51))
x_fuse = x_fuse * fuselage_length   # as in the .m file
z_fuse = z_fuse * 0                 # as in the .m file (flattens the cylinder)
ax4.plot_surface(x_fuse - fuselage_length / 2, y_fuse, z_fuse,
                 alpha=0.7, linewidth=0, antialiased=False)

all_pts = [np.column_stack([(x_fuse - fuselage_length / 2).ravel(),
                            y_fuse.ravel(), z_fuse.ravel()])]


def add_poly(ax, xs, ys, zs, color):
    verts = [list(zip(xs, ys, zs))]
    poly = Poly3DCollection(verts, facecolors=color, edgecolors="k", alpha=0.5)
    ax.add_collection3d(poly)
    all_pts.append(np.column_stack([xs, ys, zs]))


# Wing
wing_span = np.sqrt(AR_wing * S_wing)
add_poly(ax4,
         [-wing_span / 2, wing_span / 2, wing_span / 2, -wing_span / 2],
         [0, 0, C_wing, C_wing],
         [0, 0, 0, 0], "b")

# Horizontal tail
add_poly(ax4,
         [-b_tail / 2, b_tail / 2, b_tail / 2, -b_tail / 2],
         [-l_opt, -l_opt, -l_opt + C_root_tail, -l_opt + C_root_tail],
         [0, 0, 0, 0], "r")

# Vertical stabilizer (degenerate in the .m file: x and y are constant)
add_poly(ax4,
         [0, 0, 0, 0],
         [-l_opt, -l_opt, -l_opt, -l_opt],
         [0, bv, bv, 0], "g")

ax4.set_title("3D View of Aircraft")
ax4.set_xlabel("X (m)")
ax4.set_ylabel("Y (m)")
ax4.set_zlabel("Z (m)")

# Equal axis scaling (MATLAB's `axis equal`)
pts = np.vstack(all_pts)
mins, maxs = pts.min(axis=0), pts.max(axis=0)
ctr = (mins + maxs) / 2
half = (maxs - mins).max() / 2
ax4.set_xlim(ctr[0] - half, ctr[0] + half)
ax4.set_ylim(ctr[1] - half, ctr[1] + half)
ax4.set_zlim(ctr[2] - half, ctr[2] + half)
ax4.set_box_aspect((1, 1, 1))

plt.show()
