import numpy as np
import matplotlib.pyplot as plt

e=0.8
alpha_deg = np.linspace(0, 15, 40)
alpha = np.deg2rad(alpha_deg)     # calculations in radians
AR = np.linspace(1, 10, 10)
Cl_0=0.8856
Cl_alpha_ch10= 0.0574875 #degrees
a0 = (180/np.pi)*Cl_alpha_ch10
CD_0=0.02781

LD_max= 1/(2*np.sqrt((1/(np.pi*e*AR))*CD_0))


CL_alpha = a0 / (1 + a0 / (np.pi * AR))   # per rad, shape (len(AR),)

# CL for every (AR, alpha) combination -> shape (len(AR), len(alpha))
CL = 0.8856 + CL_alpha[:, None] * alpha[None, :]

fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(12, 5))

# Plot 1: CL_alpha vs AR
ax1.plot(AR, CL_alpha, 'o-')
ax1.set_xlabel('Aspect ratio, AR')
ax1.set_ylabel(r'$C_{L_\alpha}$ (per rad)')
ax1.set_title(r'$C_{L_\alpha}$ vs Aspect Ratio')
ax1.grid(True)

# Plot 2: CL vs alpha (x-axis in degrees)
for i, ar in enumerate(AR):
    ax2.plot(alpha_deg, CL[i], label=f'AR = {ar:.1f}')
ax2.set_xlabel(r'$\alpha$ (deg)')
ax2.set_ylabel(r'$C_L$')
ax2.set_title(r'$C_L$ vs $\alpha$')
ax2.legend(fontsize=8)
ax2.grid(True)

ax3.plot(AR, LD_max, 'o-')
ax3.set_xlabel('Aspect ratio, AR')
ax3.set_ylabel(r'$L/D_{max}$')
ax3.set_title(r'$L/D_{max}$ vs Aspect Ratio')
ax3.grid(True)

plt.tight_layout()
plt.show()