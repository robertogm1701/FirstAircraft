import numpy as np
from MTOW import p_design
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from aero import wing, aero

MTOW,S,P, V_stall, V_c, V_max, AR = wing()
CL_c,CL_TO,CL_R,CL_max = aero()

b = np.sqrt(AR*S)
lam = 0.75
c_root = 1
MAC = c_root * 2 / 3 * ((1 + lam + lam**2) / (1 + lam))
