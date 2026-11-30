import math
import numpy as np

def flat_earth_eom(t,x,amod):
    # Preallocate left hand side of equations
    dx = np.array((12,1))

    # Assign state variables

    ## Velocity
    u_b_mps = x[0]
    v_b_mps = x[1]
    w_b_mps = x[2]

    ## Angular Velocity
    p_b_rps = x[3]
    q_b_rps = x[4]
    r_b_rps = x[5]

    ## Euler Angles
    phi_rad = x[6]
    theta_rad = x[7]
    psi_rad = x[8]

    ## Position in NED CS
    px_n_m = x[9]
    py_n_m = x[10]
    pz_n_m = x[11]

    # Mass
    m_kg = amod([m_kg])

    # Moments of Inertia
    Jxz_b_kgm2 = amod([Jxz_b_kgm2])
    Jx_b_kgm2 = amod([Jx_b_kgm2])
    Jy_b_kgm2 = amod([Jy_b_kgm2])
    Jz_b_kgm2 = amod([Jz_b_kgm2])

    # Gravity
    gz_n_mps2 = 9.81

    # Air data calculation (Mach, altitude, AoA, AoS)

    # Atmosphere model


    # Gravity in BCS
    gx_b_mps2 = -math.sin(theta_rad) * gz_n_mps2
    gy_b_mps2 = math.sin(phi_rad) * math.cos(theta_rad) * gz_n_mps2
    gz_b_mps2 = math.cos(phi_rad) * math.cos(theta_rad) * gz_n_mps2

    # External forces
    Fx_b_kgmps2 = []
    Fy_b_kgmps2 = []
    Fz_b_kgmps2 = []

    # External moments
    l_b_kgm2ps2 = []
    m_b_kgm2ps2 = []
    n_b_kgm2ps2 = []

    # Translational Equations
    ## u
    dx[0] = (1/m_kg)*Fx_b_kgmps2 + gx_b_mps2 - w_b_mps*q_b_rps + v_b_mps*r_b_rps
    ## v
    dx[1] = (1/m_kg)*Fy_b_kgmps2 + gy_b_mps2 - u_b_mps*r_b_rps + w_b_mps*p_b_rps
    ## w
    dx[2] = (1/m_kg)*Fz_b_kgmps2 + gz_b_mps2 - v_b_mps*p_b_rps + u_b_mps*q_b_rps

    # Denominator for Rotational Equations
    den = Jx_b_kgm2*Jz_b_kgm2 - Jxz_b_kgm2**2

    #Rotational Equations
    ## p
    dx[3] = (Jxz_b_kgm2*(Jx_b_kgm2-Jy_b_kgm2+Jz_b_kgm2)*p_b_rps*q_b_rps -
             (Jz_b_kgm2*(Jz_b_kgm2-Jy_b_kgm2)+Jxz_b_kgm2**2)*q_b_rps*r_b_rps +
             Jz_b_kgm2*l_b_kgm2ps2 + Jxz_b_kgm2*n_b_kgm2ps2) / den
    ## q
    dx[4] = ((Jz_b_kgm2-Jx_b_kgm2)*r_b_rps*p_b_rps - 
             Jxz_b_kgm2*(p_b_rps**2-r_b_rps**2)+m_b_kgm2ps2) / Jy_b_kgm2
    ## r
    dx[5] = (-Jxz_b_kgm2*(Jx_b_kgm2-Jy_b_kgm2+Jz_b_kgm2)*q_b_rps*r_b_rps -
             (Jx_b_kgm2*(Jx_b_kgm2-Jy_b_kgm2)+Jxz_b_kgm2**2)*p_b_rps*q_b_rps +
             Jxz_b_kgm2*l_b_kgm2ps2 + Jx_b_kgm2*n_b_kgm2ps2) / den

    # Kinematic Equations
    dx[6] = []
    dx[7] = []
    dx[8] = []

    # Position (Navigation) Equations
    dx[9] = []
    dx[10] = []
    dx[11] = []

    return dx