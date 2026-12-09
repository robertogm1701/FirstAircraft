import numpy as np

def sphere():
    ## Define vehicle (regulation bowling ball, modeled as a solid sphere)
    g_mps2 = 9.80665
    rho0_kgpm3 = 1.225                # sea-level density, used for Vterm

    d_sphere_m = 0.2159               # 8.5 in diameter
    r_sphere_m = d_sphere_m / 2
    m_sphere_kg = 7.26                # 16 lb
    J_sphere_kgm2 = 0.4 * m_sphere_kg * r_sphere_m**2

    Aref_m2 = np.pi * r_sphere_m**2   # frontal area
    CD_approx = 0.47                  # smooth sphere, subcritical Re
    Vterm_mps = np.sqrt(2 * m_sphere_kg * g_mps2 / (rho0_kgpm3 * CD_approx * Aref_m2))

    ## Aircraft model properties
    vmod = {"m_kg" : m_sphere_kg, \
            "Jxz_b_kgm2" : 0, \
            "Jx_b_kgm2" : J_sphere_kgm2, \
            "Jy_b_kgm2" : J_sphere_kgm2, \
            "Jz_b_kgm2" : J_sphere_kgm2, \
            "CD_approx" : CD_approx, \
            "Aref_m2" : Aref_m2, \
            "Vterm_mps" : Vterm_mps}
    return vmod

def BowlingBall():
    ## Define vehicle (regulation bowling ball, modeled as a solid sphere)
    g_mps2 = 9.80665
    rho0_kgpm3 = 1.225                # sea-level density, used for Vterm

    d_sphere_m = 0.2159               # 8.5 in diameter
    r_sphere_m = d_sphere_m / 2
    m_sphere_kg = 7.26                # 16 lb
    J_sphere_kgm2 = 0.4 * m_sphere_kg * r_sphere_m**2

    Aref_m2 = np.pi * r_sphere_m**2   # frontal area
    CD_approx = 0.47                  # smooth sphere, subcritical Re
    Vterm_mps = np.sqrt(2 * m_sphere_kg * g_mps2 / (rho0_kgpm3 * CD_approx * Aref_m2))

    ## Aircraft model properties
    vmod = {"m_kg" : m_sphere_kg, \
            "Jxz_b_kgm2" : 0, \
            "Jx_b_kgm2" : J_sphere_kgm2, \
            "Jy_b_kgm2" : J_sphere_kgm2, \
            "Jz_b_kgm2" : J_sphere_kgm2, \
            "CD_approx" : CD_approx, \
            "Aref_m2" : Aref_m2, \
            "Vterm_mps" : Vterm_mps}
    return vmod