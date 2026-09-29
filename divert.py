import numpy as np

def divert(r, rho):

# Dist from barrier

    r = np.asarray(r, dtype=float)
    rho = np.asarray(rho, dtype=float)
    active = np.isfinite(rho)
    d = np.full_like(r, np.inf)
    d[active] = r[active] - rho[active]

# Params

    l1 = np.array([1,1,1])
    l2 = np.array([1,1,1])*9500.0
    l3 = np.array([1,1,1])*500.0

# Augmentation

    p = np.zeros_like(r)
    active_d = d[active]
    phi = l2[active]/(active_d**2 + l1[active])
    b = np.exp(-phi)
    p[active] = (
        active_d*l2[active]*l3[active]*b
        / ((active_d**2 + l1[active])**2)
    )

    
    return d, p
