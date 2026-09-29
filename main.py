import numpy as np
import matplotlib.pyplot as plt
from matplotlib import cm
from mpl_toolkits.mplot3d import Axes3D 
import scipy.io

from rk45 import rk45
from tgo_min import tgo_init
from a0 import initAcc
from barriers import barriers
from divert import divert
from sliding import sliding
from saturation import saturation
from landing import evaluate_landing
from TerrainMap.unityTerrainController import UnityTerrainController

# Initial conditions
r0 = np.array([704, 145, 721])
v0 = np.array([-55.942177385232,22.8833761299102,-83.8070545831464])
m0 = 1905.0

# Terminal conditions
rf = np.array([453, 786, 145])
vf = np.array([0,0,0.5])
tf = tgo_init(r0, v0, rf, vf) + 20

# Query once before guidance initialization. Unity returns the completed
# main-thread calculation through the synchronized request protocol.
highest = UnityTerrainController().get_highest_point()

# Params
eps = 0.1
N = int(10*tf + 1)
t0 = 0.0
a0, t_last, rho_init, terrain_height = initAcc(r0, v0, rf, vf, eps, tf, highest)
Isp = 225
tau = 5/90
m_min = m0 - 450
g = np.array([0,0,-3.7114])
ge = 9.807
k1, k2 = 0.2, 0.8*np.diag([1,1,1])
Tmax = 10*3100/np.sqrt(3)
ap_max = 0.3*(Tmax/m_min)

y0 = np.concat([r0,v0,[m0],a0])
state = {'t_last': 0.0,
         "rho_last": rho_init,
         "terrain_height": terrain_height,
         "thrust_scale": np.ones(3),
         "next_disturbance_time": 0.05,
         "accepted_steps": 0,
         "saturated_steps": 0}
rng = np.random.default_rng(0)
T_max = 10*3100
TERMINAL_CLEARANCE_TOLERANCE = 35.0

def f(t,y):

    tgo = max(tf - t, 1e-6)
    r = y[0:3]
    v = y[3:6]

    ZEM = rf - (r + v*tgo + 0.5*g*tgo**2)
    ZEV = vf - (v + g*tgo)

    _, p = divert(r, state['rho_last'])

    _, s2 = sliding(r,rf,v,vf,tgo)
    phi = k1*ap_max + np.dot((k2/12),np.abs(p))*(tgo**2)

    a_ogl = 6*ZEM/(tgo**2) - 2*ZEV/tgo
    divert_acc = (p/12)*tgo**2
    a_smc = -phi*saturation(s2,eps)

    a = a_ogl + divert_acc + a_smc

    T = np.array([y[7],y[8],y[9]])*y[6]

    T_mag = np.linalg.norm(T)
    T_dir = T/T_mag
    if T_mag > T_max:
        T = T_max*T_dir
    else:
        T = T_mag*T_dir

    # One seeded realization is held fixed across every RK trial stage. It is
    # advanced only after an accepted step in ``accepted_step`` below.
    T = T*state['thrust_scale']
    
    ap = np.array([0,0,0])

    dx = np.array([y[3],
                   y[4],
                   y[5],
                   g[0] + (T[0]/y[6]) + ap[0],
                   g[1] + (T[1]/y[6]) + ap[1],
                   g[2] + (T[2]/y[6]) + ap[2],
                   -np.linalg.norm(T)/(Isp*ge),
                   (a[0] - y[7])/tau,
                   (a[1] - y[8])/tau,
                   (a[2] - y[9])/tau])
    
    return dx

def accepted_step(t, y):
    """Commit perception, barrier, disturbance, and diagnostics after acceptance."""
    r = y[0:3]
    rho, t_last, terrain_height = barriers(
        r,
        rf,
        highest,
        state['rho_last'],
        state['t_last'],
        t=t,
        terrain_height_last=state['terrain_height'],
    )
    state['rho_last'] = rho
    state['t_last'] = t_last
    state['terrain_height'] = terrain_height

    while t >= state['next_disturbance_time']:
        state['thrust_scale'] = rng.uniform(0.95, 1.05, size=3)
        state['next_disturbance_time'] += 0.05

    state['accepted_steps'] += 1
    if np.linalg.norm(y[7:10])*y[6] > T_max:
        state['saturated_steps'] += 1


def landing_event(t, y):
    """Classify success and safety failures using accepted physical states."""
    return evaluate_landing(
        t,
        y,
        rf,
        vf,
        state['terrain_height'],
        m_min,
        T_max,
        tf,
        clearance_tolerance=TERMINAL_CLEARANCE_TOLERANCE,
    )


t,y,run_info = rk45(
    f,
    t0,
    y0,
    rf,
    tf=tf,
    on_accepted_step=accepted_step,
    terminal_event=landing_event,
    return_info=True,
)
run_info["thrust_saturation_fraction"] = (
    state['saturated_steps']/state['accepted_steps'] if state['accepted_steps'] else 0.0
)

np.savez(
    'rk45_results.npz',
    t=t,
    y=y,
    success=run_info['success'],
    termination_reason=run_info['reason'],
    thrust_saturation_fraction=run_info['thrust_saturation_fraction'],
)


pass
