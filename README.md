# ATLA — Adaptive Terrain-safe Landing Algorithm

<<<<<<< HEAD
Python/Unity simulation of the **Online Terrain Barrier Update (OTBU)** algorithm integrated with Multiple Sliding Surfaces–Optimal Terrain Avoidance Landing Guidance (MSS-OTALG) for powered descent over hazardous terrain.
=======
> Python simulation of the **ATLA** algorithm from *"Robust and Near-Fuel-Optimal Landing Guidance with Online Terrain Avoidance"* (Basar & Ghosh, Manuscript Under Preparation for IEEE RA-L). Implements real-time terrain barrier generation integrated with the MSS-OTALG guidance law for autonomous precision soft landing on Mars.
>>>>>>> f0df19073f22bfa18cdb09d55460dc91b31b4f98

The implementation accompanies:

> S. Z. Basar and S. Ghosh, *“Robust and Near-Fuel-Optimal Landing Guidance with Online Terrain Avoidance,”* manuscript under preparation for IEEE Robotics and Automation Letters.

<<<<<<< HEAD
## Contents
=======
1. [Project Overview](#1-project-overview)
2. [System Architecture](#2-system-architecture)
3. [Mathematical Foundations](#3-mathematical-foundations)
   - 3.1 [Equations of Motion](#31-equations-of-motion)
   - 3.2 [Time-to-Go Estimation](#32-time-to-go-estimation)
   - 3.3 [MSS-OTALG Guidance Law](#33-mss-otalg-guidance-law)
   - 3.4 [Sliding Mode Control](#34-sliding-mode-control)
   - 3.5 [ATLA Algorithm — Terrain Barrier Update](#35-atla-algorithm--terrain-barrier-update)
   - 3.6 [Divert Repulsion Field](#36-divert-repulsion-field)
   - 3.7 [Composite Acceleration Command (Full)](#37-composite-acceleration-command-full)
4. [Module Reference](#4-module-reference)
   - [`main.py`](#mainpy)
   - [`rk45.py`](#rk45py)
   - [`tgo_min.py`](#tgo_minpy)
   - [`a0.py`](#a0py)
   - [`barriers.py`](#barrierspy)
   - [`divert.py`](#divertpy)
   - [`sliding.py`](#slidingpy)
   - [`saturation.py`](#saturationpy)
   - [`show.py`](#showpy)
   - [`TerrainMap/unityTerrainController.py`](#terrainmapunityterraincontrollerpy)
   - [`TerrainMap/Assets/TerrainDataExporter.cs`](#terraindataexportercs)
5. [Unity Integration](#5-unity-integration)
6. [Repository Structure & Missing Files](#6-repository-structure--missing-files)
7. [Dependencies & Setup](#7-dependencies--setup)
8. [Running the Simulation](#8-running-the-simulation)
9. [Parameters Reference](#9-parameters-reference)
10. [Known Limitations & Future Work](#10-known-limitations--future-work)
11. [References](#11-references)
>>>>>>> f0df19073f22bfa18cdb09d55460dc91b31b4f98

- [Scope](#scope)
- [Current architecture](#current-architecture)
- [Guidance and terrain barriers](#guidance-and-terrain-barriers)
- [Repository layout](#repository-layout)
- [Installation](#installation)
- [Unity setup](#unity-setup)
- [Running the baseline](#running-the-baseline)
- [Results](#results)
- [Tests](#tests)
- [Optional experiments](#optional-experiments)
- [Parameters](#parameters)
- [Known limitations](#known-limitations)
- [References](#references)

## Scope

<<<<<<< HEAD
The repository contains:
=======
This repository is a Python/Unity simulation implementation of the **Adaptive Terrain-safe Landing Algorithm (ATLA)** algorithm, presented in:
>>>>>>> f0df19073f22bfa18cdb09d55460dc91b31b4f98

- A 3-DOF variable-mass powered-descent simulation.
- ZEM/ZEV optimal guidance with a first-order actuator model.
- MSS robust correction with a saturation boundary layer.
- Online polynomial terrain barriers generated from Unity elevation patches.
- A synchronized Python/Unity TCP interface.
- An adaptive RK45 integrator with accepted-step controller updates.
- Explicit landing and failure classification.
- Regression tests for the principal numerical and integration failure cases.

<<<<<<< HEAD
Unity currently supplies **exact local elevation grids** sampled from its `Terrain` object. The orthographic camera defines the sampled footprint, but rendered camera or depth images are not reconstructed. This should therefore be described as *Unity-provided local elevation maps*, not camera-based terrain reconstruction.
=======
ATLA generates terrain barrier functions on the fly using onboard elevation data (a world-coordinate-registered grid map from a downward-facing camera), and feeds them into the **Multiple Sliding Surfaces – Optimal Terrain Avoidance Landing Guidance (MSS-OTALG)** law from [[1]](#11-references) to steer the spacecraft away from hazardous terrain while achieving precision soft landing.
>>>>>>> f0df19073f22bfa18cdb09d55460dc91b31b4f98

The guidance frame is Python `[east, north, up]`. Unity uses `[east, up, north]`.

<<<<<<< HEAD
## Current architecture
=======
- **MSS-OTALG** [[1]](#11-references): the base guidance law, combining ZEM/ZEV optimal guidance, a terrain divert term, and a Multiple Sliding Surfaces (MSS) robust correction term
- **ATLA (Algorithm 1)**: online update of polynomial barrier functions $\rho_x, \rho_y, \rho_z$ at adaptive intervals, based on real-time terrain peak detection via H-maxima transform
- **Unity terrain simulation**: a Unity scene provides live elevation map data over TCP, substituting for an onboard depth camera in simulation
- **Adaptive RK45 integration**: trajectory propagation with variable step size
>>>>>>> f0df19073f22bfa18cdb09d55460dc91b31b4f98

```text
Startup
  │
  ├─ Query Unity's global terrain maximum
  ├─ Compute time-to-go and initial terrain barrier
  └─ Initialize acceleration, barrier cache and seeded disturbance
  │
  ▼
Adaptive RK45
  │
  ├─ Trial RK stages use cached barriers and one fixed disturbance
  │  (the ODE derivative is side-effect free)
  │
  └─ After an accepted step
       ├─ Request a new terrain patch when the update interval expires
       ├─ Update the barrier cache
       ├─ Advance the seeded disturbance process
       └─ Evaluate landing and safety termination conditions
  │
  ▼
rk45_results.npz
```

Persistent perception and controller state is changed only after RK45 accepts a step. Rejected trial stages cannot update terrain timestamps, replace barriers, resample thrust uncertainty, or issue Unity requests.

### Unity synchronization

<<<<<<< HEAD
Python sends every command with a unique `request_id`. Unity queues operations that touch Unity objects to its main thread and responds only after the requested work completes or times out.
=======
The mathematical basis of this implementation follows the paper [[ATLA]](#11-references) and the base guidance law from [[1]](#11-references). Notation is preserved from those works.
>>>>>>> f0df19073f22bfa18cdb09d55460dc91b31b4f98

```text
Python                                  Unity
  │                                       │
  ├─ move_and_export + request_id ───────►│ TCP worker
  │                                       ├─ queue main-thread request
  │                                       │
  │                                       ├─ move camera
  │                                       ├─ sample terrain
  │                                       └─ write request-specific JSON
  │                                       │
  ◄─ completion + request_id + filename ──┤
  │
  └─ validate, read and remove snapshot
```

<<<<<<< HEAD
Supported commands:
=======
---

### 3.3 MSS-OTALG Guidance Law

The base guidance law is **MSS-OTALG** [[1]](#11-references). The full guidance acceleration command is (Eq. (2) of [[ATLA]](#11-references)):

$$\mathbf{a}_c = \frac{6}{t_{go}^2}\,\text{ZEM} - \frac{2}{t_{go}}\,\text{ZEV} + \mathbf{p}\,\frac{t_{go}^2}{12} - \mathbf{\Phi}\,\text{sgn}(\mathbf{s}_2)$$

where $t_{go} \triangleq t_f - t$, and:

- **ZEM** (Zero Effort Miss): $$\text{ZEM} = \mathbf{r}_f^d - \left[\mathbf{r}(t) + \mathbf{v}\,t_{go} + \tfrac{1}{2}\mathbf{g}\,t_{go}^2\right]$$  
- **ZEV** (Zero Effort Velocity): $$\text{ZEV} = \mathbf{v}_f^d - \left[\mathbf{v}(t) + \mathbf{g}\,t_{go}\right]$$
- $$\mathbf{p}\,t_{go}^2/12$$: the **divert manoeuvre term**, where $$\mathbf{p} = [\dot{p}_{r_x}, \dot{p}_{r_y}, \dot{p}_{r_z}]^T$$ is the barrier repulsion gradient (see §3.6)
- $$-\mathbf{\Phi}\,\text{sgn}(\mathbf{s}_2)$$: the **MSS robust term** (see §3.4)

> **Implementation note**: The paper uses the hard sign function $\text{sgn}(\mathbf{s}_2)$. This implementation substitutes a **saturation function** with boundary layer width $\varepsilon = 0.1$ (via `saturation.py`) to eliminate high-frequency chattering in the numerical simulation:
> $$\text{sgn}(s_2) \;\approx\; \text{sat}(s_2,\,\varepsilon) = \begin{cases} s_2/\varepsilon & |s_2| < \varepsilon \\ \text{sgn}(s_2) & |s_2| \geq \varepsilon \end{cases}$$

---

### 3.4 Sliding Mode Control

The MSS robust term requires two sliding surfaces. **Surface 1** is the position error:

$$\mathbf{s}_1 = \mathbf{r} - \mathbf{r}_f^d, \qquad \dot{\mathbf{s}}_1 = \mathbf{v} - \mathbf{v}_f^d$$

**Surface 2** is the composite surface with time-varying gain (virtual controller gain $\Lambda = 2$):

$$\mathbf{s}_2 = \dot{\mathbf{s}}_1 + \frac{\Lambda}{t_{go}}\,\mathbf{s}_1$$

The gain $\Lambda/t_{go}$ contracts to infinity as $t_{go} \to 0$, ensuring finite-time convergence to the sliding surface.

The **switching gain matrix** $\mathbf{\Phi}$ is chosen to dominate the divert term and perturbation bounds:

$$\mathbf{\Phi} = k_1\,a_{p,max}\,\mathbf{I} + k_2\,\frac{|\mathbf{p}|}{12}\,t_{go}^2$$

where $k_1 = 0.2$, $k_2 = 0.8$, and $a_{p,max}$ is the maximum perturbation acceleration.

---

### 3.5 ATLA Algorithm — Terrain Barrier Update

**Algorithm 1** (from [[ATLA]](#11-references)) generates the polynomial barrier functions $\rho_i$ online. It is initialised with: estimated highest point $\mathbf{r}_H$, desired landing site $\mathbf{r}_f^d$, last update time $t_{last}$, safety margin $\delta$, update intervals $0 < \Delta t_1 < \Delta t_2$, switching distance $\Theta$, peak suppression level $\alpha$, and barrier order $m$.

```
Algorithm 1: Adaptive Terrain-safe Landing Algorithm (ATLA)
Initialise: rH, rf, tlast, δ, Δt1, Δt2, Θ, α, m

procedure ATLA(F, r, t):
  # 1. Set update interval based on distance to landing site
  if ‖r − rf‖ < Θ:  Δt ← Δt1
  else:              Δt ← Δt2

  if t − tlast ≥ Δt or t == 0:
    tlast ← t

    # 2. Peak detection on terrain height map F
    im     ← ExtendedMaxima(F, α)     # H-maxima transform, threshold α
    s      ← GetCentroids(im)         # centroids of regional maxima
    rpeak  ← max(s)                   # highest centroid

    # 3. Vertical barrier
    if rz − rHz > δ:
      ρz ← rHz + δ;   b ← rH         # use pre-estimated highest point
    else:
      ρz ← rpeakz + δ;  b ← rpeak    # switch to local peak from camera

    # 4. Lateral barriers (power-law curves anchored at b and rf)
    for ν = x, y:
      if bν > rfν:
        iν ← (bν − rfν)^m / (bz − rfz)
        jν ← (bν − rfν)^m − iν·bz
        kν ← rfν
        ρν ← (iν·rz + jν)^(1/m) + kν
      elif bν < rfν:
        pν ← (−bν + rfν)^m / (bz − rfz)
        qν ← (−bν + rfν)^m − pν·bz
        Tν ← −rfν
        ρν ← −((pν·rz + qν)^(1/m) + Tν)
      else:
        ρν ← Inf        # canyon case: no lateral barrier in this axis
```

**Notes on the algorithm:**

- The H-maxima transform (`ExtendedMaxima`) filters out noise peaks below threshold $\alpha$, retaining only significant terrain features. Implemented in Python via `skimage.morphology.extrema.h_maxima` (paper uses MATLAB `imextendedmax`).
- The vertical barrier switches from $\mathbf{r}_H$ (pre-estimated highest point from orbital images) to $\mathbf{r}_{peak}$ (onboard camera) once the spacecraft descends below $r_{H_z} + \delta$. This minimises guidance switching.
- The lateral barriers are polynomial curves of order $m = 0.5$ in $r_z$, shaped so they pass through both $\mathbf{b}$ and $\mathbf{r}_f^d$.
- **Corner case (canyon)**: if $b_\nu = r_{f\nu}^d$, $\rho_\nu = \infty$. The remaining defined barrier(s) plus $\rho_z$ still prevent a crash. In this implementation, `np.inf` is set for that axis.


---

### 3.6 Divert Repulsion Field

For each axis $i \in \{x, y, z\}$, given the signed distance from the barrier $d_i \triangleq r_i - \rho_i$, the repulsion gradient component is (Eq. (3) of [[ATLA]](#11-references)):

$$\psi_i = \frac{\ell_{2,i}}{d_i^2 + \ell_{1,i}}, \qquad \dot{p}_{r_i} = \frac{d_i\,\ell_{2,i}\,\ell_{3,i}\,e^{-\psi_i}}{(d_i^2 + \ell_{1,i})^2}$$

with constants $\ell_{1,i} = 1$, $\ell_{2,i} = 9500$, $\ell_{3,i} = 500$ for all $i$. This field is smooth, vanishes both on the barrier ($d_i \to 0$) and far from it ($d_i \to \infty$), and produces a repulsion lobe at intermediate distances.

---

### 3.7 Composite Acceleration Command (Full)

The complete MSS-OTALG guidance command, as implemented, is:

$$\mathbf{a}_c = \underbrace{\frac{6\,\text{ZEM}}{t_{go}^2} - \frac{2\,\text{ZEV}}{t_{go}}}_{\text{ZEM/ZEV optimal term}} + \underbrace{\mathbf{p}\,\frac{t_{go}^2}{12}}_{\text{ATLA divert term}} + \underbrace{-\mathbf{\Phi}\,\text{sat}(\mathbf{s}_2,\varepsilon)}_{\text{MSS robust term}}$$

This is passed through a first-order actuator lag (time constant $\tau$) and converted to thrust via $\mathbf{T} = \mathbf{a}_c \cdot m$.

---

## 4. Module Reference

### `main.py`

**Entry point.** Defines initial and terminal conditions, instantiates all guidance parameters, defines the ODE right-hand side `f(t, y)`, and calls the integrator.

| Symbol | Value | Description |
|---|---|---|
| `r0` | `[704, 145, 721]` m | Initial position (ENU-like frame) |
| `v0` | `[-55.9, 22.9, -83.8]` m/s | Initial velocity |
| `m0` | `1905` kg | Initial mass |
| `rf` | `[453, 786, 145]` m | Target landing site |
| `vf` | `[0, 0, 0.5]` m/s | Terminal velocity |
| `Isp` | `225` s | Engine specific impulse |
| `Tmax` | `8 × 3100 / √3` N | Maximum thrust magnitude |
| `m_min` | `1455` kg | Minimum (dry) mass |
| `tau` | `5/90` s | Actuator time constant |
| `eps` | `0.1` | SMC boundary layer width |

**State mutation note**: `state` dict is used as a closure to persist `t_last` and `rho_last` across ODE evaluations without making them global. This is required because RK45 sub-steps must not trigger unnecessary Unity queries.

---

### `rk45.py`

**Adaptive Runge-Kutta-Fehlberg (RK45) integrator.**

Implements the classic Dormand-Prince / Fehlberg Butcher tableau. At each step, both a 4th-order (`y4`) and 5th-order (`y5`) solution are computed. The local truncation error estimate is:

$$E = \max_i |y5_i - y4_i|$$

Step size is updated by:

$$h_{new} = 0.9 \cdot h \cdot \left(\frac{\text{tol}}{E}\right)^{0.2}$$

**Early termination** conditions:
- `‖r - rf‖ < 0.1` m (landing convergence)
- Any state element becomes non-finite

Default tolerance: `tol = 1e-6`, initial step size `h = 0.001` s.

---

### `tgo_min.py`

**Time-to-go initialisation via polynomial root finding.**

Solves the quartic $D t^4 + A t^2 + B t + C = 0$ using `np.roots`. Extracts the minimum real non-negative root as the energy-optimal $t_{go}$.

```python
tgo_init(r0, v0, rf, vf) -> tf  # final time = t_go,opt + 20s buffer
```

---

### `a0.py`

**Initial acceleration command computation.**

Evaluates the full composite guidance law at $t=0$ to provide a consistent initial condition for the actuator state $\mathbf{a}_c(0)$. This avoids a step discontinuity at $t=0^+$ and ensures the actuator dynamics start from the correct equilibrium.

```python
initAcc(r0, v0, rf, vf, eps, tf, highest, t=0) -> (a0, t_last, rho_init)
```

---

### `barriers.py`

**Real-time terrain barrier computation.**

Queries Unity terrain data via `UnityTerrainController`, applies h-maxima peak detection, and computes the 3D barrier surface $\boldsymbol{\rho}(r_z)$ as described in §3.5.

```python
barriers(r, rf, highest, rho_last, t_last, t) -> (rho, t_last)
```

**Caching**: If $|t - t_{last}| < \Delta t$, the previous `rho_last` is returned without a Unity query, saving TCP round-trips during RK45 sub-steps.


---

### `divert.py`

**Barrier repulsion field computation.**

```python
divert(r, rho) -> (d, p)
```

- `d = r - rho`: signed distance from barrier
- `p`: repulsion gradient vector (see §3.6)

---

### `sliding.py`

**Sliding mode surface computation.**

```python
sliding(r, rf, v, vf, tgo, lam=2) -> (s1, s2)
```

Returns $\mathbf{s}_1$ (position error) and $\mathbf{s}_2$ (composite sliding surface).

---

### `saturation.py`

**Vectorised saturation function with boundary layer.**

```python
saturation(x, width=1.0) -> np.ndarray
```

Implemented via `np.where` for efficient elementwise evaluation over the 3-vector sliding surface.

---

### `show.py`

**Post-processing visualisation.**

Loads `rk45_results.npz`, replays the trajectory through Unity's camera controller, and plots mass history and acceleration history using matplotlib.

Coordinate remapping: Unity uses a Y-up convention, so `r[i,1]` (Python z) maps to Unity Y and `r[i,2]` (Python y) maps to Unity Z:

```python
controller.move_camera(r[i,0], r[i,2], r[i,1])
```

---

### `TerrainMap/unityTerrainController.py`

**TCP client for the Unity terrain interface.** Located at `./TerrainMap/unityTerrainController.py`. Sends JSON-encoded commands to the `TerrainDataExporter` TCP server and deserialises the returned terrain height map.

| Method | Description |
|---|---|
| `send_command(command_dict)` | Low-level: opens a TCP connection, sends JSON, returns parsed JSON response |
| `move_camera(x, y, z)` | Moves the Unity orthographic camera to world position |
| `move_and_export(x, y, z)` | Atomic move + terrain export command |
| `load_terrain_data()` | Reads `terrain_data.json` from disk and returns `{x, y, z}` arrays |

The data schema returned by `load_terrain_data()`:

```json
{
  "x": [float, ...],   // 1D, length = resolution (world X coords)
  "y": [float, ...],   // 1D, length = resolution (world Z coords, Unity convention)
  "z": [[float, ...]]  // 2D (resolution × resolution), height values
}
```

Each call to `send_command` opens and closes a fresh TCP socket — there is no persistent connection. This keeps the protocol simple but adds per-call overhead; for high-frequency querying, connection pooling would reduce latency.

---

### `TerrainMap/Assets/TerrainDataExporter.cs`

**Unity-side TCP server.** Attached to a `GameObject` in the Unity scene. Runs a background `Thread` listening on `127.0.0.1:5555`. Also provides real-time **trajectory visualisation** via a `LineRenderer` component.

#### TCP Commands
>>>>>>> f0df19073f22bfa18cdb09d55460dc91b31b4f98

| Command | Behaviour |
|---|---|
| `move_camera` | Moves the orthographic camera on Unity's main thread and acknowledges completion. |
| `move_and_export` | Moves the camera, exports a request-specific terrain snapshot, then acknowledges completion. |
| `get_highest_point` | Searches the complete Unity heightmap and returns its world-coordinate maximum. |
| `clear_trajectory` | Clears the Unity trajectory renderer. See [Known limitations](#known-limitations). |

## Guidance and terrain barriers

### Dynamics

The state is

\[
\mathbf y = [\mathbf r,\mathbf v,m,\mathbf a_c]^T,
\]

with

\[
\dot{\mathbf r}=\mathbf v,
\qquad
\dot{\mathbf v}=\mathbf g+\frac{\mathbf T}{m},
\qquad
\dot m=-\frac{\|\mathbf T\|}{I_{sp}g_e},
\qquad
\dot{\mathbf a}_c=\frac{\mathbf a_{cmd}-\mathbf a_c}{\tau}.
\]

The nominal thrust vector is capped at 31,000 N before applying actuator uncertainty. A seeded component-wise multiplier in `[0.95, 1.05]` is held constant across all RK trial stages and updated on a fixed 0.05 s accepted-step schedule.

### Guidance command

The implemented command is

\[
\mathbf a_{cmd}=
\frac{6\,\mathrm{ZEM}}{t_{go}^2}
-\frac{2\,\mathrm{ZEV}}{t_{go}}
+\frac{\mathbf p}{12}t_{go}^2
-\mathbf\Phi\,\mathrm{sat}(\mathbf s_2,\varepsilon).
\]

Here

\[
\mathrm{ZEM}=\mathbf r_f-\left(\mathbf r+\mathbf v t_{go}+\frac{1}{2}\mathbf g t_{go}^2\right),
\]

\[
\mathrm{ZEV}=\mathbf v_f-(\mathbf v+\mathbf g t_{go}).
\]

The per-axis perturbation bound used by the MSS robustness term is derived from the total thrust limit as

\[
T_{axis}=\frac{10\times3100}{\sqrt 3}\ \mathrm{N}.
\]

The plant applies the 31,000 N limit to the nominal full-vector norm before the uncertainty multiplier.

### Barrier update

At each scheduled terrain update:

1. Python requests a synchronized Unity elevation patch.
2. The H-maxima transform identifies significant peak regions.
3. Each region is represented by its actual highest pixel rather than its centroid.
4. The highest candidate is selected; if no H-maximum exists, the global maximum pixel in the patch is used.
5. The vertical and lateral polynomial barriers are updated.

The update interval is 0.05 s within 1,000 m of the terminal point and 0.1 s otherwise.

For a canyon axis, `rho = inf` denotes an inactive lateral barrier. `divert.py` masks that axis explicitly and assigns it zero diversion, avoiding `inf/inf` and `NaN`.

The Unity global maximum is queried once at startup and replaces the earlier guessed highest point.

### Landing and termination

An accepted state is classified using:

- Position error no greater than 1 m.
- Velocity error no greater than 0.5 m/s.
- Valid terrain clearance at the terminal point.
- Mass above the 1,455 kg dry-mass limit.
- Unsaturated terminal thrust demand.
- Finite numerical state.

Possible termination reasons include:

```text
landed
terrain_impact
dry_mass_reached
non_finite_state
time_limit
```

## Repository layout

```text
ATLA/
├── main.py                              # baseline entry point
├── a0.py                                # initial guidance acceleration
├── barriers.py                          # baseline terrain barriers
├── divert.py                            # barrier repulsion gradient
├── landing.py                           # landing/failure classification
├── rk45.py                              # adaptive integrator
├── saturation.py
├── sliding.py
├── tgo_min.py
├── show.py                              # optional replay/plots
├── requirements.txt
├── pyproject.toml
├── tests/
│   ├── test_regressions.py
│   └── test_unity_controller.py
├── TerrainMap/
│   ├── unityTerrainController.py        # Python TCP client
│   ├── Assets/
│   │   └── TerrainDataExporter.cs       # Unity TCP server/exporter
│   ├── Packages/
│   └── ProjectSettings/
```

Unity-generated `Library/`, `Temp/`, `Logs/`, `.vs/` and user-settings directories are not source artifacts and should not be committed.

## Installation

Python 3.10 or newer is required. A normal virtual environment is sufficient; Conda and a lock file are not required for development.

PowerShell:

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

The dependency constraints are also declared in `pyproject.toml`. An editable installation is optional:

```powershell
pip install -e .
```

## Unity setup

The checked-in project currently identifies itself as Unity `6000.3.4f1`.

1. Open the `TerrainMap` directory as a Unity project.
2. Open the configured terrain scene.
3. Ensure `TerrainDataExporter` is attached to an active GameObject.
4. Assign the Unity `Terrain` and orthographic `Camera` references.
5. Confirm that TCP port 5555 is available.
6. Enter Play mode and verify `Server started on port 5555` in the Unity console.

No absolute terrain-data path needs to be configured. Request-specific filenames are returned by Unity and consumed by Python.

## Running the baseline

With Unity in Play mode, run from the repository root:

```powershell
python main.py
```

The simulation queries the Unity global terrain maximum, initializes its first barrier, integrates the trajectory and writes:

```text
rk45_results.npz
```

`show.py` can replay the saved trajectory in Unity and plot mass and acceleration, but its `output_path` currently needs to point to the desired NPZ file.

## Tests

The test suite covers:

<<<<<<< HEAD
- Accepted-step RK callbacks.
- Canyon-axis finite diversion.
- Robust peak selection and no-peak fallback.
- Landing, terrain-impact and terminal-clearance classification.
- Unity-to-Python coordinate conversion for the global maximum.
=======
Values from paper Table I [[ATLA]](#11-references), with code discrepancies noted.
>>>>>>> f0df19073f22bfa18cdb09d55460dc91b31b4f98

Run:

```powershell
python -m unittest discover -s tests -v
```

The tests do not require a running Unity instance.

## Parameters

| Parameter | Value |
|---|---:|
| Mars gravity | `[0, 0, -3.7114]` m/s² |
| Specific impulse | 225 s |
| Earth standard gravity for mass flow | 9.807 m/s² |
| Total thrust-norm limit | 31,000 N |
| Per-axis MSS robustness bound | `10*3100/sqrt(3)` ≈ 17,898 N |
| Initial mass | 1,905 kg |
| Dry mass | 1,455 kg |
| Actuator time constant | `5/90` s |
| Safety margin | 95.5 m |
| H-maxima threshold | 10 m |
| Barrier update interval, near/far | 0.05 / 0.1 s |
| Terrain switching distance | 1,000 m |
| Barrier order | 0.5 |
| SMC boundary-layer width | 0.1 |
| Terminal position tolerance | 1 m |
| Terminal velocity tolerance | 0.5 m/s |
| RK45 initial step | 0.001 s |
| RK45 absolute tolerance | `1e-6` |
| Unity terrain-patch resolution | 100 × 100 |
| Random seed | 0 |

Initial state:

```text
r0 = [704, 145, 721] m
v0 = [-55.942177, 22.883376, -83.807055] m/s
m0 = 1905 kg
```

Terminal state:

```text
rf = [453, 786, 145] m
vf = [0, 0, 0.5] m/s
```

## Known limitations

- Unity supplies exact `Terrain.SampleHeight` elevation maps; sensor noise, pose error, occlusion and depth reconstruction are not modeled.
- RK45 currently uses one absolute tolerance for states with different physical scales.
- Terrain impact is checked at accepted integration states rather than through root-located continuous event detection.
- `clear_trajectory` still touches the Unity trajectory renderer from the TCP worker path; normal guidance runs do not use this command.
- Unity communication is blocking and uses request-specific files; real-time latency has not yet been characterized.
- Most physical and algorithm parameters remain module-level constants rather than a validated runtime configuration.
- A versioned Monte Carlo validation harness is still planned.
- `show.py` retains a manually configured output path.

## References

<<<<<<< HEAD
1. Z. B. Sheikh and S. Ghosh, “Robust near-optimal landing guidance for hazardous terrain using multiple sliding surfaces,” *Advances in Space Research*, January 2025.
2. S. Z. Basar and S. Ghosh, “Fuel-optimal powered descent guidance for hazardous terrain,” *IFAC-PapersOnLine*, vol. 56, no. 2, pp. 6018–6023, 2023.
3. Y. Guo, M. Hawkins, and B. Wie, “Optimal feedback guidance algorithms for planetary landing and asteroid intercept,” AAS/AIAA Astrodynamics Specialist Conference, 2011.
4. P. Soille, *Morphological Image Analysis*. Springer, 1999.
5. NASA/JPL-Caltech/UArizona, HiRISE DTM, “Possible Vent in Ceraunius Fossae (ESP_029122_2065).”
=======
> **[ATLA]** S. Z. Basar and S. Ghosh, *"Robust and Near-Fuel-Optimal Landing Guidance with Online Terrain Avoidance,"* Manuscript Under Preparation for IEEE Robotics and Automation Letters (RA-L), 2025.

**References from the paper:**

> **[1]** Z. B. Sheikh and S. Ghosh, *"Robust near-optimal landing guidance for hazardous terrain using multiple sliding surfaces,"* Advances in Space Research, Jan. 2025.

> **[11]** P. Soille, *Morphological Image Analysis.* Springer Berlin Heidelberg, 1999. *(H-maxima transform)*

> **[13]** S. Z. Basar and S. Ghosh, *"Fuel-optimal powered descent guidance for hazardous terrain,"* IFAC-PapersOnLine, vol. 56, no. 2, pp. 6018–6023, 2023, 22nd IFAC World Congress.

> **[14]** Y. Guo, M. Hawkins, and B. Wie, *"Optimal feedback guidance algorithms for planetary landing and asteroid intercept,"* AAS/AIAA Astrodynamics Specialist Conference, 2011. *(Time-to-go estimation method)*

> **[15]** NASA/JPL-Caltech/UArizona, *"Possible Vent in Ceraunius Fossae (ESP\_029122\_2065),"* HiRISE DTM. [https://www.uahirise.org/dtm/ESP_029122_2065](https://www.uahirise.org/dtm/ESP_029122_2065) *(Martian terrain data used in simulations)*
>>>>>>> f0df19073f22bfa18cdb09d55460dc91b31b4f98
