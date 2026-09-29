# OTBU — Online Terrain Barrier Update

Python/Unity simulation of the **Online Terrain Barrier Update (OTBU)** algorithm integrated with Multiple Sliding Surfaces–Optimal Terrain Avoidance Landing Guidance (MSS-OTALG) for powered descent over hazardous terrain.

The implementation accompanies:

> S. Z. Basar and S. Ghosh, *“Robust and Near-Fuel-Optimal Landing Guidance with Online Terrain Avoidance,”* manuscript under preparation for IEEE Robotics and Automation Letters.

## Contents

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

The repository contains:

- A 3-DOF variable-mass powered-descent simulation.
- ZEM/ZEV optimal guidance with a first-order actuator model.
- MSS robust correction with a saturation boundary layer.
- Online polynomial terrain barriers generated from Unity elevation patches.
- A synchronized Python/Unity TCP interface.
- An adaptive RK45 integrator with accepted-step controller updates.
- Explicit landing and failure classification.
- Regression tests for the principal numerical and integration failure cases.

Unity currently supplies **exact local elevation grids** sampled from its `Terrain` object. The orthographic camera defines the sampled footprint, but rendered camera or depth images are not reconstructed. This should therefore be described as *Unity-provided local elevation maps*, not camera-based terrain reconstruction.

The guidance frame is Python `[east, north, up]`. Unity uses `[east, up, north]`.

## Current architecture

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

Python sends every command with a unique `request_id`. Unity queues operations that touch Unity objects to its main thread and responds only after the requested work completes or times out.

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

Supported commands:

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

- Accepted-step RK callbacks.
- Canyon-axis finite diversion.
- Robust peak selection and no-peak fallback.
- Landing, terrain-impact and terminal-clearance classification.
- Unity-to-Python coordinate conversion for the global maximum.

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

1. Z. B. Sheikh and S. Ghosh, “Robust near-optimal landing guidance for hazardous terrain using multiple sliding surfaces,” *Advances in Space Research*, January 2025.
2. S. Z. Basar and S. Ghosh, “Fuel-optimal powered descent guidance for hazardous terrain,” *IFAC-PapersOnLine*, vol. 56, no. 2, pp. 6018–6023, 2023.
3. Y. Guo, M. Hawkins, and B. Wie, “Optimal feedback guidance algorithms for planetary landing and asteroid intercept,” AAS/AIAA Astrodynamics Specialist Conference, 2011.
4. P. Soille, *Morphological Image Analysis*. Springer, 1999.
5. NASA/JPL-Caltech/UArizona, HiRISE DTM, “Possible Vent in Ceraunius Fossae (ESP_029122_2065).”
