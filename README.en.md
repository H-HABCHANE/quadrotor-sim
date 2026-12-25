# Quadrotor: from physics model to embedded firmware

*[Version française](README.md) — detailed docs are in French in [`docs/`](docs/).*

**[Energy study](docs/phase7_energie.md)** — A 27-case comparison of hover power and dynamic simulation, including a C++17 cross-check of the Python energy estimates from raw rotor speeds. [Results](results/energy_design.csv)

**[Multidisciplinary optimization with GEMSEO and OpenMDAO](docs/phase8_mdo.md)** — Mass/endurance Pareto front with mixed variables and uncertainties. Both tools agree within 0.01 g on 23 cases, cross-checked by a grid search.

**[Fixed-wing eVTOL preliminary sizing](docs/phase9_evtol.md)** — Lifting-line and vortex-lattice wing models (within 0.2 % of a published reference), loads, balance and take-off mass optimized with OpenMDAO.

**[Air data computer in C++17](docs/phase10_avionique.md)** — Avionics model for a training simulator: 12 requirements traced to 12 tests, pitot and static port failures, two-channel comparator, ARINC 429 words. Cross-checked against Python on 5,000 points.

**[Aircraft performance database generator](docs/phase11_performance.md)** — Take-off, climb and cruise tables for a regional turboprop in a traceable SQL database. Teaching model tuned on 4 public ATR 72-600 figures; 19 of the other 21 are matched within 5 %. Not for operational use.

A quadrotor simulator written from scratch in Python. It covers:

- **6-DOF dynamics:** quaternions, RK4 integration, first-order motors.
- **Cascaded controller:** the same architecture as PX4 / ArduPilot.
- **Sensors and estimation:** noisy, biased simulated sensors and an **error-state Kalman filter (ESKF)**.
- **Robustness:** Monte-Carlo flights with a drone that differs from the model.

The same trajectories then fly the real **PX4** autopilot in **Gazebo**. Finally, the controller is
ported to **C** and compiled into the firmware of a **Crazyflie 2.1+** nano-drone.

![figure eight](results/huit/animation.gif)

## Key results (all reproducible from this repo)

| What | Result |
|---|---|
| Figure-eight tracking (4 m × 2 m, ~1.6 m/s), true state | **4.7 cm RMS** (1.09 m without feedforward) |
| Same, simulated GPS + ESKF / motion capture + ESKF | 10.9 / 4.2 cm RMS |
| Attitude error: gyro only / Mahony filter / **ESKF** | 13.9° / 6.4° / **0.65°** |
| Monte-Carlo flights (mass ±20 %, inertia ±20 %, weak motor, gusts) | **80 / 80 successful** |
| PX4 v1.18 + Gazebo (x500), figure eight, with / without feedforward | 25.9 / 158 cm RMS |
| C controller vs Python controller (2000 random states) | max relative difference 2·10⁻⁶ (float32) |
| Simulated Crazyflie flown by the C code, simulated Flow deck | 4.6 cm RMS |
| Equivariant filter (EqF on SE₂(3), 3 symmetries) vs ESKF, same measurements, no compass, 90° initial heading error | converged flights: **left-error EqF 15/16**, ESKF 12/16, TG EqF 11/16, right-error EqF 3/16 ([details](docs/phase6_eqf.md)) |
| Automated tests | 36 (pytest) |

## Run it

```bash
pip install -r requirements.txt
python main.py tous                  # all scenarios -> results/<scenario>/
python main.py huit --capteurs gps   # fly on the ESKF estimate with noisy sensors
python main.py filtres               # ESKF vs Mahony vs gyro-only
python robustesse.py -n 40           # Monte-Carlo with model errors
python -m pytest -q

./px4/lancer_px4.sh --headless       # PX4 SITL + Gazebo (Docker)
python px4/offboard.py huit          # fly it in offboard mode via MAVSDK

./crazyflie/compiler_firmware.sh     # Crazyflie firmware with our controller (Docker)
python -m crazyflie.sil              # C controller tested in the simulator (ctypes)
```

## Gallery

| Takeoff | Step + 45° yaw | 3 N wind gust |
|---|---|---|
| ![décollage](results/decollage/animation.gif) | ![échelon](results/echelon/animation.gif) | ![vent](results/vent/animation.gif) |
| **Mission: 3 m square** | **Figure eight, simulated GPS + ESKF** | **Hover then figure eight (filter comparison)** |
| ![mission](results/mission/animation.gif) | ![huit gps](results/huit_gps/animation.gif) | ![filtres](results/filtres/animation.gif) |

## How it works

**Control:** four nested loops: position (P) → velocity (PI + feedforward) → attitude (P on quaternion
error) → body rates (PID). Each loop is about 3× faster than the one around it. A priority mixer protects roll and
pitch when the motors saturate.

**Estimation:** a 15-state ESKF over [δp, δv, δθ, δb_a, δb_g]. It predicts with the IMU at 500 Hz, then
corrects with GPS or motion capture, the barometer and the compass. It also estimates the IMU biases. The Mahony
filter assumes the accelerometer only measures gravity, so centripetal acceleration in turns fools it.

**Toward hardware:**
- `px4/` runs PX4 v1.18 + Gazebo Harmonic in an Ubuntu 24.04 container.
- `crazyflie/` contains the pure-C controller (`cascade.c`). The same file is tested in the simulator through
  ctypes, with a copy of the firmware mixer, and compiled as an out-of-tree controller in the official firmware.

## Bugs and lessons found along the way

- **Compass correction:** the Mahony filter applied it only when a 50 Hz measurement arrived, i.e. 1 step out of
  25. Found because a 10× larger gain did not reduce the error.
- **Vertical integral too slow:** with a 20 % heavier drone, it took more than 10 s to recover altitude. Fixed by
  doubling the gain.
- **Integral gain trade-off:** a stronger gain rejects wind better but leaves a tail after large moves.
  Conditional integration was tried and made things worse: under constant wind, the error never becomes small
  enough to start integrating.
- **PX4 offboard from the ground:** PX4's land detector and takeoff ramp delayed liftoff by about 3 s. Takeoff is
  now left to PX4, and offboard starts from hover.

## Status

Phases 1 to 3 are done (simulation, estimation, PX4 SITL). For phase 4, all the software is ready: the
firmware is built and the flight script is written. The first real flight is waiting for the hardware
(Crazyflie 2.1+, Flow deck v2, Crazyradio 2.0).

MIT License.
