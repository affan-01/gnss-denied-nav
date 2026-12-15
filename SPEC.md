# SPEC — GNSS-Denied Drone Navigation (Simulation)

**Working name:** `gnss-denied-nav`
**Owner:** Mohammed Affan
**Status:** Draft v0.1 — 2026-12-15
**Platform:** Windows 11, native (no WSL, no Linux VM)

---

## 1. Summary

Build a simulated quadcopter that keeps navigating when GPS is lost. The drone flies a waypoint mission in Webots. Partway through the flight, GPS is cut and the drone must keep estimating its position using only onboard sensors: IMU, compass, a downward camera and a downward rangefinder. It then finishes the mission using that estimate.

Position is estimated by fusing:

1. **Visual odometry (VO):** relative motion from consecutive downward camera frames.
2. **Map matching:** absolute position fixes from comparing the camera view against a geo-referenced reference map.

These are combined with IMU data in an Extended Kalman Filter (EKF).

The main output is measured results: how much each component reduces drift compared with dead reckoning, across repeatable scenarios.

## 2. Goals

- G1. Learn the foundations of state estimation: frames, sensor models, the EKF and outlier rejection.
- G2. Produce a portfolio and research piece that shows quantitative results, not just a demo video.
- G3. Run fully on Windows with Python and free tools.
- G4. Keep it modular, so later stages (multi-drone, real flight logs, ROS 2) build on it.

## 3. Non-goals

- No weapons, targeting, payload release or engagement logic. The scope is navigation and state estimation only.
- No ROS 2, PX4 or Gazebo in v1.
- No real hardware in v1.
- No full 3D SLAM. The ground is treated as roughly flat (planar scene assumption).
- No deep-learning-based VO in v1. Classical computer vision comes first.

## 4. Environment

| Item | Choice |
|---|---|
| OS | Windows 11 |
| Machine | Ryzen 5 7600, 32 GB RAM, Radeon RX 7700 XT |
| Simulator | Webots (latest stable, R2025a or newer) |
| Vehicle | Webots built-in `Mavic2Pro` PROTO |
| Language | Python 3.11 or 3.12 (64-bit) |
| Core libraries | numpy, scipy, opencv-python, pandas, matplotlib, pyyaml |
| Optional ML | PyTorch (ROCm Windows build if the GPU is supported, otherwise CPU or torch-directml). Not required for v1. |
| Controller mode | Webots **extern controller**, so the code runs from your own virtual environment and IDE (`webots-controller.exe`) |
| Version control | Git + GitHub |

## 5. System architecture

```
              ┌──────────────── Webots world ────────────────┐
              │ Mavic2Pro: IMU, gyro, compass, GPS,          │
              │ gimbal camera (nadir), down rangefinder      │
              │ Supervisor: ground-truth pose (eval only)    │
              └───────────────┬──────────────────────────────┘
                              │ sensor readings @ sim step
              ┌───────────────▼──────────────┐
              │ sensors/ (adapters, noise,   │
              │ GPS on/off/spoof switch)     │
              └───┬─────────┬────────┬───────┘
                  │         │        │
        ┌─────────▼──┐ ┌────▼────┐ ┌─▼────────────┐
        │ vo/        │ │ mapmatch│ │ imu / compass│
        │ frame→frame│ │ / abs   │ │ / altimeter  │
        │ velocity   │ │ position│ │              │
        └─────────┬──┘ └────┬────┘ └─┬────────────┘
                  └─────────▼────────┘
                    ┌──────────────┐
                    │ estimator/   │  EKF + gating
                    │ state x̂, P   │
                    └──────┬───────┘
                           │ estimated pose
                    ┌──────▼───────┐      ┌───────────┐
                    │ guidance/ +  │─────►│ motors    │
                    │ control/     │      └───────────┘
                    └──────────────┘

 logger/ ── records everything + ground truth ──► eval/ (metrics, plots)
```

**Key rule:** ground truth from the Supervisor is used **only** by the logger and evaluation code. The estimator and controller must never read it. Enforce this with module boundaries and a test.

## 6. Functional requirements

### 6.1 Simulation and world

- **FR-1** A Webots world with a large flat ground plane textured with a real-looking aerial or satellite image (at least 1 km × 1 km), so there are features for VO and map matching.
- **FR-2** The world is fully configurable from a YAML scenario file: start pose, waypoints, altitude, GPS-loss time, lighting, sensor noise and random seed.
- **FR-3** The camera gimbal is pitched to nadir (straight down, −90°) for the whole flight.
- **FR-4** A downward rangefinder (`DistanceSensor`) is added through the PROTO's extension slot, or through a copied PROTO, to measure height above ground.
- **FR-5** The reference map used for matching must **not** be pixel-identical to the ground texture. Use a different resolution and add blur, colour or brightness shifts, or use imagery of the same area from a different date, so matching isn't trivially perfect.

### 6.2 Sensors (`sensors/`)

- **FR-6** Adapters read the IMU (accelerometer and gyro), inertial unit, compass, GPS, camera and rangefinder, and timestamp every reading with simulation time.
- **FR-7** Configurable noise models: Gaussian noise plus bias random walk for the IMU, and Gaussian noise for GPS, compass and rangefinder.
- **FR-8** GPS modes: `nominal`, `denied` (no output after time t) and `spoofed` (a smooth offset that grows over time). Spoofing exists only to test detection (stretch goal SG-2).

### 6.3 Flight control (`control/`, `guidance/`)

- **FR-9** A cascaded PID controller (position → velocity → attitude → motor mixing) that holds altitude and heading.
- **FR-10** A waypoint follower with acceptance radius, cruise speed and heading-to-next-waypoint behaviour.
- **FR-11** The controller takes its position and velocity from **either** GPS or the estimator, chosen by config. After GPS loss, it must fly on the estimate.
- **FR-12** Safety behaviour: if estimator uncertainty (the trace of position covariance) goes above a threshold, the drone holds position and hovers instead of continuing.

### 6.4 Visual odometry (`vo/`)

- **FR-13** Detect and track features between consecutive frames (ORB or Shi-Tomasi corners + Lucas-Kanade optical flow).
- **FR-14** Robustly estimate the frame-to-frame transform (homography or affine with RANSAC) under the planar ground assumption.
- **FR-15** Convert pixel motion into metric horizontal velocity using rangefinder altitude, camera intrinsics and attitude compensation (removing rotation-induced flow using the gyro and attitude).
- **FR-16** Output velocity plus a quality score (inlier count or ratio). Reject frames below a minimum quality.

### 6.5 Map matching (`mapmatch/`)

- **FR-17** Load a geo-referenced reference map with a pixel-to-world transform.
- **FR-18** Given the current camera frame, estimated heading, altitude and a predicted position, crop a search window from the map and register the frame against it. Start with feature matching + RANSAC homography, then try normalized cross-correlation as a comparison.
- **FR-19** Output an absolute horizontal position fix with a covariance and confidence score.
- **FR-20** Matching runs at a lower rate than VO (for example 1–2 Hz) and must be able to fail cleanly, returning "no fix".

### 6.6 Estimator (`estimator/`)

- **FR-21** EKF state (minimum): position (3), velocity (3), yaw (1), plus accelerometer bias (3) as a stretch.
- **FR-22** Prediction step driven by IMU acceleration rotated into the world frame.
- **FR-23** Measurement updates: GPS position (when available), VO velocity, map-match position, rangefinder altitude, compass yaw.
- **FR-24** Mahalanobis or chi-square gating on every update. Rejected measurements are logged with the reason.
- **FR-25** Expose the state, covariance and per-update innovations for logging.

### 6.7 Logging and evaluation (`logger/`, `eval/`)

- **FR-26** Log every run to a folder: config snapshot, ground truth, raw sensor data, estimates, covariance, innovations, accepted and rejected updates, and timing.
- **FR-27** An evaluation script computes the metrics in §8 and generates plots: trajectory overlay, error over time, error vs distance travelled, and 3σ consistency bounds.
- **FR-28** A batch runner executes N seeds × M scenarios headless (`webots --batch --mode=fast --no-rendering`) and builds a summary table.

## 7. Non-functional requirements

- **NFR-1** Runs on the stated Windows machine. Estimator + VO + map matching keep up with real time at a camera rate of at least 10 Hz in fast mode.
- **NFR-2** Deterministic: the same seed and config give the same results.
- **NFR-3** Unit tests (pytest) for frame transforms, EKF predict/update, VO on synthetic image pairs and map matching on synthetic crops.
- **NFR-4** No ground-truth leakage. A test asserts that the estimator and controller modules don't import the Supervisor or ground-truth APIs.
- **NFR-5** One command reproduces any reported figure from its config.
- **NFR-6** Code style: type hints, ruff + black, short README per module.

## 8. Metrics

| Metric | Definition |
|---|---|
| ATE (RMSE) | Root-mean-square horizontal position error over the GPS-denied segment |
| Drift rate | Final horizontal error ÷ distance flown since GPS loss (%) |
| Max error | Largest horizontal error during the GPS-denied segment |
| Mission success | All waypoints reached within the acceptance radius, no failsafe triggered |
| Consistency | % of time the true error is inside the 3σ bound (NEES as a stretch) |
| Map-match availability | % of attempts that return an accepted fix |
| Compute | Mean and p95 processing time per frame for VO and map matching |

**Baselines to compare** (each one a config flag):

1. IMU-only dead reckoning
2. IMU + VO
3. IMU + VO + map matching (full system)
4. GPS nominal (upper bound)

## 9. Scenarios

| ID | Description |
|---|---|
| S1 | Straight 1 km leg at 60 m altitude. GPS lost at 100 m. |
| S2 | 4-waypoint square, 2 km total. GPS lost after waypoint 1. |
| S3 | S2 over low-texture terrain (fields, water) to stress VO and map matching |
| S4 | S2 with sensor noise and IMU bias doubled |
| S5 | S2 at 30 m and 120 m altitude (scale sensitivity) |
| S6 (stretch) | GPS spoofing: a slowly growing offset is injected and must be detected |

Each scenario runs for at least 10 seeds.

## 10. Milestones

| # | Milestone | Done when |
|---|---|---|
| M0 | Setup | Webots installed, extern Python controller runs from the venv, repo scaffolded, CI runs pytest |
| M1 | Hover and waypoints on GPS | Mavic flies S2 on GPS using your own PID cascade |
| M2 | Logging and evaluation harness | Ground truth and sensors logged, plots generated, batch runner works |
| M3 | Dead-reckoning baseline | IMU-only EKF runs and baseline 1 numbers exist |
| M4 | Visual odometry | VO velocity matches the true velocity within a stated error on S1, and IMU + VO beats dead reckoning |
| M5 | Map matching | Fixes are accepted on S1 and S2, with error and availability reported |
| M6 | Closed loop on the estimate | The drone completes S1–S2 after GPS loss while flying on the estimate, with the failsafe working |
| M7 | Experiments and write-up | All scenarios × seeds run, results table and plots done, README / short report written, demo video recorded |

## 11. Acceptance criteria (v1 done)

- The full system completes S1 and S2 after GPS loss in ≥ 90% of seeds.
- The full system's drift rate is clearly lower than both IMU-only and IMU + VO on S1–S2, with the numbers reported.
- The 3σ bound contains the true error ≥ 90% of the time on S1–S2 (the filter isn't overconfident).
- Every figure in the report regenerates from one command.
- The README explains the method, assumptions, results and limitations honestly.

## 12. Repository layout

```
gnss-denied-nav/
├── worlds/               # .wbt files, textures
├── protos/               # modified Mavic PROTO (rangefinder)
├── maps/                 # reference map + georef metadata
├── configs/scenarios/    # S1..S6 YAML
├── src/gdn/
│   ├── sensors/
│   ├── control/
│   ├── guidance/
│   ├── vo/
│   ├── mapmatch/
│   ├── estimator/
│   ├── logger/
│   └── common/           # frames, transforms, types
├── controllers/          # thin Webots entrypoint(s)
├── eval/                 # metrics, plots, batch runner
├── tests/
├── runs/                 # gitignored outputs
└── README.md
```

## 13. Risks and mitigations

| Risk | Mitigation |
|---|---|
| Ground texture too repetitive or low-detail, so VO and matching fail | Use high-resolution real imagery, check feature counts in M0, and keep S3 as a deliberate stress test |
| Map matching is unrealistically easy (same image) | Enforce FR-5 and report results with and without degradation |
| EKF tuning eats all the time | Start with a position + velocity filter only, tune on S1, add bias states later |
| Python too slow | Downscale frames, run matching at a low rate, profile before optimising |
| Flat-ground assumption breaks | State it as a v1 limitation; use terrain elevation as a v2 extension |
| Webots extern controller quirks on Windows | Prove a minimal extern controller in M0 before writing anything else |

## 14. Stretch goals (v2+)

- **SG-1** Multi-drone: shared map-match fixes between drones (links to the cooperative search project).
- **SG-2** GPS spoofing detection: flag inconsistency between GPS and the vision-based estimate, using innovation monitoring.
- **SG-3** Learned feature matching (SuperPoint/LightGlue-style) compared against ORB.
- **SG-4** Validate VO on a real public drone dataset (EuRoC MAV, UZH-FPV).
- **SG-5** Port to ROS 2 + PX4 on Linux during the master's.
- **SG-6** Terrain elevation: a non-flat world, with map matching using a digital elevation model.

## 15. Open questions

- Q1. Which aerial imagery source and licence to use for the ground texture and reference map?
- Q2. Error-state EKF or plain EKF? Start plain, decide at M5.
- Q3. Target camera resolution and frame rate (accuracy vs speed)?
- Q4. Publish the write-up as a GitHub README only, or also as a short arXiv-style PDF for master's applications?
