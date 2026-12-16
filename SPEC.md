# SPEC — GNSS-Denied Drone Navigation (Simulation)

**Working name:** `gnss-denied-nav`
**Owner:** Mohammed Affan
**Status:** Draft v0.3 — 2026-12-16 (gate course is the main mission)
**Platform:** Windows 11, native (no WSL, no Linux VM)

---

## 1. Summary

**The mission is a gate course.** A simulated quadcopter in Webots must fly through an ordered sequence of rectangular gates. Partway through the course, GPS is cut and the drone must keep going using only onboard sensors: IMU, compass, a forward camera, a downward camera and a downward rangefinder. It must still pass every remaining gate, flying on its own state estimate.

Two things make this hard, and the project is about both:

1. **Seeing the gates (perception).** A forward-facing camera detects each gate with classical OpenCV (colour segmentation, quad fitting, `solvePnP`) and gives the gate pose relative to the drone. The gate positions given to the drone in advance are deliberately imperfect, so it has to detect gates to fly through them.
2. **Knowing where it is without GPS (estimation).** Position is estimated by fusing, in an Extended Kalman Filter (EKF) with IMU data:
   - **Visual odometry (VO):** relative motion from consecutive downward camera frames.
   - **Map matching:** absolute position fixes from comparing the downward view against a geo-referenced reference map.
   - **Gate landmarks:** each detected gate with a known prior pose gives an absolute-position correction.

Gate detection and estimation feed each other. Gates are the targets and also act as landmarks, and a good estimate tells the detector where to expect the next gate.

The main output is measured results: gate-passing success and accuracy after GPS loss, and how much each component (VO, map matching, gate landmarks) reduces drift compared with dead reckoning, across repeatable scenarios.

## 2. Goals

- G0. Fly a gate course autonomously, before and after GPS loss, with vision-based gate detection.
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
              │ gimbal camera (nadir), down rangefinder,     │
              │ forward camera, gate PROTOs                  │
              │ Supervisor: ground-truth pose (eval only)    │
              └───────────────┬──────────────────────────────┘
                              │ sensor readings @ sim step
              ┌───────────────▼──────────────┐
              │ sensors/ (adapters, noise,   │
              │ GPS on/off/spoof switch)     │
              └───┬─────────┬────────┬───────┘
                  │         │        │
        ┌─────────▼──┐ ┌────▼────┐ ┌─▼────────────┐ ┌──────────────┐
        │ vo/        │ │ mapmatch│ │ imu / compass│ │ gates/       │
        │ frame→frame│ │ / abs   │ │ / altimeter  │ │ detect + pose│
        │ velocity   │ │ position│ │              │ │ (fwd camera) │
        └─────────┬──┘ └────┬────┘ └─┬────────────┘ └──┬────────┬──┘
                  └─────────▼────────┴─────────────────┘        │
                    ┌──────────────┐                            │
                    │ estimator/   │  EKF + gating              │
                    │ state x̂, P   │                            │
                    └──────┬───────┘                            │
                           │ estimated pose + expected gate     │
                    ┌──────▼───────┐  detected gate pose        │
                    │ guidance/ +  │◄───────────────────────────┘
                    │ control/     │─────►┌───────────┐
                    │ (gate course)│      │ motors    │
                    └──────────────┘      └───────────┘

 logger/ ── records everything + ground truth ──► eval/ (metrics, plots)
```

**Key rule:** ground truth from the Supervisor is used **only** by the logger and evaluation code. The estimator and controller must never read it. Enforce this with module boundaries and a test.

## 6. Functional requirements

### 6.1 Simulation and world

- **FR-1** A Webots world with a large flat ground plane textured with a real-looking aerial or satellite image (at least 1 km × 1 km), so there are features for VO and map matching.
- **FR-2** The world is fully configurable from a YAML scenario file: start pose, waypoints, altitude, GPS-loss time, lighting, sensor noise and random seed.
- **FR-3** The camera gimbal is pitched to nadir (straight down, −90°) for the whole flight. Gate detection uses a separate fixed forward camera (FR-29), so FR-3 is unchanged.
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

### 6.8 Gate flying (`gates/`) — primary mission

This section defines the main task. The estimation stack (§6.4–6.6) exists to keep this mission working without GPS, and waypoint following (FR-10) is the fallback and development mode.

- **FR-29** A fixed forward-facing camera is added through the PROTO extension slot (or a copied PROTO), with known intrinsics and a known mounting transform to the body frame.
- **FR-30** Gates are Webots PROTOs: a rectangular frame of known size (default 1.5 m × 1.5 m opening) in a saturated colour (for example orange) that contrasts with the ground texture. Gate positions, yaw and size come from the scenario YAML.
- **FR-31** Gate detection (OpenCV, classical): HSV colour threshold, morphology, contour extraction, `approxPolyDP` quad fitting with geometric sanity checks (aspect ratio, area, convexity). Handle partial occlusion and gates that are only partly in view as "no detection", not as a bad detection.
- **FR-32** Gate pose estimation: `solvePnP` on the four corners with the known gate size gives the gate pose in the camera frame. Output the pose, a covariance that grows with range, and a confidence score.
- **FR-33** The mission is an ordered list of gates, each with a nominal (prior) pose. The prior is deliberately imperfect (configurable position error) so that detection is needed to fly through, not just waypoint following.
- **FR-34** Guidance: fly toward the next gate on the prior, then switch to visual servoing on the detected gate when it is in view. Aim for the opening centre and cross along the gate normal at a configurable speed. Count a gate as passed when the drone crosses the gate plane inside the opening. If the gate is lost close in, continue on the last estimate for a short time, then hold and re-acquire.
- **FR-35** Estimator update: a detected gate with an associated prior world pose gives a relative-position measurement, which is a landmark update with Mahalanobis gating (FR-24). Association uses the expected next gate only, so a wrong association is rejected by the gate.
- **FR-36** Gate detection must run at 10 Hz or better in fast mode (NFR-1), and the module must be unit-tested on synthetic gate images with known pose (NFR-3).
- **FR-37** Ground truth gate poses are used only by the logger and evaluation code, as in NFR-4.
- **FR-38** Gate course layouts are generated from the scenario YAML: gate count, spacing, yaw changes, altitude changes and prior error. Include at least one layout with a turn of 90° or more between consecutive gates, so the next gate is not visible straight ahead.
- **FR-39** Search behaviour: if the next gate is not in view when expected, yaw and slow down to scan toward the estimated gate position before giving up and holding.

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
| Mission success | **Gate course:** every gate crossed inside its opening, in order, no collision, no failsafe. **Waypoint scenarios:** all waypoints reached within the acceptance radius, no failsafe |
| Lap time | Time to complete the course (secondary; reported, not optimised in v1) |
| Consistency | % of time the true error is inside the 3σ bound (NEES as a stretch) |
| Map-match availability | % of attempts that return an accepted fix |
| Compute | Mean and p95 processing time per frame for VO, map matching and gate detection |
| Gates passed | Gates crossed inside the opening ÷ total gates, per run |
| Gate centre offset | Distance from the opening centre at the moment of crossing (mean, p95) |
| Gate detection rate | % of frames with the gate in view that return an accepted detection; false-positive count |
| Gate pose error | Detected gate pose vs true gate pose, versus range |

**Baselines to compare** (each one a config flag):

1. IMU-only dead reckoning
2. IMU + VO
3. IMU + VO + map matching
4. IMU + VO + map matching + gate landmarks (full system)
5. GPS nominal (upper bound)

On gate scenarios, also compare **detection-based guidance** against **prior-only waypoint flying** through the same gate priors (shows that vision is needed).

## 9. Scenarios

**Gate scenarios (primary mission).** Gate priors are off by up to 3 m unless stated.

| ID | Description |
|---|---|
| G1 | Gate course: 6 gates over about 500 m, GPS nominal throughout. Isolates gate detection and gate-following guidance. |
| G2 | **Main scenario.** G1 with GPS lost after gate 2. The drone must pass the remaining gates on the estimate. |
| G3 | G2 with the gate-landmark EKF update turned off, to measure how much gates help drift |
| G4 | G2 with lighting changes, sensor noise and IMU bias doubled, and a distractor object of similar colour |
| G5 | G2 on a layout with at least one turn of 90° or more and altitude changes between gates (stresses search, FR-38, FR-39) |
| G6 (stretch) | G2 with a gate moved by 2–5 m from its prior, so the landmark update must reject a wrong association |

**Waypoint scenarios (development and ablation).** These test the estimation stack without the perception problem and are used to tune it.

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
| M3 | Gates in the world, detection | Forward camera and gate PROTO in the world; detector and `solvePnP` pose pass synthetic unit tests and recover the true gate pose within a stated error on logged frames |
| M4 | Gate flying on GPS | The drone passes all gates on G1 using detection-based guidance, beating prior-only flying; gates-passed and centre-offset numbers reported |
| M5 | Dead-reckoning baseline | IMU-only EKF runs and baseline 1 numbers exist |
| M6 | Visual odometry | VO velocity matches the true velocity within a stated error on S1, and IMU + VO beats dead reckoning |
| M7 | Map matching | Fixes are accepted on S1 and S2, with error and availability reported |
| M8 | GPS-denied gate course | The drone completes G2 after GPS loss while flying on the estimate, with gate-landmark updates in the EKF and the failsafe working |
| M9 | Experiments and write-up | All scenarios × seeds run, results table and plots done, README / short report written, demo video recorded |

## 11. Acceptance criteria (v1 done)

- **Main mission:** on G2 the full system passes every gate, in order, after GPS loss in ≥ 90% of seeds.
- On G1 (GPS nominal), detection-based guidance passes all gates in ≥ 95% of seeds, and clearly beats prior-only flying through the same gate priors.
- On G2 vs G3, the gate-landmark update lowers drift and increases gates passed, with the numbers reported.
- On G4 and G5, results are reported honestly, including failures and their causes.
- The full system's drift rate is clearly lower than both IMU-only and IMU + VO on S1–S2, with the numbers reported.
- The 3σ bound contains the true error ≥ 90% of the time on G2 and S1–S2 (the filter isn't overconfident).
- Every figure in the report regenerates from one command.
- The README explains the method, assumptions, results and limitations honestly.

## 12. Repository layout

```
gnss-denied-nav/
├── worlds/               # .wbt files, textures
├── protos/               # modified Mavic PROTO (rangefinder, forward camera), Gate PROTO
├── maps/                 # reference map + georef metadata
├── configs/scenarios/    # S1..S6 YAML
├── src/gdn/
│   ├── sensors/
│   ├── control/
│   ├── guidance/
│   ├── vo/
│   ├── mapmatch/
│   ├── gates/            # gate detection, pose, gate guidance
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
| Gate detection fooled by lighting, distractors or partial views | Saturated gate colour, geometric checks (FR-31), gating on the expected gate only (FR-35), G4 as a deliberate stress test |
| Forward camera range limits `solvePnP` accuracy far from the gate | Use the prior until close, then servo; report pose error vs range |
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
