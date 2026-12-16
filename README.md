# gnss-denied-nav

A simulated quadcopter (Webots Mavic 2 Pro) that flies through a course of gates and keeps
going after GPS is lost. A forward camera detects the gates with classical OpenCV (colour
segmentation, quad fitting, `solvePnP`). Without GPS, position comes from an EKF that fuses
IMU, visual odometry, map matching and the detected gates as landmarks. The full spec is in
[SPEC.md](SPEC.md).

**Main mission:** pass every gate, in order, after GPS loss (scenario G2).
**Status:** M0 done. M1 (hover and waypoints on GPS) in progress: glue and stubs are in place, the controller core is yours to write. Then M3 (gate detection).

## Layout

See SPEC §12. Each package in `src/gdn/` has a short README that says what goes in it.
Gate detection, pose estimation and gate guidance live in `src/gdn/gates/`.
`controllers/` holds thin Webots entry points only. The logic lives in `src/gdn/`.

## M1 workflow: hover and waypoints on GPS

The glue is written (sensor/motor adapters, flight loop, scenario files, world). You implement
the stubs. Each stub raises `NotImplementedError` and has a test in `tests/` marked
`xfail` (the `todo_stub` marker). Implement, run `pytest`, then delete the marker.

| Step | Implement | Check with |
|---|---|---|
| 1 | `common/frames.py`: `wrap_angle`, `rpy_to_matrix` | `pytest tests/test_frames.py` |
| 2 | `control/pid.py`: `PID` | `pytest tests/test_pid.py` |
| 3 | `control/mixer.py`: `mix` | `pytest tests/test_mixer.py` |
| 4 | `control/loops.py`: `AltitudeController`, `AttitudeController` | fly `m1_hover` with `horizontal_enabled: false` |
| 5 | `control/loops.py`: `HorizontalController` | fly `m1_hover` with horizontal on |
| 6 | `guidance/waypoints.py`: `WaypointFollower` | `pytest tests/test_waypoints.py`, then fly `m1_square` |

Fly it (world open in Webots first):
```powershell
# open worlds\m1_waypoints.wbt in Webots, then:
.\scripts\run_extern.ps1 controllers\m1_waypoints\m1_waypoints.py -Scenario configs\scenarios\m1_hover.yaml
.\scripts\run_extern.ps1 controllers\m1_waypoints\m1_waypoints.py -Scenario configs\scenarios\m1_square.yaml
```
To test altitude alone, put `control: {horizontal_enabled: false}` in the scenario YAML.
Gains live in `control/params.py` and can be overridden per scenario under `control:`.

**Not yet verified in the simulator:** propeller spin signs (`control/actuators.py`), the yaw sign
in the mixer, the `InertialUnit` sign conventions, and the default gains. Treat the first flights
as part of the work.

M1 is done when the Mavic flies `m1_square` on GPS with your own cascade (SPEC §10).

## M0 setup (Windows 11, PowerShell)

### 1. Install Webots
Download R2025a or newer from <https://cyberbotics.com>. This machine has R2027a at
`D:\Projects\Webots`. The launch script also checks `C:\Program Files\Webots`; set `WEBOTS_HOME` for anywhere else.

### 2. Create the venv
```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -U pip
python -m pip install -e ".[dev]"
pytest -q
```

### 3. Prove the extern controller (spec risk: "extern controller quirks on Windows")
1. Open `worlds\m0_hello.wbt` in Webots. The first time, it downloads the PROTOs.
2. In a terminal at the repo root, run:
   ```powershell
   .\scripts\run_extern.ps1
   ```
3. Expected output: `in venv : True`, a list of the Mavic's devices, and
   `extern controller OK`. Copy that device list into `src/gdn/sensors/README.md`, because
   you'll need the exact names.

### 4. Push to GitHub
Create an empty repo on GitHub, then:
```powershell
git add -A
git commit -m "M0: scaffold"
git remote add origin <your-repo-url>
git push -u origin main
```
CI (`.github/workflows/ci.yml`) runs ruff, black and pytest on Windows.

## M0 done-when checklist
- [x] Webots installed (R2027a, D:\Projects\Webots)
- [x] `pytest` passes in `.venv`
- [x] `run_extern.ps1` prints `in venv : True` and `extern controller OK`
- [x] Repo on GitHub
- [ ] CI green
- [ ] (Risk check, SPEC §13) Decide on aerial imagery (Q1) and check ORB feature counts on a sample tile

## Guardrails already in place
- `tests/test_no_ground_truth_leak.py` (NFR-4) fails if anything in `sensors/`, `vo/`,
  `mapmatch/`, `estimator/`, `guidance/` or `control/` imports the Supervisor, `gdn.logger`
  or `eval`, or mentions ground truth.
