# sensors/

Adapters between Webots devices and the rest of the code. FR-6, FR-7, FR-8.

**You'll write:** one adapter per sensor (IMU, inertial unit, compass, GPS, camera,
rangefinder) that returns timestamped readings in `common/` types; noise models (Gaussian +
IMU bias random walk, seeded for NFR-2); the GPS mode switch (`nominal` / `denied` / `spoofed`).

**Rule:** never use the Supervisor here. `tests/test_no_ground_truth_leak.py` enforces it.

Note: run `controllers/m0_hello` to get the exact device names on the Mavic. If there's no
accelerometer in the list, you'll add one (with the rangefinder, FR-4) through the PROTO's
extension slot.

## Mavic 2 Pro devices (Webots R2027a, from `m0_hello`)

| Name | Type |
|---|---|
| `compass` | Compass |
| `gps` | GPS |
| `gyro` | Gyro |
| `inertial unit` | InertialUnit |
| `camera` | Camera |
| `camera yaw` / `camera pitch` / `camera roll` | Motor (gimbal) |
| `camera yaw sensor` / `camera pitch sensor` / `camera roll sensor` | PositionSensor |
| `front left propeller` / `front right propeller` / `rear left propeller` / `rear right propeller` | Motor |
| `front left led` / `front right led` | LED |

**Missing for the spec:** no `Accelerometer` (needed for the IMU, FR-6/FR-22) and no
downward `DistanceSensor` (FR-4). Add both via the PROTO's extension slot or a copied PROTO in `protos/`.
