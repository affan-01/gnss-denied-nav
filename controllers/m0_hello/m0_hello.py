"""M0 smoke test: proves an extern controller runs from the project venv.

It does not fly. It confirms that:
  1. Python is the project venv (not Webots' bundled interpreter),
  2. the `controller` module imports and connects to the running simulation,
  3. `gdn` (our package) is importable from the same process,
  4. lists every device on the Mavic so you know the exact names for sensors/.

Run it with scripts/run_extern.ps1 while worlds/m0_hello.wbt is open in Webots.
"""

import sys

from controller import Robot  # provided by Webots via webots-controller.exe

import gdn


def main() -> None:
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())

    print(f"python      : {sys.executable}")
    print(f"in venv     : {sys.prefix != sys.base_prefix}")
    print(f"gdn package : {gdn.__file__}")
    print(f"robot       : {robot.getName()}  (basicTimeStep = {timestep} ms)")

    print("devices:")
    for i in range(robot.getNumberOfDevices()):
        dev = robot.getDeviceByIndex(i)
        print(f"  - {dev.getName()!r:32} {type(dev).__name__}")

    # Step for ~2 s of sim time to prove the step loop works, then exit.
    while robot.step(timestep) != -1 and robot.getTime() < 2.0:
        pass
    print(f"stepped to t = {robot.getTime():.3f} s - extern controller OK")


if __name__ == "__main__":
    main()
