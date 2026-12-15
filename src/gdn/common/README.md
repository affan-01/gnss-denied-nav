# common/

Shared types and frame math. Everything else depends on this, so write it first (M1).

**You'll write:** frame conventions (world = ENU, body = FLU, camera), rotation helpers
(quaternion / RPY / matrix), timestamped data types for sensor readings and estimates.

**Tests (NFR-3):** round-trip conversions, known rotations (e.g. yaw 90° maps body-x to world-y).

Tip: write down your frame conventions in this README *before* coding. Most estimation bugs
are frame bugs.
