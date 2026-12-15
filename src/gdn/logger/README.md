# logger/

Run recording. FR-26. Milestone M2.

**You'll write:** a per-run folder under `runs/` containing config snapshot, ground truth,
raw sensors, estimates, covariance, innovations, accepted/rejected updates and timing.

This is one of only two places (with `eval/`) allowed to touch Supervisor ground truth.
The flight-side packages may not import this module.
