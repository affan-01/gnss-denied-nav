# gates/

Gate detection, pose estimation and gate-following guidance from the forward camera. FR-29 – FR-39. Primary mission. Milestones M3, M4, M8.

**You'll write:** HSV segmentation + morphology, contour → quad fit with sanity checks, `solvePnP` gate pose with a range-dependent covariance, expected-gate association, visual-servoing guidance through the opening, and the EKF gate-landmark update.

**Tests (NFR-3):** synthetic gate images with a known pose; check recovered pose, rejection of distractors and partial views.
