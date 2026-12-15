# estimator/

The EKF. FR-21 – FR-25. Milestones M3 → M6.

**You'll write:** state [p(3), v(3), yaw] (+ accel bias as stretch), IMU-driven prediction,
updates for GPS / VO velocity / map-match position / rangefinder altitude / compass yaw,
chi-square gating on every update (log rejects with reason), and accessors for state,
covariance and innovations.

**Tests (NFR-3):** predict with zero input keeps state and grows P; an update shrinks P;
a gross outlier is gated out.

**Rule:** no ground truth here, ever (enforced by test).
Spec advice: start with position + velocity only, tune on S1, then add yaw/bias.
