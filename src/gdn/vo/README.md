# vo/

Visual odometry from the nadir camera. FR-13 – FR-16. Milestone M6.

**You'll write:** feature detection + tracking (Shi-Tomasi + LK or ORB), RANSAC
homography/affine, pixel flow → metric velocity using rangefinder altitude + intrinsics,
rotation-flow compensation from the gyro, and a quality score with rejection.

**Tests (NFR-3):** synthetic image pairs with a known shift/rotation; check recovered motion.
