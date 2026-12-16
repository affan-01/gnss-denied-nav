# mapmatch/

Absolute position fixes by registering the camera frame against a geo-referenced map.
FR-17 – FR-20. Milestone M7.

**You'll write:** map loading with pixel↔world transform, search-window cropping around the
predicted position, feature+RANSAC registration (then NCC as a comparison), and a fix with
covariance + confidence, or a clean "no fix".

**Tests (NFR-3):** synthetic crops of a known map at known offsets.
