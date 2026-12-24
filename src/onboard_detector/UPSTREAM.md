# Depth perception provenance

Reference: Zhefan-Xu/Intent-MPC, commit `f9d050c981a3b7b0ef8dc34f83fc4ede194c0fd0`,
`onboard_detector/include/onboard_detector/{dynamicDetector,uvDetector,dbscan}.cpp`.

This is a **workspace-specific adaptation**, not the upstream detector release.
It implements the upstream U-depth support + 3D density-cluster design and
DBSCAN neighbourhood expansion with spatial indexing, preserves exact original
pixel indices, and separates dominant plane inliers from nearby object points.
It deliberately does not copy the upstream box-wide map eraser, fixed frame dt,
body-pose extrinsic transform, array-index identities, YOLO or fake detector.
The existing Python tracker supplies persistent IDs and timestamped state.

The portable core is tested with synthetic depth rays. ROS/real-image performance
must be checked with the supplied Ubuntu acceptance workflow, not inferred from
the upstream publication's performance claims. Reference files and hashes are in
`artifacts/perception_review_20261201` and `artifacts/perception_implementation_20261201/reference`.
