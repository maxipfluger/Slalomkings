# Retain LiDAR-supported tracks outside the camera view

A known track outside the camera's field of view was previously deleted after
40 camera callbacks even while every new LiDAR scan still matched it. The new
camera/LiDAR simulation reproduced this as an unintended stop during a turn.

The optional `track_visibility_age` Fusion parameter keeps such tracks while
LiDAR continues supporting them. Outside the configured camera FOV, an arrived
matching scan resets the camera absence counter. In-view camera absence still
ages the track. Without another scan, the counter advances and expires; LiDAR
misses, rear limits and spatial cleanup still apply.

`track_camera_fov_deg` defaults to 69 degrees, matching the current OAK-D
configuration. This describes expected visibility, not the camera/LiDAR matching
window. A scan callback is not proof of a fresh sensor timestamp: timestamp-based
scan health remains a separate outstanding issue.

The feature defaults to **false**, preserving the standard Slalom pipeline.
`farben.yaml` and `spin-farben.yaml` enable it for `cone_fusion`. The optional
parameter-file argument to `start_yolo.sh` passes this shared configuration to
Fusion; the normal no-argument invocation retains its existing settings.

Tests reproduce the old premature expiry, verify continued LiDAR support, and
retain bounded expiry for missing scans, missing LiDAR matches and in-view camera
absence. A compatibility test checks the legacy default behavior. Test results
and the later geometric-pass feature are summarized in
[color_target_passes.md](color_target_passes.md).

No vehicle was operated. Retaining a tracked object's previous color does not
establish that the color is correct or that the association is physically right.
