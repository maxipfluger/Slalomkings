# Geometric color-target passes and bounded reacquisition

This is an incremental offline development change after
`e2da1b861610cbe09cb5b7f251fd3c469468ddbc`. It is not a real-car validation or a
ROS2 Jazzy acceptance result. Original Maxi baseline:
`a7a3145b38014319c5e4b3e874218582a2652ac9`.

## Reproduced problems

The previous color controller counted a stationary target as passed after a short
occlusion, and repeated the count after the same target reappeared. A 0.6 m
measurement/association jump or a far visible target replacing an occluded near
one also counted as a pass. Fresh empty lists refreshed the watchdog and caused
moving SEARCH commands.

The initial 25 new tests produced **21 failures and 4 passes** on the previous
installed commit. A separate real Driver test confirmed that camera-only slalom
input could request throttle 0.3. A Tracker test separately reproduced expiration
of a LiDAR-supported cone outside camera view.

The first geometric prototype passed its logic tests but failed the new fused
closed-loop courses. The retained traces identified premature Tracker expiry,
off-axis acquisition, and a five-cone case where a camera-only far red cone was
chosen before the hidden nearer yellow. These outcomes were treated as failures,
and the test collision threshold and required side sequence were preserved.

## Final behavior

Color mode associates the current target with nearby positions rather than
repeatedly selecting the nearest detection. With the default configuration, a
pass requires:

1. A continuously associated target that was observed ahead of the vehicle.
2. At least 0.30 m progress from its maximum observed forward x.
3. Two accepted observations at or behind the vehicle-frame pass plane x=0.
4. The cone lies on the opposite lateral side from the selected passing side.

This is local geometric evidence. It does not establish a globally persistent
physical ID or prove clearance for the actual car body. Rotating the vehicle
changes this coordinate frame. The simulation checks world-course sides and
collision clearance independently of the pass counter.

A recent passed position is excluded while selecting the next target. Duplicate
messages, brief dropouts, and distance jumps alone cannot increment the counter.
Only the color rule sets the passing side; a pass event no longer blindly flips it.
The old alternating-mode count paths are left intact.

An unconfirmed missing target gets the existing short steering hold and then a
zero command while waiting for a consistent observation. Initial empty input also
gets an explicit zero command. After a verified pass, recovery is allowed toward
the cone line for at most **3.0 s**, using callback elapsed time. Recovery direction
is separate from the required passing side, and no new target is selected until
it enters the configured forward acquisition FOV. Manual Stop and Watchdog remain
active. A finite recovery is not obstacle avoidance.

Only LiDAR-derived Yellow/Red slalom observations are admitted by the Driver in
color mode. In the current Fusion contract, confidence 1.0 means a LiDAR-derived
track and 0.5 means camera-only position; this is **not** color probability. Pink
retains its existing camera-only stop path, and an explicitly configured Red-as-
Pink terminal policy remains compatible. Alternate mode keeps camera-only input.

## Configuration and compatibility

| Parameter | Default | Meaning |
|---|---:|---|
| `color_target_gate` | 0.30 m | Maximum association displacement per accepted observation |
| `color_pass_min_progress` | 0.30 m | Required forward-coordinate approach progress |
| `color_pass_x` | 0.0 m | Pass plane; a positive override explicitly requests earlier handoff |
| `color_search_s` | 3.0 s | Post-pass recovery ceiling; zero disables recovery motion |
| `color_acquire_fov_deg` | 69.0 degrees | FOV for admitting a new target |
| `color_confirm_frames` | 2 | Previous repair's color-change confirmation |
| `track_publish_rear` | false | Fusion publishes surviving tracks down to its rear drop limit |
| `track_visibility_age` | false | Visibility-aware camera-age handling |
| `track_camera_fov_deg` | 69.0 degrees | Tracker's expected camera visibility |

`color_pass_x` no longer discards observations before pass confirmation. Its
default now requests a real front-to-rear coordinate crossing. Legacy
`ignore_frames` and distance-jump counting remain for alternate mode; color mode
uses association and explicit retirement instead. Topic names and message fields
are unchanged. Rear observations are optional and disabled by default, so the
normal Fusion invocation remains front-only.

Both color YAML files enable the two new Fusion flags. For a future, separately
authorized car session, the selected color YAML must be supplied to **both**
`start_yolo.sh` and `run_driver.sh`; loading it only in Driver cannot configure
the independent Fusion node. Standard startup without a YAML argument retains
the legacy Fusion defaults. A parameter-file readability check runs before the
YOLO launcher stops or starts processes.

No launch command was executed on a car during this work. Before any future
deployment, record SHA, installed module path, the full parameter dumps for both
nodes, and exactly one publisher per role. Confirm the two Fusion flags actually
read true. A color controller without rear observations will stop instead of
guessing a pass, so an incomplete startup configuration is not a successful run.

## Verification

The targeted suite includes geometric count/identity cases, duplicate and
reappearance inputs, bounded recovery at 11/20 Hz, stale-observation deletion,
default-mode compatibility, Driver zero outputs, and real ROS loading of both
shared color YAML files. The final full counts are recorded in
`color_target_pass_results.json` and raw XML/logs in
`D:\ECE148\colour-slalom-pass-validation`.

Sixteen fused closed-loop cases cover YY, RR, YR, RY, YRY, RRY, YRR, and YRYRY at
11 and 20 Hz. They use the original bicycle equations, ideal 70-degree camera
visibility, raycast 0.05 m radius cones, 720 LiDAR beams at 10 Hz, and the actual
ConeTracker. Course spacing is 1.5 m; endpoint gates equal each test course length.
The three-cone tests use pink_after=3, matching the current color configuration.
Trim is omitted as in the existing simulator tests. Each case asserts correct
world passing sides, exact pass count, no distance below 0.15 m, DONE, and a stop
0.4–1.0 m before Pink. No raw YOLO or real sensor noise is simulated.

The standard Driver is separately compared on 10,000 synthetic frames and the
3,812 historical fused messages. Default Tracker outputs are compared on the
Nov 23 recorded scan/OpenCV stream. Neither exercise establishes a new real-car
success rate. A separate exploratory standard-mode fused raycast course did not
complete reliably; it is not counted as a passing production validation, and the
legacy default pipeline is kept unchanged rather than retuned in this repair.

The ROS tests use Humble in a dedicated loopback-only namespace, read-only source
and independent build/install/logs. Existing Safety, Manual Stop, Watchdog, SPIN,
standard simulator and GenAI regressions are retained.

| Check | Result |
|---|---|
| Initial new geometric tests on the previous commit | 4 pass / 21 fail |
| Targeted final color, pass, Fusion and visibility tests | 108 pass |
| Complete suite before the SPIN clock correction | 145/147, 147/147, 147/147 |
| Corrected standalone SPIN integration | 6/6 pass |
| Final complete suite, three rounds | 147/147, 147/147, 147/147 |
| GenAI | 50 pass / 3 optional live API tests skipped |
| Fused-model before/after, same 16 conditions | 10/16 to 16/16 |
| Legacy Driver comparison | 10,000 synthetic + 3,812 historical updates identical |
| Default Tracker comparison | 3,555 scans / 3,812 camera callbacks, all outputs identical |

The final source hashes match the installed tested modules. The SPIN clock fix
is test-only and documented separately in [sim_spin_clock.md](sim_spin_clock.md).
Original failures are retained rather than replaced by successful reruns. Jazzy,
raw YOLO and hardware remain unverified; deterministic model cases are not a
statistical estimate of real-car reliability.

## Remaining limits and rollback

Track crossings still depend on correct fused association, scan calibration and
classification. Persistent color errors, timestamp-stale scan callbacks, tracks
inside one association gate, and reacquisition after a large pose change remain
risks. This is not odometry-backed multi-object identity. A wrong first close
label remains a color-selection limitation. Pink remains count-gated, and a
consistent Pink-as-Red error remains unobservable from identical input alone.

Source selection requires a LiDAR-confirmed first slalom target, so a start beyond
the LiDAR's usable range waits instead of approaching from camera distance alone.
An empty post-pass search stops at its ceiling and may require human recovery.
The configured steering can still saturate during that bounded interval.

The changes are stored as separate local commits for visibility retention and
geometric pass/control behavior. Revert the geometric-pass commit first when
rolling back this feature; then revert the visibility commit if desired. Preserve
any teammate changes before a rollback. The original branch and audit checkout
remain available at the baseline SHA. Do not bypass stop mechanisms or infer
hardware safety from these tests. No push, PR, deployment or unsupervised driving
was performed.
