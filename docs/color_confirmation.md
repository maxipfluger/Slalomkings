# Color-side confirmation: first incremental repair

This is the historical record for commit `e2da1b8`. Subsequent target/count and
Fusion changes are documented in [color_target_passes.md](color_target_passes.md).

This development change addresses isolated label changes on an already selected
color-slalom target. It is not a deployment-ready claim about real-car reliability.
The baseline is `a7a3145b38014319c5e4b3e874218582a2652ac9` on
`farben-04-12`; development uses the separate `color-slalom-optimization` branch.

## Problem and reproduction

In classic color mode, `SlalomBrain.update()` previously changed the passing side
on every observation at or beyond `color_lock_x=0.9`. A yellow target at x=1.2
therefore changed to right passing after just one red label. If that erroneous red
observation arrived at x=0.91 and subsequent correct yellow observations arrived
at x=0.85, the close-target lock preserved the wrong side indefinitely.

The regression tests feed synthetic vehicle-frame detections into the original
logic and the real Driver node with a recording publisher. They reproduce both
yellow-to-red and red-to-yellow errors and verify the sign of the resulting
command. These are reproducible software defects, not evidence of the frequency
of YOLO classification errors on the car.

## Implementation

`SlalomBrain.update_color_side()` requires consecutive accepted labels before
changing an existing far-field passing-side decision. The new positive-integer
ROS parameter `color_confirm_frames` defaults to **2**, the smallest window that
rejects an isolated contrary label. The counter is bounded by that window.

The first observation of a newly selected or reacquired target still selects its
side immediately, including when already close. This preserves the original
first-target and target-handoff response. After selection:

- A single contrary far-field label keeps the previous side and steering goal.
- Two consecutive contrary far-field labels change the side with the default.
- Close observations retain the selected side, as before.
- Missing targets, a held distance jump, entering the close lock, or starting
  SPIN clear incomplete confirmation evidence.
- Start/reset and a new target selection initialize independent evidence.

The new evidence fields are separate from the passing side. They do not change
pass events, SEARCH steering, Pink gates, stop publication, SPIN steering/duration,
topic names, message schemas, steering sign, throttle, or GenAI parameter support.
Alternate mode never calls the new color-side helper.
Same-color cones still use an offset pursuit goal for each cone; this change does
not introduce an unconditional straight-line command between same-color cones.

At a regular 11 Hz, confirmation of a subsequent label change needs one additional
inter-frame interval, approximately 0.091 s with the default. At 20 Hz it is 0.05 s.
A three-frame window would require approximately 0.182/0.10 s respectively. These
are ideal cadence calculations, not measured sensor-to-actuator latency. The
window of two was chosen to minimize added delay; it has not been tuned on a car.

## Validation and evidence

The first 28 new regressions were executed against the unmodified, installed
baseline before the production change: **16 passed, 12 failed**. The final expanded
color suite has **38 tests**, including parameter validation and propagation,
consecutive evidence interruption, target handoffs, lock boundaries, SPIN memory,
Pink DONE latching, Manual Stop, and Watchdog with an unconfirmed label.

All 38 targeted tests pass after the change. The complete original-plus-new suite
contains 77 tests. All three isolated Humble rounds passed:

| Suite | Round 1 | Round 2 | Round 3 |
|---|---|---|---|
| Original baseline, 39 tests | 39 pass | 38 pass / 1 SPIN collision failure | 39 pass |
| Repaired version, original 39 + new 38 | 77 pass | 77 pass | 77 pass |

The machine-readable record includes source hashes, counts and limitations:
[color_confirmation_results.json](color_confirmation_results.json).
Raw logs, XML and commands are in the external validation evidence directory:

`D:\ECE148\colour-slalom-fix-validation`

The ROS runs use the existing Ubuntu 22.04 / ROS2 **Humble** installation in a new
network namespace with only loopback and no external route. Source is mounted
read-only; build/install/log outputs are separate. Test command topics are
remapped, and no vehicle, device, or car launch file is involved. Unchanged message
interfaces come from the isolated baseline build.

In an independently provisioned, network-isolated ROS development workspace,
the normal repository commands remain sufficient:

```bash
colcon build --packages-select slalom_interfaces slalom
source install/setup.bash
colcon test --packages-select slalom --return-code-on-test-failure
colcon test-result --verbose
```

Repeat the test/result pair three times and preserve each round's XML before the
next round. Do not substitute a car workspace or host-networked container for the
isolated environment.

Supplemental comparisons:

- 10,000 synthetic alternate-mode updates give identical steering and existing
  state fields before and after the change.
- All 3,812 historical `/cones/fused` messages from the Nov 23 standard-slalom
  MCAP give identical alternate-mode results. Only 417 updates precede DONE in
  this unsegmented open-loop exercise; it is not a reconstructed full drive.
- GenAI regression: 50 passed, 3 optional live API tests skipped.
- All 10 ideal-camera course cases, repeated three times, retain their original
  metrics and trajectories, including the known incorrect pass counts in short
  courses. This patch does not claim a clean-perception trajectory improvement.
- The broad 29-check diagnostic suite improves from 14 pass / 15 fail to
  16 pass / 13 fail. The two repaired checks are the isolated label reversal and
  the erroneous lock-boundary decision. Remaining failures stay visible.

Exact test XML, logs, source hashes, commands and comparisons are retained outside
the repository; they should accompany any future team review. The baseline
Humble suite already had a one-round SPIN collision failure before this patch.
Do not attribute a later successful SPIN run to this color fix without evidence.

## Limits and remaining work

This patch intentionally preserves immediate selection from the first label.
A wrong first label on an already-close target can therefore still select the
wrong side. Two consecutive wrong far-field labels can also change the side;
there is no independent color ground truth in the Driver input. A consistent
misclassification cannot be distinguished from a real cone color here.
Confirmation counts fused callback observations. Tracker voting can repeat an
old label, so two such observations are not independent raw-camera evidence or a
calibrated classification confidence.

Target identity and pass counts still use the original distance/disappearance
heuristics. Disappearance and reappearance can cause false passes, and inferred
passes also reset color evidence. Pink remains count-gated, SEARCH may remain
saturated, lifetime Tracker votes remain unchanged, and scan freshness remains
unprotected. Optional `mode=track` still does not implement color slalom.

ROS2 **Jazzy** validation is still outstanding. The existing Dockerfile targets
Humble ARM64, and the local Docker Linux engine was unavailable during baseline
work. Humble evidence must not be labeled Jazzy acceptance.

No real-car test was performed. Camera color confusion, actual fusion association,
installed node/configuration versions, steering calibration, tire slip, braking
distance, controller arbitration and full-run success rate remain unverified.
The reported field baseline of about 2/30 is not replaced by these software results.

## Integration and rollback

Review the single repair commit and its tests on the optimization branch. Original
`farben.yaml` and `spin-farben.yaml` need no edits; the new parameter defaults to 2.
Explicitly record its value along with the full parameter dump in future trials.
The existing GenAI tool does not expose this new parameter.

No push, PR, merge, deployment or car command is part of this change. Before any
authorized deployment, run three complete Jazzy regression rounds, resolve or
characterize the pre-existing SPIN flake, and perform labeled perception replay.

For software rollback on a clean development checkout, revert the single color
confirmation commit and rebuild the Python package. Alternatively, use the
untouched baseline checkout at the SHA above. Setting `color_confirm_frames=1`
restores immediate far-field label changes but is not a complete source rollback,
because target-abandonment evidence initialization is also part of this repair.

Any later car deployment must preserve the previous SHA, parameter file and build
environment, and confirm the installed module path after rebuilding. Begin with
wheels raised, a human holding the controller, verified stop buttons and Watchdog;
then use a closed course with explicit authorization. This document does not
authorize or initiate those tests.
