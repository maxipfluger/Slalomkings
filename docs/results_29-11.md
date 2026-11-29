# Car session 29.11. – YOLO on the OAK-D (Harouna, alone on the track)

**Everything below is in `main`** (PR #8: car code + YOLO + safe-stop fix, PR #9: blue-cone bonus).
`main` = `lidar-24-11` (tag v1-25-11, Maxi) + `oak_ai.py` and `models/best.blob` from `oak-ai-25-11` with one fix
+ the safe-stop fix of PR #1. The untested fusion/tracker changes of `oak-ai-25-11` (ghost filter, red_as_pink,
luecke.yaml) are **not** in it. Branch `yolo-oak-29-11` stays as the exact snapshot of the YOLO runs.

## How to run the car (anyone in the team)
Enter the container from the Pi: `docker exec -it robocar-team13 bash`, then `cd /home/projects/ros2_ws/src/Slalomkings`.

Once, to get `main` on the car (on 29.11. the car was left on branch `blue-spin`, same code):
```bash
git stash                                   # puts local changes made on the car aside (spin.yaml was edited there)
git fetch origin && git checkout main && git pull
cd /home/projects/ros2_ws && colcon build --packages-select slalom_interfaces slalom && cd -
```

Every time (car on the ground, controller in hand):
```bash
bash car_scripts/start_all.sh               # must print Controller OK + Kamera OK
bash car_scripts/start_yolo.sh              # must print YOLO OK + Fusion OK (/cones/ai)
bash car_scripts/run_driver.sh              # then TRIANGLE = start, CIRCLE = stop
bash car_scripts/run_driver.sh spin.yaml    # same, with the blue-cone circle
bash car_scripts/stop_all.sh                # at the end
```
- Course: 5 yellow cones 1.5 m apart, pink 1.5 m after the last one (blue cone at the start for `spin.yaml`).
- Stop the car with CIRCLE, not with Ctrl+C while it drives.
- Outside the container: `vcgencmd get_throttled` must print `throttled=0x0`.
- "Controller nicht gefunden": see "Problems found and fixes" below.

## Results (all filmed, videos on the team Google Drive)
| Test | Result |
|---|---|
| YOLO on the OAK-D | runs on the camera chip, ~11 Hz images + detections, yellow cone at 0.88 m seen with confidence 0.86 |
| Full slalom with YOLO, 4 yellow + pink | passed, stop at pink |
| Full slalom with YOLO, **5 yellow + pink** (must-have) | passed, stop at pink |
| Safety stop, sensor data lost (must-have), car on the ground | `sleep 10; pkill -f lib/slalom/fusion` started before TRIANGLE: fusion killed in the middle of the slalom -> car stopped on its own, driver log `WATCHDOG: no cone data -> stop` (same video) |
| Cone removed during a run | small search move where the cone was, then the remaining cones on the correct side and stop at pink |
| More runs | several more full runs, no failure noted (no formal 10-run count) |

## Bonus: blue cone -> full circle (branch `blue-spin`)
Car on `blue-spin`, `bash car_scripts/run_driver.sh spin.yaml`. Course: blue cone at the start (10–20 cm right
of the line), then 5 yellow cones 1.5 m apart, then pink.
| Test | Result |
|---|---|
| Circle time | full steering at throttle 0.3: **one full circle in 5 s** -> `spin_time_s: 5.0` |
| Full run | blue seen -> `State SPIN` -> one full circle -> back to the slalom, 5 yellow cones, **stop at pink** |

- First tries with the blue cone **instead of** the first yellow (only 4 yellow) did not stop at pink: after the turns the
  car came back crooked (once `passed 5`), and the pink is only accepted straight ahead (`pink_max_y 0.5`). With a full
  circle and 5 yellow cones after the blue one it worked.
- Lifting the car by hand is not a valid pink test (camera too high -> YOLO rejects the cones, LiDAR misses them).

## Problems found and fixes
- **`oak_ai.py` crashed**: depthai 3.1.0 on the car has no `DetectionParser.setClasses` -> replaced by `setNumClasses(4)` (names are not used, only the label id).
- **Cone spacing**: with cones 2 m apart, the second yellow cone (at ~2 m) was labelled **blue** (confidence 0.55) and the LiDAR only looks 2.0 m far (`TRACK_RANGE`) -> cones put about **1.5 m** apart, as in the proposal; then everything worked.
- **"Controller nicht gefunden"**: the PS controller was connected to the Pi (`js0` in `/proc/bus/input/devices`) but the container had started before it -> `stop_all.sh`, then on the Pi `docker restart robocar-team13`, enter again, `ls /dev/input/` shows `js0`, then `start_all.sh`.
- **`lidar-24-11` did not have the safe-stop fix of PR #1** (Ctrl+C / circle could leave the last command on the car). Ported here. Until the car runs this branch: stop with CIRCLE, never Ctrl+C while driving.
