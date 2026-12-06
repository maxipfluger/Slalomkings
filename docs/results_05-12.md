# Car session 05.12. (Maxi + team) – results and how to run

Branch `final-05-12` = `farben-04-12` + the changes of 05.12. (driver.py, tracker.py, 5 new YAML files).
Yilin's branch `color-slalom-optimization` was tried on the car on 05.12.: its colour mode did not drive
(stayed in SEARCH / stopped after the first cone) -> not used.

## Start (inside the container, folder Slalomkings)
```bash
bash car_scripts/start_all.sh        # Controller OK + Kamera OK
bash car_scripts/start_yolo.sh       # YOLO OK + Fusion OK (no YAML argument)
bash car_scripts/run_driver.sh <yaml>   # TRIANGLE = start, CIRCLE = stop
bash car_scripts/stop_all.sh         # at the end
```

| YAML | Course | Result 05.12. |
|---|---|---|
| (none) | 5 yellow + pink, 2 m | 2 complete runs (big curves after each cone) |
| `early2.yaml` | 5 yellow + pink, 2 m | perfect, close to the cones |
| `spin-early.yaml` | blue at the start, 5 yellow + pink | perfect |
| `farben-nah.yaml` | G G R G R R + pink, 1.8 m | very successful (maybe slightly too close) |
| `blau3.yaml` | G G R G R R + blue + pink, 1.8 m | 1 complete run (circle 540 deg, stop at pink), 1 fail |
| `blau5.yaml` | same, closer | not tested (too dark: YOLO stopped seeing the next cone) |

## Changes
- **Normal slalom, `early_pass_x`** (bag t61_2m): the car kept aiming at the passed cone until it was beside it,
  the last LiDAR track even froze for up to 0.8 s, then up to 2.7 s blind search with steering 0.8 -> big curves.
  Now a cone closer than `early_pass_x` ahead counts as passed and the next one takes over at once. 0 = off.
- **Colour slalom closer**: only parameters (`offset` 0.4, `color_pass_x` 0.3), no code change.
- **Blue at the end, `blue_final`** (bags t70–t73): blue = last colour cone, passed on its left (`spin_dir` right),
  `spin_delay_s` straight, then a right circle around it. The circle ends the `spin_pink_count`-th time pink is
  straight ahead (2 = 180 + 360 = 540 deg; pink is ahead after about half a circle), at the latest after `spin_max_s`.
  After the circle only pink counts (otherwise the car drove back through the slalom).
  - YOLO sees blue only at 2–3 m -> `blue_mem_s`: the blue position is moved with our own motion (dead reckoning,
    `mem_speed` 0.4 m/s) when YOLO loses it. A new blue cone only counts if seen farther than `blue_min_x` 1.4 m
    (YOLO once called a close red cone blue).
  - `color_guard_x`: in colour mode never steer towards a cone closer than this ahead/beside us
    (the car almost drove over the 3rd yellow cone).
- **tracker.py**: a camera-only cone is now only hidden by a track of the SAME colour (a red cone behind a yellow
  one was invisible, the blue cone behind the last red one too); blue is never hidden.
- Without the new parameters the driver behaves exactly as before (checked with 480,000 random inputs);
  `early_pass_x` behaves exactly as on the car (320,000 random inputs).
