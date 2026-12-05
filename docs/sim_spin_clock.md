# Align SPIN integration-test time with bicycle integration

During the geometric-pass work, three full regression rounds returned
145/147, 147/147 and 147/147. The first round's SPIN fixture reported about
0.96 turns instead of two; the turn-count and post-SPIN course checks failed.
The unchanged baseline had also shown intermittent SPIN simulation failures.

`Sim.tick()` integrates a fixed 0.05 s physical step, while the previous test's
driver timed SPIN using wall time. If callback scheduling slows, a nominal
13.19 s two-turn SPIN can contain far fewer physical integration steps. A controlled
probe of both original and modified brains produced 2.0008 turns at 0.05 s wall
intervals and 1.0004 turns at 0.10 s intervals with the same 0.05 s physics step.
This establishes a timing-sensitive harness mechanism; the first failing run did
not retain enough timing detail to attribute every lost step conclusively.

The test-only `ClockedSim` publishes `/it_spin/clock` once for each exact physical
step. Only the isolated driver subprocess receives `use_sim_time=true` and a
remap from `/clock` to that test topic. The simulator timer remains wall-driven,
so its physics and the driver's duration now advance together even under load.
The fixture reports both elapsed simulated time and monotonic wall time.

The course keeps a 90 s simulated-time limit and a separate 180 s hard wall-time
escape. Two-turn tolerance, collision threshold, required passing sides, Pink
stopping distance, one-SPIN requirement and final-zero checks are unchanged.
No production SPIN timing, steering, throttle, real-car launch file, or ROS message
interface changes. `rosgraph_msgs` is added only as a test dependency.

The corrected standalone SPIN integration suite passed all six checks. The final
three-round full results are recorded in `color_target_pass_results.json`; raw
logs preserve both the original failures and the corrected runs. Tests ran in
an independent loopback-only network namespace, not on the car.
