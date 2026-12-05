"""Simulator test (software-in-the-loop) of the blue-cone SPIN: real Sim + real driver.

Same set-up as test_sim_driver_integration.py (Sim node inside this process,
driver as its own process, car parameters read from car_scripts/run_driver.sh),
plus spin_enable. Course: a blue cone just in front of the start, then 5 yellow
cones 1.5 m apart and the pink stop cone (no wall cones).

The driver must turn 2 full circles at the blue cone, only once, and then drive
the normal slalom to the pink cone. spin_time_s is computed for exactly 2 turns
IN THE SIMULATOR (perfect bicycle model). On the real car it must be measured.

It can never move the car: own ROS domain (42), localhost-only discovery and
topics remapped to /it_spin/... (never /cmd_vel).
"""
import math
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from slalom_interfaces.msg import Cone

from slalom.sim import Sim

TEST_DOMAIN = 42
CMD_TOPIC = '/it_spin/cmd_vel'
CONES_TOPIC = '/it_spin/cones'
TOPIC_ARGS = ['-p', f'cmd_topic:={CMD_TOPIC}', '-p', f'cones_topic:={CONES_TOPIC}']
SPACING = 1.5
BLUE = (0.9, -0.1)          # m, just in front of the start
N_CONES = 5                 # run_driver.sh has pink_after 4: pink only counts after 4 passed cones
YELLOWS = [(1.5 + i * SPACING, 0.0) for i in range(N_CONES)]
PINK = (1.5 + N_CONES * SPACING, 0.0)
SPIN_THROTTLE = 0.6         # sim: 0.6 m/s -> 2 turns in ~13 s
TURNING_RADIUS = 0.63       # sim default (measured on the car in G4)
SPIN_TIME = 2 * 2 * math.pi * TURNING_RADIUS / SPIN_THROTTLE   # 2 turns in the sim (max_speed 1 m/s)
TIME_LIMIT = 90.0
WALL_LIMIT = 180.0
HIT_DIST = 0.15
CLOCK_TOPIC = '/it_spin/clock'

RUN_DRIVER = Path(__file__).resolve().parents[2] / 'car_scripts' / 'run_driver.sh'
CAR_ONLY = {'cones_topic', 'cmd_topic', 'steering_trim'}

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
# the driver process gets its own environment (not os.environ: the other test files use domain 99)
DRIVER_ENV = {**os.environ, 'ROS_DOMAIN_ID': str(TEST_DOMAIN), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}


def car_params():
    found = re.findall(r'-p\s+(\w+):=(\S+)', RUN_DRIVER.read_text())
    return [arg for name, value in found if name not in CAR_ONLY
            for arg in ('-p', f'{name}:={value}')]


class ClockedSim(Sim):
    """Advance the driver's clock by the exact step used for bicycle integration."""
    def __init__(self):
        super().__init__()
        self.clock_pub = self.create_publisher(Clock, CLOCK_TOPIC, 10)

    def tick(self):
        stamp = Clock()
        ns = (self.ticks + 1) * round(self.dt * 1e9)
        stamp.clock.sec, stamp.clock.nanosec = divmod(ns, 1_000_000_000)
        self.clock_pub.publish(stamp)
        super().tick()


@pytest.fixture(scope='module')
def run():
    rclpy.init(args=['test_sim_spin', '--ros-args', '-p', 'plot:=false', *TOPIC_ARGS],
               domain_id=TEST_DOMAIN)
    sim = ClockedSim()
    sim.cones = [(Cone.BLUE, *BLUE)] + [(Cone.YELLOW, x, y) for x, y in YELLOWS] + [(Cone.PINK, *PINK)]
    observer = Node('it_spin_observer')
    cmds = []
    observer.create_subscription(Twist, CMD_TOPIC, cmds.append, 100)
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    executor.add_node(observer)
    params = car_params() + ['-p', 'spin_enable:=true', '-p', f'spin_time_s:={SPIN_TIME:.3f}',
                             '-p', f'spin_throttle:={SPIN_THROTTLE}', '-p', 'spin_dir:=left',
                             '-p', 'use_sim_time:=true', '-r', f'/clock:={CLOCK_TOPIC}']
    driver = subprocess.Popen(
        [sys.executable, '-m', 'slalom.driver', '--ros-args', *TOPIC_ARGS, *params, '-p', 'autostart:=true'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=DRIVER_ENV)

    yaws = []
    moved = stopped = False
    stop_time = None
    start = time.monotonic()
    try:
        while sim.ticks * sim.dt < TIME_LIMIT and time.monotonic() - start < WALL_LIMIT:
            executor.spin_once(timeout_sec=0.02)
            yaws.append((len(sim.trace), sim.yaw))   # (trace index, heading)
            if sim.speed > 0.0:
                moved, stop_time = True, None
            elif moved and stop_time is None:
                stop_time = time.monotonic()
            if stop_time is not None and time.monotonic() - stop_time > 1.0:
                stopped = True
                break
    finally:
        driver.send_signal(signal.SIGINT)
        try:
            log, _ = driver.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            driver.kill()
            log, _ = driver.communicate()
        result = SimpleNamespace(trace=list(sim.trace), cmds=list(cmds), yaws=yaws, moved=moved,
                                 stopped=stopped, drive_time=time.monotonic() - start,
                                 sim_time=sim.ticks * sim.dt,
                                 states=[line for line in log.splitlines() if 'State' in line])
        sim.destroy_node()
        observer.destroy_node()
        rclpy.shutdown()
    print(f'spin_time_s {SPIN_TIME:.2f}, simulated time {result.sim_time:.1f} s, '
          f'wall time {result.drive_time:.1f} s, driver states:')
    print('\n'.join(result.states))
    return result


def side_of(trace, cone_x, cone_y, after):
    """'left'/'right': where the car was when it reached the cone's x (after trace index `after`)."""
    for x, y in trace[after:]:
        if x >= cone_x:
            return 'left' if y > cone_y else 'right'
    return 'never reached'


def test_spin_happens_exactly_once(run):
    spins = [s for s in run.states if 'State SPIN' in s]
    assert len(spins) == 1, run.states


def test_spin_is_two_full_turns(run):
    # at the end the car drives along the cone line again: heading = 2 full left turns
    turns = run.yaws[-1][1] / (2 * math.pi)
    assert 1.9 < turns < 2.1, f'{turns:.2f} turns'


def test_slalom_after_spin(run):
    # after the 2 turns the car is back about where it started -> look only at the
    # part of the drive after the yaw stopped growing
    i = next(i for i, yaw in run.yaws if yaw > 4 * math.pi - 0.3)
    sides = [side_of(run.trace, x, y, i) for x, y in YELLOWS]
    assert sides == ['left' if k % 2 == 0 else 'right' for k in range(N_CONES)]


def test_stops_before_pink(run):
    assert run.stopped, f'no stop within {TIME_LIMIT:.0f} s'
    x, y = run.trace[-1]
    d = math.hypot(PINK[0] - x, PINK[1] - y)
    assert x < PINK[0] and 0.4 < d < 1.0, f'stopped {d:.2f} m from the pink cone'


def test_no_cone_is_hit(run):
    cones = [BLUE, PINK] + YELLOWS
    closest = min(math.hypot(x - cx, y - cy) for x, y in run.trace for cx, cy in cones)
    assert closest > HIT_DIST, f'the car came {closest:.2f} m close to a cone'


def test_last_command_is_zero(run):
    last = run.cmds[-1]
    assert last.linear.x == 0.0 and last.angular.z == 0.0
