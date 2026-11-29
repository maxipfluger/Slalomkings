"""Tests for the blue-cone SPIN mode (2 full turns, then back to the slalom).

Checks: the turns only start for a blue cone that is close AND seen several
messages in a row, they end after spin_time_s and the slalom goes on, one blue
cone gives only one SPIN, every stop path still works during SPIN, and nothing
changes when spin_enable is false (the default).

These tests can never move the car:
  - own ROS domain (TEST_DOMAIN) with localhost-only discovery,
  - the driver's topics are remapped to /test_spin/...,
  - the node tests replace the publisher with a fake one that only records messages.

Run (inside the ROS workspace):
    colcon test --packages-select slalom && colcon test-result --verbose
"""
import os
import signal
import subprocess
import sys
import time

import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from slalom_interfaces.msg import Cone, ConeArray

from slalom.driver import Driver, SlalomBrain, TrackBrain

TEST_DOMAIN = 42
CMD_TOPIC = '/test_spin/cmd_vel'
CONES_TOPIC = '/test_spin/cones'
TOPIC_ARGS = ['-p', f'cmd_topic:={CMD_TOPIC}', '-p', f'cones_topic:={CONES_TOPIC}']
SPIN_ARGS = ['-p', 'spin_enable:=true', '-p', 'spin_throttle:=0.25']
CIRCLE, L1 = 1, 9   # SDL button numbers, see docs/car_measurements.md

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
# the driver process gets its own environment (not os.environ: the other test files use domain 99)
DRIVER_ENV = {**os.environ, 'ROS_DOMAIN_ID': str(TEST_DOMAIN), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}

Y = Cone.YELLOW
B = Cone.BLUE
NEAR_BLUE = (B, 0.8, 0.2)       # closer than spin_max_x (1.0 m)
FAR_BLUE = (B, 2.0, 0.0)        # like the yellow cone YOLO took for blue at 2 m
YELLOW = (Y, 2.0, 0.0)


# ---------- helpers ----------
class FakePublisher:
    """Stands in for the real publisher: records messages instead of sending them."""

    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def cone_msg(*items):
    msg = ConeArray()
    for color, x, y in items:
        c = Cone()
        c.color, c.x, c.y, c.confidence = color, float(x), float(y), 1.0
        msg.cones.append(c)
    return msg


def joy(button):
    msg = Joy()
    msg.buttons = [0] * 13
    msg.buttons[button] = 1
    return msg


def is_zero(cmd):
    return cmd.linear.x == 0.0 and cmd.angular.z == 0.0


def spin_brain(**kw):
    brain = SlalomBrain(spin_enable=True, **kw)
    brain.start()
    return brain


def feed(brain, cones, n, t0=0.0, dt=0.1):
    """n cone messages, 0.1 s apart. Returns (last spin_step result, time after)."""
    out = None
    t = t0
    for _ in range(n):
        out = brain.spin_step(cones, t)
        if out is None:
            brain.update(cones)
        t += dt
    return out, t


# ---------- SlalomBrain: when does SPIN start? ----------
def test_close_blue_seen_n_times_starts_spin():
    brain = spin_brain(spin_frames=3)
    assert brain.spin_step([YELLOW, NEAR_BLUE], 0.0) is None
    assert brain.spin_step([YELLOW, NEAR_BLUE], 0.1) is None
    assert brain.spin_step([YELLOW, NEAR_BLUE], 0.2) == pytest.approx(1.0)   # 3rd: full lock left
    assert brain.state == 'SPIN'


def test_spin_direction_right():
    brain = spin_brain(spin_dir='right', spin_steer=0.9)
    out, _ = feed(brain, [NEAR_BLUE], 3)
    assert out == pytest.approx(-0.9)


def test_far_blue_does_not_start_spin():
    brain = spin_brain()
    for i in range(30):
        assert brain.spin_step([YELLOW, FAR_BLUE], i * 0.1) is None
    assert brain.state != 'SPIN'


def test_blue_beside_the_car_does_not_start_spin():
    brain = spin_brain()
    out, _ = feed(brain, [YELLOW, (B, 0.8, 1.5)], 10)
    assert out is None and brain.state != 'SPIN'


@pytest.mark.parametrize('pattern', [
    [1, 0, 0, 0, 0],            # seen once
    [1, 1, 0, 1, 1, 0, 1, 0],   # never 3 in a row (flicker / false detection)
], ids=['once', 'flicker'])
def test_blue_not_seen_n_times_in_a_row_does_not_start_spin(pattern):
    brain = spin_brain(spin_frames=3)
    for i, seen in enumerate(pattern):
        cones = [YELLOW, NEAR_BLUE] if seen else [YELLOW]
        assert brain.spin_step(cones, i * 0.1) is None
    assert brain.state != 'SPIN'


def test_no_spin_when_idle_or_done():
    brain = SlalomBrain(spin_enable=True)               # not started = IDLE
    out, _ = feed(brain, [NEAR_BLUE], 5)
    assert out is None and brain.state == 'IDLE'
    brain.start()
    brain.state = 'DONE'
    out, _ = feed(brain, [NEAR_BLUE], 5)
    assert out is None and brain.state == 'DONE'


def test_invalid_spin_dir_is_refused():
    with pytest.raises(ValueError):
        SlalomBrain(spin_dir='links')


# ---------- SlalomBrain: SPIN ends and the slalom goes on ----------
def test_spin_ends_after_spin_time_and_slalom_resumes():
    brain = spin_brain(spin_time_s=2.0, spin_frames=3)
    feed(brain, [YELLOW], 5)                            # normal slalom first
    passed, side = brain.passed, brain.side
    state_before = brain.state
    out, t = feed(brain, [YELLOW, NEAR_BLUE], 3, t0=1.0)
    assert brain.state == 'SPIN'
    t0 = brain.spin_t0
    # still turning just before spin_time_s, whatever the camera sees (yellow, pink, nothing)
    for t, cones in ((t0 + 0.5, [YELLOW]), (t0 + 1.0, [(Cone.PINK, 0.5, 0.0)]), (t0 + 1.9, [])):
        assert brain.spin_step(cones, t) == pytest.approx(1.0)
        assert brain.state == 'SPIN'
    # time is up -> back to the slalom: spin_step gives None, update() steers again
    assert brain.spin_step([YELLOW], t0 + 2.05) is None
    assert brain.state == state_before
    assert brain.update([YELLOW]) is not None
    assert (brain.passed, brain.side) == (passed, side)   # slalom memory kept


def test_one_blue_cone_gives_only_one_spin():
    brain = spin_brain(spin_time_s=1.0, spin_rearm_s=3.0)
    _, t = feed(brain, [YELLOW, NEAR_BLUE], 3)
    assert brain.state == 'SPIN'
    # after the turns the same blue cone is still in front of the car
    out, t = feed(brain, [YELLOW, NEAR_BLUE], 50, t0=t + 1.0)
    assert out is None and brain.spins == 1 and brain.state != 'SPIN'
    # blue cone out of sight, but not long enough -> still no new SPIN
    _, t = feed(brain, [YELLOW], 10, t0=t)              # 1 s
    out, t = feed(brain, [YELLOW, NEAR_BLUE], 5, t0=t)
    assert out is None and brain.spins == 1
    # out of sight for more than spin_rearm_s -> the NEXT blue cone starts a new SPIN
    _, t = feed(brain, [YELLOW], 35, t0=t)              # 3.5 s
    out, t = feed(brain, [YELLOW, NEAR_BLUE], 3, t0=t)
    assert brain.state == 'SPIN' and brain.spins == 2


def test_start_after_stop_clears_spin():
    brain = spin_brain()
    feed(brain, [NEAR_BLUE], 3)
    assert brain.state == 'SPIN'
    brain.stop()
    assert brain.state == 'IDLE'
    brain.start()
    assert brain.state == 'APPROACH' and brain.spin_armed and brain.spin_seen == 0


def test_track_brain_also_spins():
    brain = TrackBrain(spin_enable=True, spin_time_s=1.0)
    brain.start()
    for i in range(3):
        out = brain.spin_step([YELLOW, NEAR_BLUE], i * 0.1)
    assert out == pytest.approx(1.0) and brain.state == 'SPIN'
    assert brain.spin_step([YELLOW], 1.5) is None
    assert brain.update([YELLOW], 0.09) is not None


# ---------- SPIN disabled (default): blue cones change nothing ----------
def test_disabled_by_default_blue_changes_nothing():
    plain = SlalomBrain()
    other = SlalomBrain()
    plain.start()
    other.start()
    for i in range(40):
        x = 2.0 - 0.04 * i
        assert other.spin_step([(Y, x, 0.1), NEAR_BLUE], i * 0.1) is None
        assert other.update([(Y, x, 0.1), NEAR_BLUE]) == plain.update([(Y, x, 0.1)])
        assert other.state == plain.state != 'SPIN'


# ---------- Driver node ----------
@pytest.fixture
def make_driver():
    """make_driver(*ros_args) -> Driver whose output goes into a FakePublisher. Nothing is spun or sent."""
    nodes = []

    def make(*extra):
        rclpy.init(args=['test_driver_spin', '--ros-args', *TOPIC_ARGS, *extra], domain_id=TEST_DOMAIN)
        node = Driver()
        node.pub = FakePublisher()
        nodes.append(node)
        return node
    yield make
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


def spin_driver(make_driver):
    driver = make_driver(*SPIN_ARGS)
    driver.brain.start()
    for _ in range(3):
        driver.on_cones(cone_msg(YELLOW, NEAR_BLUE))
    assert driver.brain.state == 'SPIN'
    return driver


def test_driver_spin_publishes_spin_throttle_and_full_lock(make_driver):
    driver = spin_driver(make_driver)
    cmd = driver.pub.msgs[-1]
    assert cmd.linear.x == pytest.approx(0.25)
    assert cmd.angular.z == pytest.approx(-1.0)     # left on the real car (steering_sign -1)


@pytest.mark.parametrize('button', [CIRCLE, L1], ids=['circle', 'L1'])
def test_stop_button_during_spin(make_driver, button):
    driver = spin_driver(make_driver)
    driver.on_joy(joy(button))
    assert driver.brain.state == 'IDLE'
    assert is_zero(driver.pub.msgs[-1])
    driver.on_cones(cone_msg(YELLOW, NEAR_BLUE))   # cones keep coming: must stay stopped
    assert driver.brain.state == 'IDLE'
    assert all(is_zero(m) for m in driver.pub.msgs[-2:])


def test_watchdog_during_spin(make_driver):
    driver = spin_driver(make_driver)
    driver.last_msg_time = driver.get_clock().now() - Duration(seconds=1.0)
    driver.check_watchdog()
    assert is_zero(driver.pub.msgs[-1])


def test_driver_default_ignores_blue(make_driver):
    driver = make_driver()                          # spin_enable not set -> false
    assert driver.brain.spin_enable is False
    driver.brain.start()
    for _ in range(10):
        driver.on_cones(cone_msg(YELLOW, NEAR_BLUE))
        assert driver.brain.state != 'SPIN'
        assert driver.pub.msgs[-1].linear.x == pytest.approx(0.3)
    assert abs(driver.pub.msgs[-1].angular.z) < 1.0


# ---------- end to end: Ctrl+C during SPIN ----------
def test_ctrl_c_during_spin_leaves_zero_command():
    rclpy.init(domain_id=TEST_DOMAIN)
    node = Node('spin_ctrl_c_tester')
    received = []
    node.create_subscription(Twist, CMD_TOPIC, received.append, 50)
    cones_pub = node.create_publisher(ConeArray, CONES_TOPIC, 10)
    # watchdog_s is huge so that a zero can only come from the shutdown code
    proc = subprocess.Popen([sys.executable, '-m', 'slalom.driver', '--ros-args', *TOPIC_ARGS, *SPIN_ARGS,
                             '-p', 'autostart:=true', '-p', 'watchdog_s:=60.0', '-p', 'spin_time_s:=60.0'],
                            env=DRIVER_ENV)

    def spinning():
        return received and received[-1].linear.x == pytest.approx(0.25) and abs(received[-1].angular.z) == 1.0
    try:
        deadline = time.time() + 10.0
        while time.time() < deadline and not spinning():
            cones_pub.publish(cone_msg(YELLOW, NEAR_BLUE))
            rclpy.spin_once(node, timeout_sec=0.05)
        assert spinning(), 'driver never started the SPIN'

        proc.send_signal(signal.SIGINT)                  # same as pressing Ctrl+C
        proc.wait(timeout=5.0)
        end = time.time() + 1.0
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if proc.poll() is None:
            proc.kill()
        node.destroy_node()
        rclpy.shutdown()

    last = received[-1]
    assert is_zero(last), f'after Ctrl+C the car would keep turning with linear.x={last.linear.x}'
    assert proc.returncode == 0
