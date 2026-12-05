"""Color-side regression tests with synthetic detections, never real hardware."""
import pytest
import rclpy
from rclpy.duration import Duration
from sensor_msgs.msg import Joy
from slalom_interfaces.msg import Cone, ConeArray

from slalom.driver import Driver, SlalomBrain


Y, R, P = Cone.YELLOW, Cone.RED, Cone.PINK


def make_brain(**overrides):
    params = dict(side_rule='color', new_cone_jump=0.5, pass_max_x=1.5,
                  ignore_frames=0, offset=0.5, min_lookahead=0.7,
                  pink_after=3, pink_max_y=0.5)
    params.update(overrides)
    value = SlalomBrain(**params)
    value.start()
    return value


def feed(brain, color, x, frames=1):
    value = None
    for _ in range(frames):
        value = brain.update([(color, x, 0.0)])
    return value


def pass_cone(brain, color):
    side = 1 if color == Y else -1
    for x,y in [(1.5,0.0),(1.3,-0.08),(1.1,-0.16),(0.9,-0.24),
                (0.7,-0.32),(0.5,-0.4),(0.3,-0.5),(0.1,-0.5),
                (-0.05,-0.5),(-0.1,-0.5)]:
        brain.update([(color,x,y*side)])


@pytest.mark.parametrize('color,wrong,side', [(Y, R, 1), (R, Y, -1)])
def test_single_far_color_error_keeps_confirmed_side(color, wrong, side):
    brain = make_brain()
    feed(brain, color, 1.2, 10)
    steer = feed(brain, wrong, 1.2)
    assert brain.side == side
    assert steer * side > 0.0
    feed(brain, color, 1.1)
    assert brain.side == side


@pytest.mark.parametrize('color,wrong,side', [(Y, R, 1), (R, Y, -1)])
def test_one_wrong_frame_before_lock_does_not_lock_wrong_side(color, wrong, side):
    brain = make_brain()
    feed(brain, color, 1.2, 10)
    feed(brain, wrong, 0.91)
    steer = feed(brain, color, 0.85, 15)
    assert brain.side == side
    assert steer * side > 0.0


@pytest.mark.parametrize('color,side', [(Y, 1), (R, -1)])
def test_first_close_observation_retains_immediate_response(color, side):
    brain = make_brain()
    assert feed(brain, color, 0.6) * side > 0.0
    assert brain.side == side


@pytest.mark.parametrize('color,wrong,side', [(Y, R, 1), (R, Y, -1)])
def test_confirmed_close_side_is_not_changed_by_later_labels(color, wrong, side):
    brain = make_brain()
    feed(brain, color, 1.2, 10)
    feed(brain, color, 1.0)
    feed(brain, wrong, 0.8, 20)
    assert brain.side == side


def test_consistent_far_color_change_can_recover():
    brain = make_brain()
    feed(brain, R, 1.2, 10)
    feed(brain, Y, 1.2, 2)
    assert brain.side == 1


def test_color_error_frames_must_be_consecutive():
    brain = make_brain()
    feed(brain, Y, 1.2, 10)
    feed(brain, R, 1.2)
    brain.update([])  # A missing frame interrupts evidence, not the held steering.
    feed(brain, R, 1.2)
    assert brain.side == 1


def test_correct_frame_interrupts_opposite_color_evidence():
    brain = make_brain()
    feed(brain, Y, 1.2, 10)
    for color in [R, Y, R, Y, R]:
        feed(brain, color, 1.2)
        assert brain.side == 1


def test_jump_hold_interrupts_opposite_color_evidence():
    brain = make_brain()
    feed(brain, Y, 1.2, 10)
    feed(brain, R, 1.2)
    feed(brain, R, 2.0, 2)  # Not an accepted observation of the current target.
    feed(brain, R, 1.2)
    assert brain.side == 1


def test_lock_boundary_interrupts_opposite_color_evidence():
    brain = make_brain()
    feed(brain, Y, 1.2, 10)
    feed(brain, R, 0.91)
    feed(brain, R, 0.89)
    feed(brain, R, 0.91)
    assert brain.side == 1


@pytest.mark.parametrize('colors', [[Y,Y], [R,R], [Y,R], [R,Y],
                                   [Y,R,Y], [R,R,Y], [Y,R,R]])
def test_target_handoffs_keep_color_rule(colors):
    brain = make_brain()
    for index, color in enumerate(colors):
        pass_cone(brain, color)
        assert brain.side == (1 if color == Y else -1)
        assert brain.passed == index+1


def test_next_target_does_not_inherit_unconfirmed_color():
    brain = make_brain()
    feed(brain, Y, 1.2, 10)
    feed(brain, R, 1.2)  # Unconfirmed red belongs to the old target.
    feed(brain, Y, 1.3)
    pass_cone(brain, Y)
    feed(brain, R, 1.5, 5)
    assert brain.passed == 1 and brain.side == -1
    feed(brain, Y, 1.5)  # First contrary observation for the new red target.
    assert brain.side == -1


def test_distant_reacquisition_waits_for_target_identity():
    brain = make_brain()
    feed(brain, Y, 2.0, 10)
    for _ in range(brain.pink_hold + 1):
        brain.update([])
    assert brain.state == 'SEARCH' and brain.passed == 0
    assert feed(brain, R, 0.8) is None
    assert brain.side == 1


def test_start_clears_unconfirmed_color():
    brain = make_brain()
    feed(brain, Y, 1.2, 10)
    feed(brain, R, 1.2)
    brain.stop()
    brain.start()
    feed(brain, Y, 1.2)
    feed(brain, R, 1.2)
    assert brain.side == 1


def test_mixed_course_stops_at_pink_and_stays_done():
    brain = make_brain()
    for color in [Y,R,R]:
        pass_cone(brain, color)
    feed(brain, P, 2.0, 20)
    assert feed(brain, P, 0.6) is None
    assert brain.passed == 3 and brain.state == 'DONE'
    assert feed(brain, Y, 1.2, 10) is None


@pytest.mark.parametrize('frames', [1,2,3])
def test_configurable_confirmation_window(frames):
    brain = make_brain(color_confirm_frames=frames)
    feed(brain, Y, 1.2, 10)
    for _ in range(frames - 1):
        feed(brain, R, 1.2)
        assert brain.side == 1
    feed(brain, R, 1.2)
    assert brain.side == -1


@pytest.mark.parametrize('frames', [0,-1,1.5,True,'2'])
def test_invalid_confirmation_window_is_rejected(frames):
    with pytest.raises(ValueError, match='positive integer'):
        make_brain(color_confirm_frames=frames)


def test_spin_breaks_unconfirmed_color_evidence():
    brain = make_brain(spin_enable=True, spin_frames=1, spin_time_s=0.1)
    feed(brain, Y, 1.2, 10)
    feed(brain, R, 1.2)
    assert brain.spin_step([(Cone.BLUE,0.8,0.0)], 1.0) is not None
    assert brain.spin_step([], 1.2) is None
    feed(brain, Y, 1.2)
    feed(brain, R, 1.2)
    assert brain.side == 1 and brain.spins == 1


@pytest.fixture
def driver(request):
    frames = getattr(request, 'param', 2)
    rclpy.init(args=['test_driver_color', '--ros-args', '-p', 'side_rule:=color',
                     '-p', f'color_confirm_frames:={frames}',
                     '-p', 'cmd_topic:=/test_color/cmd_vel',
                     '-p', 'cones_topic:=/test_color/cones',
                     '-r', '/scan:=/test_color/scan', '-r', '/joy:=/test_color/joy'],
               domain_id=88)
    node = Driver()
    node.pub = FakePublisher()
    yield node
    node.destroy_node()
    rclpy.shutdown()


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def on_cone(node, color, x=1.2):
    c = Cone()
    c.color, c.x, c.y, c.confidence = color, float(x), 0.0, 1.0
    message = ConeArray()
    message.cones.append(c)
    node.on_cones(message)


def test_driver_output_keeps_left_sign_after_one_red_frame(driver):
    driver.brain.start()
    for _ in range(10):
        on_cone(driver, Y)
    on_cone(driver, R)
    assert driver.pub.messages[-1].angular.z < 0.0


@pytest.mark.parametrize('button', [1,9])
def test_manual_stop_with_pending_color_is_immediate(driver, button):
    driver.brain.start()
    on_cone(driver, Y)
    on_cone(driver, R)
    message = Joy()
    message.buttons = [0]*13
    message.buttons[button] = 1
    driver.on_joy(message)
    assert driver.brain.state == 'IDLE'
    assert driver.pub.messages[-1].linear.x == 0.0
    assert driver.pub.messages[-1].angular.z == 0.0


def test_watchdog_with_pending_color_stops(driver):
    driver.brain.start()
    on_cone(driver, Y)
    on_cone(driver, R)
    driver.last_msg_time = driver.get_clock().now() - Duration(seconds=1.0)
    driver.check_watchdog()
    assert driver.pub.messages[-1].linear.x == 0.0
    assert driver.pub.messages[-1].angular.z == 0.0


@pytest.mark.parametrize('driver', [3], indirect=True)
def test_ros_parameter_reaches_brain(driver):
    assert driver.get_parameter('color_confirm_frames').value == 3
    driver.brain.start()
    for _ in range(10):
        on_cone(driver, Y)
    for _ in range(2):
        on_cone(driver, R)
        assert driver.brain.side == 1
    on_cone(driver, R)
    assert driver.brain.side == -1
