"""Geometric pass evidence and lost-target safety, using synthetic detections."""
import pytest
import rclpy
from slalom_interfaces.msg import Cone, ConeArray

from slalom.driver import Driver, SlalomBrain
from slalom.tracker import ConeTracker, Track

Y, R, P = Cone.YELLOW, Cone.RED, Cone.PINK


def brain(**overrides):
    params = dict(side_rule='color',pass_max_x=1.5,new_cone_jump=0.5,
                  ignore_frames=0,offset=0.5,min_lookahead=0.7,pink_after=3)
    params.update(overrides)
    b = SlalomBrain(**params)
    b.start()
    return b


def feed(b, cones, count=1):
    out = None
    for _ in range(count):
        out = b.update(cones)
    return out


def pass_target(b, color, duplicate=False, other=()):
    side = 1 if color == Y else -1
    points = [(1.5,0.0),(1.3,-0.08),(1.1,-0.16),(0.9,-0.24),
              (0.7,-0.32),(0.5,-0.4),(0.3,-0.5),(0.1,-0.5),
              (-0.05,-0.5),(-0.1,-0.5)]
    for x,y in points:
        target = [(color,x,y*side)] * (2 if duplicate else 1)
        feed(b,target+list(other))


def test_stationary_occlusion_is_not_a_pass():
    b = brain()
    feed(b,[(Y,0.8,0.0)],10)
    feed(b,[],20)
    assert b.passed == 0


def test_repeated_reappearance_of_stationary_target_is_not_recounted():
    b = brain()
    for _ in range(3):
        feed(b,[(Y,0.8,0.0)],10)
        feed(b,[],10)
    assert b.passed == 0


def test_same_target_distance_jump_is_not_a_pass():
    b = brain()
    feed(b,[(Y,0.8,0.0)],10)
    feed(b,[(Y,1.4,0.0)],20)
    assert b.passed == 0


def test_far_visible_target_cannot_replace_hidden_near_target():
    b = brain()
    feed(b,[(Y,0.8,0.0),(R,2.0,0.0)],10)
    assert feed(b,[(R,2.0,0.0)],20) is None
    assert b.passed == 0 and b.side == 1


@pytest.mark.parametrize('color,side',[(Y,1),(R,-1)])
def test_forward_to_rear_crossing_counts_once(color,side):
    b = brain()
    pass_target(b,color)
    assert b.passed == 1
    assert b.side == side
    feed(b,[(color,-0.1,-0.5*side)],20)
    assert b.passed == 1


def test_duplicate_messages_and_detections_do_not_recount_crossing():
    b = brain()
    pass_target(b,Y,duplicate=True)
    feed(b,[(Y,-0.1,-0.5),(Y,-0.1,-0.5)],20)
    assert b.passed == 1


def test_recently_passed_target_reappearing_just_ahead_is_ignored():
    b = brain()
    pass_target(b,Y)
    feed(b,[(Y,0.05,-0.5)],50)
    assert b.passed == 1
    assert b.update([(Y,0.05,-0.5)]) is None


def test_a_single_negative_position_is_not_sufficient():
    b = brain()
    for x,y in [(1.0,-0.1),(0.8,-0.2),(0.6,-0.3),(0.4,-0.4),(0.2,-0.5)]:
        feed(b,[(Y,x,y)])
    feed(b,[(Y,-0.01,-0.5)])
    feed(b,[(Y,0.05,-0.5)])
    assert b.passed == 0


def test_crossing_on_wrong_side_does_not_count():
    b = brain()
    for x,y in [(1.0,0.1),(0.8,0.2),(0.6,0.3),(0.4,0.4),(0.2,0.5),(-0.01,0.5),(-0.1,0.5)]:
        feed(b,[(Y,x,y)])
    assert feed(b,[(Y,-0.1,0.5)],20) is None
    assert b.passed == 0


def test_tiny_position_noise_without_approach_progress_does_not_count():
    b = brain()
    feed(b,[(Y,0.05,-0.5)],4)
    feed(b,[(Y,-0.05,-0.5)],20)
    assert b.passed == 0


@pytest.mark.parametrize('colors',[[Y,Y],[R,R],[Y,R],[R,Y],[Y,R,Y],[R,R,Y],[Y,R,R]])
def test_mixed_sequences_count_each_geometric_pass(colors):
    b = brain()
    for i,color in enumerate(colors):
        pass_target(b,color)
        assert b.passed == i+1
        assert b.side == (1 if color == Y else -1)


def test_three_real_passes_enable_pink_stop():
    b = brain()
    for color in [Y,R,R]:
        pass_target(b,color)
    assert b.passed == 3
    assert b.update([(P,0.5,0.0)]) is None
    assert b.state == 'DONE'


def test_loss_hold_then_stop_and_recovery_without_false_pass():
    b = brain()
    previous = feed(b,[(Y,0.8,0.0)],10)
    assert b.update([]) == previous
    assert feed(b,[],10) is None
    assert b.update([(Y,0.75,0.0)]) is not None
    assert b.passed == 0


def test_message_order_does_not_change_locked_target():
    b = brain()
    for _ in range(10):
        b.update([(R,2.0,0.0),(Y,0.8,0.0)])
        b.update([(Y,0.8,0.0),(R,2.0,0.0)])
    assert b.passed == 0 and b.side == 1


def test_tracker_publishes_short_rear_track_for_pass_confirmation():
    t = ConeTracker(publish_rear=True)
    t.tracks = [Track(Y,-0.1,-0.5,0)]
    assert t.update_camera([]) == [(Y,-0.1,-0.5,1.0)]


def test_tracker_still_drops_track_behind_configured_rear_limit():
    t = ConeTracker(publish_rear=True)
    t.tracks = [Track(Y,-0.21,-0.5,0)]
    assert t.update_camera([]) == []


@pytest.mark.parametrize('hz',[11,20])
def test_recovery_is_opposite_previous_pass_and_time_bounded(hz):
    b=brain()
    pass_target(b,Y)
    stopped=False
    for i in range(int(3.2*hz)+2):
        u=b.update([],1/hz)
        if u is None:
            stopped=True
            break
        assert u<0.0
    assert stopped and (i+1)/hz<=3.2
    assert b.passed==1 and b.side==1


def test_recovery_can_be_disabled():
    b=brain(color_search_s=0.0)
    pass_target(b,Y)
    assert b.update([]) is None


def test_new_far_side_target_is_not_chased_before_alignment():
    b=brain()
    assert b.update([(Y,0.5,1.0)]) is None
    assert b.passed==0


def test_centerline_crossing_does_not_count_as_a_correct_pass():
    b=brain()
    for x in [1.0,0.8,0.6,0.4,0.2,0.0,-0.1]:
        b.update([(Y,x,0.0)])
    assert b.passed==0


def test_explicit_early_pass_plane_still_needs_two_observations():
    b=brain(color_pass_x=0.2)
    for x,y in [(1.0,-0.1),(0.8,-0.2),(0.6,-0.3),(0.4,-0.4),(0.2,-0.5)]:
        b.update([(Y,x,y)])
    assert b.passed==0
    b.update([(Y,0.15,-0.5)])
    assert b.passed==1


@pytest.mark.parametrize('ignore_frames',[0,12])
def test_legacy_ignore_frames_do_not_hide_a_new_locked_target(ignore_frames):
    b=brain(ignore_frames=ignore_frames)
    pass_target(b,Y)
    pass_target(b,R)
    assert b.passed==2


@pytest.mark.parametrize('name',['color_target_gate','color_pass_min_progress'])
@pytest.mark.parametrize('value',[0.0,float('nan'),float('inf'),True])
def test_invalid_association_settings_are_rejected(name,value):
    with pytest.raises(ValueError):
        brain(**{name:value})


@pytest.fixture
def driver(request):
    extra=[]
    for name,value in getattr(request,'param',{}).items():
        extra+=['-p',f'{name}:={value}']
    rclpy.init(args=['test_color_pass','--ros-args','-p','side_rule:=color',
                     '-p','cmd_topic:=/test_color_pass/cmd_vel',
                     '-p','cones_topic:=/test_color_pass/cones',
                     '-r','/scan:=/test_color_pass/scan','-r','/joy:=/test_color_pass/joy',*extra],domain_id=88)
    node = Driver()
    node.pub = Recorder()
    node.brain.start()
    yield node
    node.destroy_node()
    rclpy.shutdown()


class Recorder:
    def __init__(self):
        self.messages=[]

    def publish(self,msg):
        self.messages.append(msg)


def test_driver_sends_zero_for_fresh_empty_messages(driver):
    driver.on_cones(ConeArray())
    assert driver.pub.messages
    assert driver.pub.messages[-1].linear.x == 0.0
    assert driver.pub.messages[-1].angular.z == 0.0


def test_driver_stops_when_near_target_is_lost_even_with_live_messages(driver):
    message = ConeArray()
    cone = Cone()
    cone.color,cone.x,cone.y,cone.confidence=Y,0.8,0.0,1.0
    message.cones.append(cone)
    driver.on_cones(message)
    for _ in range(20):
        driver.on_cones(ConeArray())
    assert driver.brain.passed == 0
    assert driver.pub.messages[-1].linear.x == 0.0


def test_camera_only_slalom_cannot_start_or_steal_a_target(driver):
    message=ConeArray()
    cone=Cone()
    cone.color,cone.x,cone.y,cone.confidence=Y,1.2,0.0,0.5
    message.cones.append(cone)
    driver.on_cones(message)
    assert driver.pub.messages[-1].linear.x == 0.0


def test_camera_only_far_cone_cannot_replace_a_lost_near_cone(driver):
    near=Cone()
    near.color,near.x,near.y,near.confidence=Y,0.8,0.0,1.0
    message=ConeArray()
    message.cones.append(near)
    driver.on_cones(message)
    far=Cone()
    far.color,far.x,far.y,far.confidence=R,2.0,0.0,0.5
    message=ConeArray()
    message.cones.append(far)
    for _ in range(10):
        driver.on_cones(message)
    assert driver.brain.passed==0 and driver.brain.side==1
    assert driver.pub.messages[-1].linear.x==0.0


def test_camera_only_pink_retains_stop_priority(driver):
    near=Cone()
    near.color,near.x,near.y,near.confidence=Y,1.2,0.0,1.0
    message=ConeArray()
    message.cones.append(near)
    driver.on_cones(message)
    driver.brain.passed=3
    pink=Cone()
    pink.color,pink.x,pink.y,pink.confidence=P,0.5,0.0,0.5
    message=ConeArray()
    message.cones.append(pink)
    driver.on_cones(message)
    assert driver.brain.state=='DONE'
    assert driver.pub.messages[-1].linear.x==0.0


@pytest.mark.parametrize('driver',[{'color_search_s':0.0,'color_target_gate':0.4,
                                   'color_pass_min_progress':0.2,'color_acquire_fov_deg':50.0}],indirect=True)
def test_geometric_settings_reach_the_brain(driver):
    assert driver.brain.color_search_s==0.0
    assert driver.brain.color_target_gate==0.4
    assert driver.brain.color_pass_min_progress==0.2
