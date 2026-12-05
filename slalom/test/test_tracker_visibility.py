"""Visibility-aware color age must remain bounded without new LiDAR scans."""
import math

from slalom.tracker import ConeTracker, Track


def scan(tracker,angle,r=math.sqrt(2.0)):
    tracker.update_scan(angle-0.005,0.005,0.02,12.0,[r,r,r])


def test_lidar_confirmed_track_outside_camera_view_is_retained():
    t=ConeTracker(yaw_offset_deg=0.0,visibility_age=True)
    t.tracks=[Track(0,1.0,1.0,0)]
    for _ in range(100):
        scan(t,math.pi/4)
        t.update_camera([])
    assert len(t.tracks)==1


def test_out_of_view_track_still_expires_when_scan_updates_stop():
    t=ConeTracker(yaw_offset_deg=0.0,visibility_age=True)
    t.tracks=[Track(0,1.0,1.0,0)]
    for _ in range(t.cam_max_age+1):
        t.update_camera([])
    assert t.tracks==[]


def test_visible_unconfirmed_track_still_expires_with_live_lidar():
    t=ConeTracker(yaw_offset_deg=0.0,visibility_age=True)
    t.tracks=[Track(0,1.0,0.0,0)]
    for _ in range(t.cam_max_age+1):
        scan(t,0.0,1.0)
        t.update_camera([])
    assert t.tracks==[]


def test_out_of_view_track_still_expires_when_lidar_loses_it():
    t=ConeTracker(yaw_offset_deg=0.0,visibility_age=True)
    t.tracks=[Track(0,1.0,1.0,0)]
    for _ in range(t.max_missed+1):
        t.update_scan(-math.pi,0.01,0.02,12.0,[float('inf')]*10)
        t.update_camera([])
    assert t.tracks==[]


def test_previously_supported_out_of_view_track_expires_after_scan_freeze():
    t=ConeTracker(yaw_offset_deg=0.0,visibility_age=True)
    t.tracks=[Track(0,1.0,1.0,0)]
    scan(t,math.pi/4)
    t.update_camera([])
    for _ in range(t.cam_max_age+1):
        t.update_camera([])
    assert t.tracks==[]


def test_default_tracker_keeps_legacy_front_only_and_age_limit():
    t=ConeTracker(yaw_offset_deg=0.0)
    t.tracks=[Track(0,-0.1,0.5,0)]
    assert t.update_camera([])==[]
    t.tracks=[Track(0,1.0,1.0,1)]
    for _ in range(t.cam_max_age+1):
        scan(t,math.pi/4)
        t.update_camera([])
    assert t.tracks==[]
