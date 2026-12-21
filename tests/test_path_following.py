"""Unit tests for the path follower's geometry, without a ROS 2 install."""
import math
import sys
from pathlib import Path
from unittest import mock

import numpy as np
import pytest

for name in ("rclpy", "rclpy.node", "rclpy.executors", "rclpy.qos", "rclpy.time", "geometry_msgs",
             "geometry_msgs.msg", "nav_msgs", "nav_msgs.msg", "sensor_msgs", "sensor_msgs.msg", "tf2_ros"):
    sys.modules.setdefault(name, mock.MagicMock())
sys.modules["rclpy.node"].Node = type("Node", (), {})
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "strata_cobot" / "scripts"))

import path_following as pf  # noqa: E402


def follower(**state):
    nav = object.__new__(pf.ebot_nav)  # skip Node.__init__: these methods need no ROS
    nav.scan_points = None
    nav.pose = None
    nav.__dict__.update(state)
    return nav


def test_densify_keeps_the_ends_and_spaces_points_evenly():
    dense = follower().densify([(0.0, 0.0), (1.0, 0.0), (1.0, 0.5)], step=0.1)
    assert dense[0] == (0.0, 0.0) and dense[-1] == pytest.approx((1.0, 0.5))
    gaps = np.hypot(*np.diff(np.array(dense), axis=0).T)
    assert gaps.max() <= 0.1 + 1e-9 and gaps.min() > 0.09


def test_densify_skips_repeated_waypoints():
    dense = follower().densify([(0.0, 0.0), (0.0, 0.0), (0.2, 0.0), (0.2, 0.0)], step=0.1)
    assert np.allclose(dense, [(0.0, 0.0), (0.1, 0.0), (0.2, 0.0)])
    assert follower().densify([(1.0, 2.0), (1.0, 2.0)]) == [(1.0, 2.0)]


def test_front_clearance_only_counts_returns_in_the_corridor():
    nav = follower(scan_points=np.array([[1.2, 0.0], [0.5, 0.9], [-0.3, 0.0]]))  # ahead, beside, behind
    assert nav.front_clearance(0.0) == pytest.approx(1.2)
    assert follower().front_clearance(0.0) == math.inf


def test_scan_points_are_turned_into_the_map_frame():
    nav = follower(scan_points=np.array([[1.0, 0.0]]), pose=(2.0, 3.0, math.pi / 2))
    assert nav.scan_in_map() == pytest.approx(np.array([[2.0, 4.0]]))


def test_path_blocked_by_a_return_on_the_path_ahead_only():
    plan = np.array(follower().densify([(0.0, 0.0), (3.0, 0.0)]))
    on_path = follower(plan=plan, progress_idx=0, pose=(0.0, 0.0, 0.0), scan_points=np.array([[1.0, 0.1]]))
    off_path = follower(plan=plan, progress_idx=0, pose=(0.0, 0.0, 0.0), scan_points=np.array([[1.0, 0.6]]))
    too_far = follower(plan=plan, progress_idx=0, pose=(0.0, 0.0, 0.0), scan_points=np.array([[2.5, 0.0]]))
    assert on_path.path_blocked()
    assert not off_path.path_blocked()
    assert not too_far.path_blocked()  # beyond blocked_ahead_m along the path


@pytest.mark.parametrize("leg", [0.03, 0.09])
def test_path_blocked_looks_the_same_distance_ahead_whatever_the_point_spacing(leg):
    # A planner path of many short legs: densify keeps each leg as one step, so the points are
    # `leg` apart. Looking a fixed number of points ahead covered 1.0 m (3 cm legs) or 2.9 m (9 cm).
    legs = [(k * leg, 0.0) for k in range(int(4.0 / leg) + 1)]
    plan = np.array(follower().densify(legs))
    for x, expected in [(1.4, True), (1.9, False)]:
        nav = follower(plan=plan, progress_idx=0, pose=(0.0, 0.0, 0.0), scan_points=np.array([[x, 0.0]]))
        assert nav.path_blocked() is expected, (leg, x)


class _Twist:
    def __init__(self):
        self.linear = mock.Mock(x=0.0)
        self.angular = mock.Mock(z=0.0)


def drive(points, final_yaw, pose, cycles=3000, dt=0.05):
    """Run navigate() against an ideal unicycle base until the follower goes idle."""
    sent = []
    nav = follower(pose=pose, plan=np.array(follower().densify(points)), progress_idx=0,
                   phase='drive', final_yaw=final_yaw, blocked_count=0, paths_done=0)
    nav.get_logger = mock.Mock()
    nav.cmd_pub = mock.Mock(publish=sent.append)
    with mock.patch.object(pf, "Twist", _Twist):
        for _ in range(cycles):
            if nav.phase == 'idle':
                break
            sent.clear()
            nav.navigate()
            v = sent[-1].linear.x if sent else 0.0
            w = sent[-1].angular.z if sent else 0.0
            x, y, yaw = nav.pose
            nav.pose = (x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, pf.wrap_angle(yaw + w * dt))
    return nav


@pytest.mark.parametrize("final_yaw", [0.0, math.pi / 2, -2.5])
def test_follower_reaches_the_end_and_turns_to_the_final_heading(final_yaw):
    nav = drive([(0.0, 0.0), (2.0, 0.0), (2.0, 1.5)], final_yaw, pose=(0.0, 0.0, 0.0))
    x, y, yaw = nav.pose
    assert nav.phase == 'idle' and nav.paths_done == 1
    assert math.hypot(x - 2.0, y - 1.5) < 0.12
    assert abs(pf.wrap_angle(yaw - final_yaw)) < pf.final_yaw_tol


def test_follower_turns_on_the_spot_before_driving_off_backwards():
    nav = follower(pose=(0.0, 0.0, math.pi), plan=np.array(follower().densify([(0.0, 0.0), (2.0, 0.0)])),
                   progress_idx=0, phase='drive', final_yaw=0.0, blocked_count=0, paths_done=0)
    sent = []
    nav.get_logger = mock.Mock()
    nav.cmd_pub = mock.Mock(publish=sent.append)
    with mock.patch.object(pf, "Twist", _Twist):
        nav.navigate()
    assert sent[-1].linear.x == 0.0 and abs(sent[-1].angular.z) == pf.max_angular_rps


def _scan(ranges, angle_min=-math.pi / 2, increment=math.pi / 2, range_min=0.1, range_max=8.0):
    return mock.Mock(ranges=ranges, angle_min=angle_min, angle_increment=increment,
                     range_min=range_min, range_max=range_max, header=mock.Mock(frame_id="laser"))


def test_scan_drops_bad_returns_and_applies_the_lidar_mount():
    # Lidar 0.2 m ahead of the body centre, mounted straight. Rays at -90, 0, +90 and 180 deg.
    nav = follower(laser_offset=(0.2, 0.0, 0.0))
    nav.scancb(_scan([1.0, float("inf"), 0.05, 9.0]))
    # Only the -90 deg return is valid: inf, below range_min and beyond range_max are dropped.
    assert nav.scan_points == pytest.approx(np.array([[0.2, -1.0]]))


def test_scan_waits_for_the_lidar_mount_from_tf():
    nav = follower(laser_offset=None)
    nav.lookup_laser_offset = mock.Mock(return_value=None)
    nav.scancb(_scan([1.0, 1.0, 1.0]))
    assert nav.scan_points is None  # no points until /tf_static says where the lidar is
    nav.lookup_laser_offset.return_value = (0.0, 0.0, math.pi)  # mounted backwards
    nav.scancb(_scan([1.0], angle_min=0.0))
    assert nav.scan_points == pytest.approx(np.array([[-1.0, 0.0]]))


def _path(points, yaw, sec=1):
    poses = [mock.Mock(pose=mock.Mock(position=mock.Mock(x=x, y=y),
                                      orientation=mock.Mock(x=0.0, y=0.0, z=0.0, w=1.0)))
             for x, y in points]
    poses[-1].pose.orientation = mock.Mock(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return mock.Mock(poses=poses, header=mock.Mock(stamp=mock.Mock(sec=sec, nanosec=0)))


def test_new_path_starts_a_drive_with_its_final_heading():
    nav = follower(last_stamp=None, paths_done=0, phase='idle', progress_idx=7, blocked_count=2)
    nav.get_logger = mock.Mock()
    nav.pathcb(_path([(0.0, 0.0), (1.0, 0.0)], yaw=2.0))
    assert nav.phase == 'drive' and nav.progress_idx == 0 and nav.blocked_count == 0
    assert nav.final_yaw == pytest.approx(2.0)
    assert nav.plan[0] == pytest.approx([0.0, 0.0]) and nav.plan[-1] == pytest.approx([1.0, 0.0])


def test_repeated_or_one_pose_paths_are_ignored():
    nav = follower(last_stamp=None, paths_done=0, phase='idle', progress_idx=0, blocked_count=0)
    nav.get_logger = mock.Mock()
    nav.pathcb(_path([(0.0, 0.0), (1.0, 0.0)], yaw=0.0, sec=5))
    nav.phase, nav.progress_idx = 'idle', 12  # path driven to the end
    nav.pathcb(_path([(0.0, 0.0), (1.0, 0.0)], yaw=0.0, sec=5))  # latched copy, same stamp
    assert nav.phase == 'idle' and nav.progress_idx == 12
    nav.pathcb(_path([(3.0, 3.0)], yaw=0.0, sec=6))  # nothing to follow
    assert nav.phase == 'idle'


class _Msg:
    """Plain stand-in for PoseArray/Pose, so the test can read back what was published."""
    def __init__(self):
        self.header = mock.Mock()
        self.poses = []
        self.position = mock.Mock()
        self.orientation = mock.Mock()


def test_report_obstacle_sends_only_nearby_returns_in_the_map_frame(monkeypatch):
    monkeypatch.setattr(pf, "PoseArray", _Msg)
    monkeypatch.setattr(pf, "Pose", _Msg)
    clock = mock.Mock()
    clock.now.return_value.nanoseconds = 42
    # Base at (1, 2) facing +y. Returns 1 m ahead and 1 m to the left (base frame), plus one
    # far beyond report_radius_m that the planner must not be sent.
    nav = follower(pose=(1.0, 2.0, math.pi / 2),
                   scan_points=np.array([[1.0, 0.0], [0.0, 1.0], [pf.report_radius_m + 1.0, 0.0]]),
                   obstacle_pub=mock.Mock(), get_clock=lambda: clock)
    nav.report_obstacle()
    msg = nav.obstacle_pub.publish.call_args.args[0]
    assert msg.header.frame_id == "map"
    sent = sorted((round(p.position.x, 6), round(p.position.y, 6)) for p in msg.poses)
    assert sent == [(0.0, 2.0), (1.0, 3.0)]
    assert all(p.orientation.w == 1.0 for p in msg.poses)
    assert nav.last_report == 42


def test_blocked_follower_waits_and_reminds_the_planner_every_two_seconds():
    clock = mock.Mock()
    nav = follower(pose=(0.0, 0.0, 0.0), plan=np.array([[0.0, 0.0], [1.0, 0.0]]),
                   phase='blocked', last_report=0, cmd_pub=mock.Mock(), get_clock=lambda: clock)
    nav.report_obstacle = mock.Mock()
    clock.now.return_value.nanoseconds = 1.5e9
    nav.navigate()
    nav.report_obstacle.assert_not_called()
    clock.now.return_value.nanoseconds = 2.5e9
    nav.navigate()
    nav.report_obstacle.assert_called_once()
    assert nav.phase == 'blocked'
    assert nav.cmd_pub.publish.call_count == 2  # a stop each cycle, never a drive command
