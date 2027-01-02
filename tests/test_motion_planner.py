"""Unit tests for the arm's motion planner (IK, validity checks, routes) and for what the two
arm nodes do when it finds no route, on an arm with a UR's proportions and without ROS 2."""
import math
import sys
from pathlib import Path
from unittest import mock

import numpy as np
import pytest

for name in ("rclpy", "rclpy.node", "rclpy.executors", "rclpy.qos", "rclpy.time", "control_msgs",
             "control_msgs.msg", "controller_manager_msgs", "controller_manager_msgs.srv",
             "geometry_msgs", "geometry_msgs.msg", "nav_msgs", "nav_msgs.msg", "sensor_msgs",
             "sensor_msgs.msg", "std_msgs", "std_msgs.msg", "std_srvs", "std_srvs.srv", "tf2_ros",
             "cv_bridge"):
    sys.modules.setdefault(name, mock.MagicMock())
sys.modules["rclpy.node"].Node = type("Node", (), {})
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "strata_cobot" / "scripts"))

import arm_manipulation as am  # noqa: E402
import package_handoff as ph  # noqa: E402

# (link, joint origin xyz, rpy). Every joint turns about its own z. The planner needs an arm that
# can point its tool down away from singularities, which the arm in test_arm_kinematics.py can't.
PI = math.pi
JOINTS = [("shoulder_link", "0 0 0.1625", f"0 0 {PI}"),
          ("upper_arm_link", "0 0 0", f"{PI / 2} 0 0"),
          ("forearm_link", "-0.425 0 0", "0 0 0"),
          ("wrist_1_link", "-0.3922 0 0.1333", "0 0 0"),
          ("wrist_2_link", "0 -0.0997 0", f"{PI / 2} 0 0"),
          ("wrist_3_link", "0 0.0996 0", f"{PI / 2} {PI} {PI}")]
HOME = np.array([0.0, -PI / 2, PI / 2, -PI / 2, -PI / 2, 0.0])       # tool straight down, tcp in front
GOAL = (0.35, -0.35, 0.30)


def urdf():
    parts, parent = ['<robot name="t"><link name="base_link"/><link name="tcp"/>'], "base_link"
    for joint, (link, xyz, rpy) in zip(am.joint_names, JOINTS):
        limit = PI if joint == "elbow_joint" else 2 * PI
        tool = ('<collision><origin xyz="0 0 0.05"/><geometry><cylinder radius="0.04" length="0.1"/>'
                '</geometry></collision>') if link == "wrist_3_link" else ""
        parts.append(f'<link name="{link}">{tool}</link><joint name="{joint}" type="revolute">'
                     f'<parent link="{parent}"/><child link="{link}"/><origin xyz="{xyz}" rpy="{rpy}"/>'
                     f'<axis xyz="0 0 1"/><limit lower="{-limit}" upper="{limit}"/></joint>')
        parent = link
    parts.append(f'<joint name="tool" type="fixed"><parent link="{parent}"/><child link="tcp"/>'
                 '<origin xyz="0 0 0.1"/></joint></robot>')
    return "".join(parts)


@pytest.fixture
def planner():
    model = am.ArmModel(urdf())
    set_boxes(model, ((5.0, 5.0, 5.0), (6.0, 6.0, 6.0)))             # nothing in reach
    return am.MotionPlanner(model, mock.Mock())


def set_boxes(model, *boxes):
    model.box_lo = np.array([b[0] for b in boxes])
    model.box_hi = np.array([b[1] for b in boxes])


def tcp_xyz(planner, q):
    return planner.model.tcp(q)[:3, 3]


def box_between(planner, q_goal, half=0.03):
    """A small box on the tcp's way along the direct sweep from HOME to q_goal."""
    mid = tcp_xyz(planner, (HOME + q_goal) / 2)
    return mid - half, mid + half


##################### IK #######################

def test_converge_puts_the_tcp_on_the_target_with_the_tool_down(planner):
    q = planner.converge(np.array(GOAL), HOME)
    assert tcp_xyz(planner, q) == pytest.approx(GOAL, abs=1e-4)
    assert planner.model.tcp(q)[:3, 2] == pytest.approx([0, 0, -1], abs=1e-3)


def test_converge_gives_up_out_of_reach_and_leaves_the_seed_alone(planner):
    seed = HOME.copy()
    assert planner.converge(np.array([2.0, 0.0, 0.3]), seed) is None
    assert np.array_equal(seed, HOME)


def test_solve_from_restarts_when_the_first_solution_fails_a_check(planner, monkeypatch):
    starts, answers = [], iter([False, True])
    monkeypatch.setattr(planner, "converge", lambda target, q: starts.append(q) or q)
    monkeypatch.setattr(planner, "valid", lambda q: next(answers))
    q = planner.solve_from(np.array(GOAL), HOME)
    assert np.array_equal(starts[0], HOME) and not np.array_equal(starts[1], HOME)
    assert q is starts[1]


def test_solve_from_never_returns_an_invalid_solution(planner, monkeypatch):
    monkeypatch.setattr(planner, "valid", lambda q: False)
    assert planner.solve_from(np.array(GOAL), HOME) is None


def test_solve_ik_remembers_solutions_and_seeds_from_the_nearest(planner, monkeypatch):
    q = planner.solve_ik(GOAL, HOME)
    assert planner.valid(q)
    assert len(planner.library) == 1 and planner.library[0][1] is q
    far = [(np.array([x, 0.0, 0.0]), np.full(6, x)) for x in (7.0, 8.0, 9.0)]
    planner.library = far + planner.library
    seeds = []
    monkeypatch.setattr(planner, "solve_from", lambda target, seed: seeds.append(seed))
    assert planner.solve_ik(GOAL, HOME) is None
    # The seed given, then the three nearest solved configurations, nearest first; not the fourth.
    assert [s[0] for s in seeds] == [HOME[0], q[0], 7.0, 8.0]
    assert len(planner.library) == 4                                # a failure is not remembered


##################### CHECKS #######################

def test_valid_accepts_the_home_pose(planner):
    assert planner.valid(HOME)


@pytest.mark.parametrize("joint, value", [
    (0, 2 * PI - 0.2),          # inside the hard limit, but within limit_margin_rad of it
    (2, 0.2),                   # elbow nearly straight
    (4, -0.2),                  # wrist singular branch
    (3, -PI / 2 + 0.03),        # tool 1.7 degrees off vertical
])
def test_valid_rejects_a_bad_joint(planner, joint, value):
    q = HOME.copy()
    q[joint] = value
    assert not planner.valid(q)


def test_valid_rejects_low_links_and_singularities(planner, monkeypatch):
    with monkeypatch.context() as m:
        m.setattr(planner.model, "link_heights", lambda q, poses=None: np.array([0.4, -0.01, 0.4, 0.4]))
        assert not planner.valid(HOME)
    monkeypatch.setattr(planner.model, "sigma_min", lambda q: am.min_sigma * 0.99)
    assert not planner.valid(HOME)


@pytest.mark.parametrize("gap, ok", [(0.028, False), (0.032, True)])
def test_valid_keeps_the_target_clearance(planner, gap, ok):
    x, y, z = tcp_xyz(planner, HOME)
    set_boxes(planner.model, ((x - 0.2, y - 0.2, z - 0.5), (x + 0.2, y + 0.2, z - gap)))
    assert planner.valid(HOME) is ok


def test_a_carried_ore_counts_towards_the_clearance(planner):
    x, y, z = tcp_xyz(planner, HOME)
    set_boxes(planner.model, ((x - 0.2, y - 0.2, z - 0.5), (x + 0.2, y + 0.2, z - am.ore_height)))
    assert planner.valid(HOME)
    planner.model.carrying = True
    assert not planner.valid(HOME)


def test_path_ok_sees_an_obstacle_between_two_clear_ends(planner):
    q = planner.solve_ik(GOAL, HOME)
    assert planner.path_ok(HOME, q)
    set_boxes(planner.model, box_between(planner, q))
    assert planner.valid(HOME) and planner.valid(q)
    assert not planner.path_ok(HOME, q)


def test_path_ok_allows_a_near_singular_start_only(planner, monkeypatch):
    qb = HOME + np.array([1.0, 0, 0, 0, 0, 0])
    for last_bad, ok in ((0.08, True), (0.5, False)):
        monkeypatch.setattr(planner.model, "sigma_min", lambda q, b=last_bad: 0.0 if q[0] < b else 1.0)
        assert planner.path_ok(HOME, qb) is ok


##################### ROUTES #######################

def assert_checked(planner, route, goal):
    """Every leg clears the obstacles when re-checked here, and only the last one is final."""
    assert [final for _, final in route] == [False] * (len(route) - 1) + [True]
    qa = HOME
    for q, _ in route:
        assert min(planner.model.clearance(qa + (q - qa) * s)
                   for s in np.linspace(0, 1, 60)) >= am.path_clearance_m - 1e-3
        qa = q
    assert tcp_xyz(planner, qa) == pytest.approx(goal, abs=1e-4)


def test_plan_to_goes_direct_when_the_way_is_clear(planner):
    route = planner.plan_to(HOME, tcp_xyz(planner, HOME), GOAL)
    assert len(route) == 1
    assert_checked(planner, route, GOAL)


def test_plan_to_goes_over_an_obstacle(planner):
    start = tcp_xyz(planner, HOME)
    lo, hi = box_between(planner, planner.solve_ik(GOAL, HOME))
    set_boxes(planner.model, (lo, hi))
    route = planner.plan_to(HOME, start, GOAL)
    assert len(route) == 3
    assert_checked(planner, route, GOAL)
    up, over = tcp_xyz(planner, route[0][0]), tcp_xyz(planner, route[1][0])
    assert up[:2] == pytest.approx(start[:2], abs=1e-4) and over[:2] == pytest.approx(GOAL[:2], abs=1e-4)
    assert up[2] == pytest.approx(over[2], abs=1e-4) and up[2] > hi[2]


def test_plan_to_turns_the_base_alone_when_the_other_routes_fail(planner, monkeypatch):
    start = tcp_xyz(planner, HOME)
    goal = (-start[0], -start[1] + 0.05, 0.30)                      # across the base from the start
    real, turned = planner.path_ok, []

    def path_ok(qa, qb):
        # Besides the real checks, refuse a long turn of the base that also moves other joints.
        d = np.abs(qb - qa)
        if d[0] > 1.0 and np.any(d[1:] > 1e-9):
            return False
        turned.append(d[0] > 1.0)
        return real(qa, qb)

    monkeypatch.setattr(planner, "path_ok", path_ok)
    route = planner.plan_to(HOME, start, goal)
    assert len(route) == 4 and any(turned)
    assert_checked(planner, route, goal)
    up, rot = route[0][0], route[1][0]
    assert np.array_equal(up[1:], rot[1:]) and abs(rot[0] - up[0]) > 1.0


def test_plan_to_falls_back_to_a_staging_point(planner, monkeypatch):
    # Label each configuration with its tcp target, and let only moves through the second stage pass.
    monkeypatch.setattr(planner, "solve_ik", lambda p, seed: np.array(p, dtype=float))
    stage = np.array(am.staging_points[1])
    over = np.array([GOAL[0], GOAL[1], stage[2]])
    start = np.zeros(3)
    allowed = [(start, stage), (stage, over), (over, np.array(GOAL))]
    monkeypatch.setattr(planner, "path_ok", lambda a, b: any(
        np.array_equal(a, x) and np.array_equal(b, y) for x, y in allowed))
    route = planner.plan_to(start, start, GOAL)
    assert [tuple(q) for q, _ in route] == [tuple(stage), tuple(over), GOAL]
    assert [final for _, final in route] == [False, False, True]


def test_plan_to_never_returns_an_unchecked_route(planner):
    # A wall across the whole workspace: the goal behind it can be solved for but not driven to.
    q = planner.solve_ik(GOAL, HOME)
    y = tcp_xyz(planner, (HOME + q) / 2)[1]
    set_boxes(planner.model, ((-2.0, y - 0.01, -1.0), (2.0, y + 0.01, 2.0)))
    assert planner.solve_ik(GOAL, HOME) is not None
    assert planner.plan_to(HOME, tcp_xyz(planner, HOME), GOAL) is None
    assert "not moving" in planner.log.warn.call_args[0][0]


def test_plan_to_returns_none_out_of_reach(planner, monkeypatch):
    monkeypatch.setattr(am, "via_heights_m", am.via_heights_m[:1])   # one detour of each kind, for speed
    monkeypatch.setattr(am, "staging_points", am.staging_points[:1])
    assert planner.plan_to(HOME, tcp_xyz(planner, HOME), (2.0, 0.0, 0.3)) is None


##################### THE NODES, WITH NO ROUTE #######################

def node(cls, state):
    n = object.__new__(cls)                                         # skip Node.__init__: no ROS here
    n.joint_angles, n.tcp_pose, n.arm_status = HOME.copy(), np.array([0.3, -0.5, 0.2]), 0
    n.urdf, n.joint_mode, n.state, n.route, n.sorted = "", True, state, [], []
    n.current, n.ores = ("azurite_ore_1", "azurite_ore", np.array([-0.3, -0.7, -0.07])), []
    n.package = np.array([0.5, -0.2, -0.2])
    n.model, n.planner = mock.Mock(), mock.Mock(**{"plan_to.return_value": None})
    for name in ("set_magnet", "publish_joint_velocity", "refresh_target", "unlock_arm",
                 "get_logger", "get_clock", "done_pub"):
        setattr(n, name, mock.Mock())
    return n


def assert_never_moved(n):
    assert n.publish_joint_velocity.called
    assert all(not np.any(c.args[0]) for c in n.publish_joint_velocity.call_args_list)


@pytest.mark.parametrize("cls, state", [(am.ore_sorter, "plan_drop"), (ph.package_handoff, "plan_place")])
def test_no_route_with_a_load_holds_it_and_reports(cls, state):
    n = node(cls, state)
    n.step()
    n.get_logger().error.assert_called_once()
    n.arm_status = 21                       # a protective stop must not start the lift of 'recover'
    n.step()
    n.unlock_arm.assert_called_once()
    n.arm_status = 0
    for _ in range(3):
        n.step()
    assert n.state == "hold"
    n.set_magnet.assert_not_called()        # still gripping the load
    n.done_pub.publish.assert_not_called()  # the eBot is not told to leave
    assert n.sorted == []
    assert_never_moved(n)


@pytest.mark.parametrize("cls, after", [(am.ore_sorter, "next"), (ph.package_handoff, "done")])
def test_no_route_to_a_pick_gives_it_up_without_moving(cls, after):
    n = node(cls, "plan_pick")
    n.step()
    assert n.state == after
    n.done_pub.publish.assert_not_called()
    assert_never_moved(n)
