"""The full-mission launch file and the README's steps must match the dashboard's sequence.

ROS 2 is stubbed out, so this checks what is started and in which order, not a real launch.
"""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import pytest

ROOT = Path(__file__).resolve().parents[1]

for name in ("rclpy", "rclpy.node", "rclpy.executors", "rclpy.signals", "rclpy.qos", "cv_bridge",
             "nav_msgs", "nav_msgs.msg", "sensor_msgs", "sensor_msgs.msg", "std_msgs", "std_msgs.msg"):
    sys.modules.setdefault(name, mock.MagicMock())
if not isinstance(sys.modules["rclpy.node"].Node, type):
    sys.modules["rclpy.node"].Node = type("Node", (), {})
sys.path.insert(0, str(ROOT / "dashboard"))

import app  # noqa: E402


def recorder(kind):
    """A stand-in for a launch class that only remembers what it was given."""
    return lambda *args, **kwargs: SimpleNamespace(kind=kind, args=args, **kwargs)


@pytest.fixture
def launch_file(monkeypatch):
    stubs = {"launch": ["LaunchDescription"],
             "launch.actions": ["DeclareLaunchArgument", "ExecuteProcess", "LogInfo", "OpaqueFunction",
                                "RegisterEventHandler", "Shutdown"],
             "launch.event_handlers": ["OnProcessExit", "OnProcessIO", "OnShutdown"],
             "launch.substitutions": ["LaunchConfiguration"],
             "launch_ros": [], "launch_ros.actions": ["Node"]}
    for module, names in stubs.items():
        monkeypatch.setitem(sys.modules, module, SimpleNamespace(**{n: recorder(n) for n in names}))
    path = ROOT / "src/strata_cobot/launch/full_mission.launch.py"
    spec = importlib.util.spec_from_file_location("full_mission_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def output(text, stderr=False):
    return SimpleNamespace(text=text, from_stderr=stderr)


def started(actions):
    return [a for a in actions or [] if a.kind in ("ExecuteProcess", "Node")]


def handler_for(entities, process):
    """What the launch file does with this process's output."""
    found = [e.args[0] for e in entities if e.kind == "RegisterEventHandler"
             and e.args[0].kind == "OnProcessIO" and e.args[0].target_action is process]
    assert len(found) == 1
    return found[0].on_stdout


def test_the_launch_file_follows_the_dashboards_sequence(launch_file):
    mission = app.MISSIONS["mission"]
    entities = launch_file.generate_launch_description().args[0]

    [world] = started(entities)                                  # nothing else starts at once
    assert world.cmd[:4] == ["ros2", "launch", "eyantra_kepler_colony", mission["launch"]]
    assert world.cmd[4][0] == "gui:=" and world.cmd[5] == "rviz:=false"

    on_world = handler_for(entities, world)
    assert on_world(output(b"still loading\n")) is None
    [arm] = started(on_world(output(app.WORLD_READY.encode() + b"\n")))
    assert arm.cmd == ["ros2", "launch", "ur_description", "spawn_ur7e.launch.py"]

    on_arm = handler_for(entities, arm)
    assert on_arm(output(app.WORLD_READY.encode() + b"\n")) is None
    nodes = started(on_arm(output(app.ARM_READY.encode() + b"\n")))
    assert [n.executable for n in nodes] == [n[0] if isinstance(n, list) else n for n in mission["nodes"]]
    assert mission["nodes"][0][1:] == ["--ros-args", "-p", "handoff:=true"]
    assert nodes[0].parameters == [{"handoff": True}]

    [done] = handler_for(entities, nodes[0])(output(mission["done"].encode() + b"\n"))
    assert "Mission complete" in done.msg


def test_a_readiness_line_split_across_chunks_is_seen_once(launch_file):
    on_output = launch_file.when_printed("world", "world ready", ["arm"]).args[0].on_stdout
    assert on_output(output(b"[launch.user] wor")) is None
    assert on_output(output(b"ld ready\n", stderr=True)) is None   # the other stream: not the same line
    assert on_output(output(b"ld ready\n")) == ["arm"]
    assert on_output(output(b"world ready\n")) is None


def test_shutdown_stops_only_the_gazebo_below_this_world(launch_file, monkeypatch):
    table = ("  10     1 ros2 launch eyantra_kepler_colony\n  11    10 ruby gz sim -s\n"
             "  12    11 gz sim server\n  13    10 other\n  20     1 gz sim server\n")
    killed = []
    monkeypatch.setattr(launch_file.subprocess, "run", lambda *a, **k: SimpleNamespace(stdout=table))
    monkeypatch.setattr(launch_file.os, "kill", lambda pid, sig: killed.append((pid, sig)))
    world = SimpleNamespace(process_details=None)
    on_shutdown = launch_file.stop_gazebo(world).args[0].on_shutdown
    on_shutdown(None, None)                                      # the world never started
    assert killed == []
    world.process_details = {"pid": 10}
    on_shutdown(None, None)
    assert killed == [(12, launch_file.signal.SIGINT)]           # not 20: someone else's simulation


def test_setup_installs_the_launch_file_and_the_readme_gives_the_same_steps():
    assert "launch/full_mission.launch.py" in (ROOT / "src/strata_cobot/setup.py").read_text()
    readme = (ROOT / "README.md").read_text()
    assert "ros2 launch strata_cobot full_mission.launch.py" in readme
    mission = app.MISSIONS["mission"]
    steps = [f"ros2 launch eyantra_kepler_colony {mission['launch']} gui:=false rviz:=false", app.WORLD_READY,
             "ros2 launch ur_description spawn_ur7e.launch.py", app.ARM_READY]
    steps += ["ros2 run strata_cobot " + (" ".join(n) if isinstance(n, list) else n) for n in mission["nodes"]]
    by_hand = readme[readme.index("five terminals"):]
    positions = [by_hand.index(s) for s in steps]
    assert positions == sorted(positions)
