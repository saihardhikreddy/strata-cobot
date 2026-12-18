"""The dashboard's web handler, served for real but with ROS and the robots stubbed out."""
import http.client
import json
import os
import sys
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest import mock

import pytest

for name in ("rclpy", "rclpy.node", "rclpy.executors", "rclpy.signals", "rclpy.qos", "cv_bridge",
             "nav_msgs", "nav_msgs.msg", "sensor_msgs", "sensor_msgs.msg", "std_msgs", "std_msgs.msg"):
    sys.modules.setdefault(name, mock.MagicMock())
sys.modules["rclpy.node"].Node = type("Node", (), {})
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "dashboard"))

import app  # noqa: E402


@pytest.fixture
def server():
    runner = mock.Mock()
    runner.start.return_value = (True, "started")
    runner.snapshot.return_value = {"mode": "lap", "phase": "running"}
    srv = ThreadingHTTPServer(("127.0.0.1", 0), app.make_handler(mock.Mock(), runner))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield srv, runner
    srv.shutdown()


def request(srv, method, path, body=None, headers=None):
    conn = http.client.HTTPConnection("127.0.0.1", srv.server_address[1], timeout=5)
    if headers is None:
        headers = {"Content-Type": "application/json"} if method == "POST" else {}
    conn.request(method, path, body=body, headers=headers)
    res = conn.getresponse()
    return res.status, res.read()


def test_run_accepts_a_known_mission(server):
    srv, runner = server
    status, body = request(srv, "POST", "/api/run", json.dumps({"mode": "lap"}))
    assert status == 200 and json.loads(body)["ok"]
    runner.start.assert_called_once_with("lap", False)


@pytest.mark.parametrize("body", [b"{not json", b"[1, 2]", b'"lap"'])
def test_bad_json_gets_a_400_not_a_dropped_connection(server, body):
    srv, runner = server
    status, reply = request(srv, "POST", "/api/run", body)
    assert status == 400 and json.loads(reply)["ok"] is False
    runner.start.assert_not_called()


@pytest.mark.parametrize("length, status", [("-1", 400), ("abc", 400), (str(app.MAX_BODY + 1), 413)])
def test_a_bad_content_length_is_answered_not_left_hanging(server, length, status):
    # A negative length made the server read until the client hung up, so neither side moved.
    srv, runner = server
    reply_status, reply = request(srv, "POST", "/api/run", b'{"mode": "lap"}',
                                  {"Content-Type": "application/json", "Content-Length": length})
    assert reply_status == status and json.loads(reply)["ok"] is False
    runner.start.assert_not_called()


@pytest.mark.parametrize("mode", [["lap"], {"lap": 1}, None, 3])
def test_a_mode_that_is_not_a_name_gets_a_400(server, mode):
    # A list or object can't be looked up in MISSIONS: that raised TypeError, and the request
    # got no answer at all.
    srv, runner = server
    status, reply = request(srv, "POST", "/api/run", json.dumps({"mode": mode}))
    assert status == 400 and json.loads(reply)["message"] == "unknown mission"
    runner.start.assert_not_called()


def test_obstacle_without_gazebo_reports_an_error(server):
    srv, _ = server
    with mock.patch.object(app, "drop_rock", side_effect=FileNotFoundError("gz")):
        status, reply = request(srv, "POST", "/api/obstacle", b"{}")
    assert status == 200
    assert json.loads(reply) == {"ok": False, "message": "Could not reach Gazebo: gz"}


def test_static_files_stay_inside_the_static_folder(server, tmp_path, monkeypatch):
    srv, _ = server
    static = tmp_path / "static"
    static.mkdir()
    (static / "index.html").write_text("<h1>hi</h1>")
    sibling = tmp_path / "static_old"
    sibling.mkdir()
    (sibling / "secret.txt").write_text("not for the web")
    monkeypatch.setattr(app, "STATIC", str(static))
    assert request(srv, "GET", "/")[0] == 200
    assert request(srv, "GET", "/static/index.html")[1] == b"<h1>hi</h1>"
    status, body = request(srv, "GET", "/static/../static_old/secret.txt")
    assert status == 404 and b"not for the web" not in body
    assert request(srv, "GET", "/static/" + os.path.join("..", "..", "etc", "passwd"))[0] == 404


def test_other_sites_cannot_drive_the_dashboard(server):
    srv, runner = server
    body = json.dumps({"mode": "lap"})
    # A form or text/plain fetch from any page: no preflight, so the content type is the check.
    status, _ = request(srv, "POST", "/api/run", body, {"Content-Type": "text/plain"})
    assert status == 415
    # A request that says it comes from another site.
    status, _ = request(srv, "POST", "/api/stop", "{}",
                        {"Content-Type": "application/json", "Origin": "http://evil.example"})
    assert status == 403
    runner.start.assert_not_called()
    runner.stop.assert_not_called()
    # The dashboard's own page: same origin, JSON.
    port = srv.server_address[1]
    status, _ = request(srv, "POST", "/api/run", body,
                        {"Content-Type": "application/json; charset=utf-8", "Origin": f"http://127.0.0.1:{port}"})
    assert status == 200
    runner.start.assert_called_once_with("lap", False)


def test_a_rebound_domain_name_is_refused(server):
    # DNS rebinding: evil.example resolves to 127.0.0.1, so the page's requests reach the
    # dashboard as same-origin ones. Only the Host header gives them away.
    srv, runner = server
    port = srv.server_address[1]
    status, _ = request(srv, "POST", "/api/run", json.dumps({"mode": "lap"}),
                        {"Content-Type": "application/json", "Host": f"evil.example:{port}",
                         "Origin": f"http://evil.example:{port}"})
    assert status == 403
    runner.start.assert_not_called()
    for path in ("/", "/events", "/camera.mjpg", "/map.png"):
        status, _ = request(srv, "GET", path, headers={"Host": f"evil.example:{port}"})
        assert status == 403, path
    # The names the dashboard is opened by still work.
    for host in (f"localhost:{port}", f"127.0.0.1:{port}", f"[::1]:{port}", "localhost"):
        status, _ = request(srv, "GET", "/no-such-page", headers={"Host": host})
        assert status == 404, host


def test_labels_stay_on_the_picture_and_apart():
    tw, th, base = 80, 16, 6
    # Room above the box: the label sits just above it.
    assert app.label_y([], 100, tw, th, base, box_top=200, box_bottom=300) == 190
    # A face at the very top: the label used to be drawn above y = 0, off the picture. It goes below.
    y = app.label_y([], 100, tw, th, base, box_top=5, box_bottom=120)
    assert y - th - 4 >= 0 and y - th - 4 > 120
    # A second face in the same place moves its label clear of the first one.
    placed = [(96, y - th - 4, 100 + tw + 4, y + base + 2)]
    y2 = app.label_y(placed, 100, tw, th, base, box_top=5, box_bottom=120)
    assert y2 - th - 4 > y + base + 2
