"""地圖路徑與局部追蹤的顯示狀態（2026-12-01）：不需要 ROS 在跑，直接用節點本身的方法。"""

import json
import threading
import time
import types

import pytest

from smartnav_hmi.core.state import HmiState

node_mod = pytest.importorskip("smartnav_hmi.hmi_server_node")
Node = node_mod.HmiServerNode


def make():
    n = object.__new__(Node)
    n.state = HmiState()
    n._nav2_goal_active = False
    n._local_track_sub = None
    n._local_track_at = 0.0
    return n


def path(*pts):
    P = types.SimpleNamespace
    return P(poses=[P(pose=P(position=P(x=x, y=y))) for x, y in pts])


def status(*codes):
    return types.SimpleNamespace(status_list=[types.SimpleNamespace(status=c) for c in codes])


def sources(n):
    return sorted(p["source"] for p in n.state.snapshot()["nav_paths"])


def test_two_sources_kept_separately():
    n = make()
    n._nav2_status_cb(status(2))
    n._nav_path_cb(path((0, 0), (1, 0)), "taught")
    n._nav2_plan_cb(path((0, 0), (0, 1)))
    assert sources(n) == ["nav2", "taught"]


def test_same_length_different_route_is_pushed():
    n = make()
    n._nav_path_cb(path((0, 0), (1, 0)), "taught")
    v = n.state.version
    n._nav_path_cb(path((0, 0), (0, 1)), "taught")
    assert n.state.version == v + 1
    n._nav_path_cb(path((0, 0), (0, 1)), "taught")      # 一模一樣：不推
    assert n.state.version == v + 1


def test_long_replan_after_sampling_is_pushed():
    n = make()
    n._nav_path_cb(path(*[(i * 0.1, 0.0) for i in range(300)]), "taught")
    v = n.state.version
    n._nav_path_cb(path(*[(i * 0.1, 0.5) for i in range(310)]), "taught")
    assert n.state.version > v


def test_empty_path_clears():
    n = make()
    n._nav_path_cb(path((0, 0), (1, 0)), "taught")
    n._nav_path_cb(path(), "taught")
    assert sources(n) == []
    v = n.state.version
    n._nav_path_cb(path(), "taught")
    assert n.state.version == v


def test_plan_candidates_ignored_and_nav2_cleared_at_end():
    n = make()
    n._nav2_plan_cb(path((0, 0), (1, 0)))               # path_teach 的規劃候選
    assert sources(n) == []
    for running in (1, 2, 3):
        n._nav2_status_cb(status(4, running))
        n._nav2_plan_cb(path((0, 0), (1, 0)))
        assert sources(n) == ["nav2"]
        n._nav2_status_cb(status(4, 6))
        assert sources(n) == []


def test_local_track_set_clear_and_bad_json():
    n = make()
    t = {"lookahead": [0, 0], "target": [0, 0.1], "offset": 0.1, "arc": [[0, 0]], "state": "avoiding"}
    n._local_track_cb(types.SimpleNamespace(data=json.dumps(t)))
    assert n.state.snapshot()["local_track"] == t
    for bad in ("{", "3"):
        n._local_track_cb(types.SimpleNamespace(data=bad))
        assert n.state.snapshot()["local_track"] == t
    n._local_track_cb(types.SimpleNamespace(data=""))
    assert n.state.snapshot()["local_track"] is None


def test_client_tick_subscribes_on_demand_and_expires():
    n = make()
    n.get_logger = lambda: types.SimpleNamespace(info=lambda *_: None)
    n._client_lock, n._ws_clients, n._last_http_at = threading.Lock(), 1, 0.0
    n._clients_seen, n.client_idle_ttl, n._odom_sub = False, 5.0, None
    n._sensor_qos = n._cb = None
    n.pose_tracker = types.SimpleNamespace(odom_speed_cb=None)
    n.video = types.SimpleNamespace(wants_stream=lambda: False, acquire=lambda: None, release=lambda: None)
    live = set()
    n.create_subscription = lambda _t, topic, *_a, **_k: live.add(topic) or topic
    n.destroy_subscription = live.discard
    n._client_tick()
    assert "local_track" in live
    n._local_track_cb(types.SimpleNamespace(data='{"offset": 0}'))
    n._client_tick()
    assert n.state.snapshot()["local_track"] is not None
    n._local_track_at = time.monotonic() - Node.LOCAL_TRACK_TTL - 0.1
    n._client_tick()
    assert n.state.snapshot()["local_track"] is None
    n._ws_clients = 0
    n._last_http_at = time.monotonic() - 99
    n._client_tick()
    assert "local_track" not in live
