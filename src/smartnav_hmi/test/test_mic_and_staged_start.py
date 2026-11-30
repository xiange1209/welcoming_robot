"""收音靈敏度的快捷鈕、分階段啟動。★ 2026-11-30"""

import json
import threading
import types

import pytest

from smartnav_hmi.modules.system_control import manager as mm
from smartnav_hmi.modules.system_control.manager import SystemControlManager as Mgr
from smartnav_hmi.modules.system_control.mic_sensitivity import LEVELS, MicSensitivity
from smartnav_hmi.modules.system_control.supervisor import LaunchSupervisor


def make_mic(tmp_path):
    sent = []
    node = types.SimpleNamespace(create_publisher=lambda *a: types.SimpleNamespace(publish=lambda m: sent.append(m.data)),
                                 get_logger=lambda: types.SimpleNamespace(info=lambda t: None))
    return MicSensitivity(node, tmp_path / "voice_sensitivity.json"), sent


def test_levels_match_the_audio_presets():
    near = pytest.importorskip("smartnav_audio.near_voice")
    assert list(LEVELS) == list(near.PRESETS)
    assert [v[0] for v in LEVELS.values()] == [p["label"] for p in near.PRESETS.values()]


def test_default_is_normal_and_is_announced(tmp_path):
    mic, sent = make_mic(tmp_path)
    assert mic.level() == "normal" and sent == ["normal"]


@pytest.mark.parametrize("bad", ["", "not json", "[]", '{"level": "x"}'])
def test_broken_file_falls_back(tmp_path, bad):
    (tmp_path / "voice_sensitivity.json").write_text(bad, encoding="utf-8")
    mic, sent = make_mic(tmp_path)
    assert mic.level() == "normal" and sent == ["normal"]


def test_select_persists_and_announces(tmp_path):
    mic, sent = make_mic(tmp_path)
    mic.select("very_noisy")
    assert sent[-1] == "very_noisy"
    assert json.loads((tmp_path / "voice_sensitivity.json").read_text())["level"] == "very_noisy"
    again, sent2 = make_mic(tmp_path)
    assert again.level() == "very_noisy" and sent2 == ["very_noisy"]          # 重開機記得


def test_button_applies_immediately_without_touching_units(tmp_path):
    m = object.__new__(Mgr)
    m.mic, sent = make_mic(tmp_path)
    m._supervisor = types.SimpleNamespace(request_scenario=lambda *a, **k: pytest.fail("不可以動單元"))
    m.system_status = lambda: pytest.fail("不用查單元")
    ok, res = m.scenario_request("mic_noisy")
    assert ok and sent[-1] == "noisy" and res["steps"] and "吵雜" in res["message"]


# ── 分階段啟動 ────────────────────────────────────────────
def sup(order):
    s = object.__new__(LaunchSupervisor)
    s._lock, s._operations, s._unit_ops = threading.RLock(), {}, {}
    s.run_unit_sync = lambda unit, action, variant=None: order.append(f"{action} {unit}") or (unit != "bad", "ok")
    s.after_start = {"nav": lambda: order.append("等導航"), "bad": lambda: order.append("不該等")}
    return s


def run(s, steps):
    ok, op = s.request_scenario("demo", steps)
    for _ in range(200):
        if s._operations[op["operation_id"]]["status"] in ("succeeded", "failed"):
            break
        threading.Event().wait(0.01)
    return s._operations[op["operation_id"]]


def test_waits_after_nav_before_the_rest():
    order = []
    run(sup(order), [("sensors", "start", None), ("nav", "start", None), ("camera", "start", "face")])
    assert order == ["start sensors", "start nav", "等導航", "start camera"]


def test_does_not_wait_when_nav_is_last():
    order = []
    run(sup(order), [("sensors", "start", None), ("nav", "start", None)])          # 建圖情境
    assert order == ["start sensors", "start nav"]


def test_does_not_wait_when_stopping_or_when_start_failed():
    order = []
    run(sup(order), [("nav", "stop", None), ("bad", "start", None), ("llm", "start", None)])
    assert "等導航" not in order and "不該等" not in order


def wait_env(monkeypatch, answers, alive=True, ready=True):
    t = types.SimpleNamespace(now=0.0)
    monkeypatch.setattr(mm.time, "monotonic", lambda: t.now)
    monkeypatch.setattr(mm.time, "sleep", lambda s: setattr(t, "now", t.now + s))
    m, logs = object.__new__(Mgr), []
    log = types.SimpleNamespace(info=logs.append, warning=logs.append)
    m._node = types.SimpleNamespace(get_logger=lambda: log)
    m._supervisor = types.SimpleNamespace(session_started_at=lambda u: 1.0 if alive else None)
    m._nav_active_client = types.SimpleNamespace(service_is_ready=lambda: ready, call_async=lambda r: None)
    it = iter(answers)

    def ans(_f, timeout):
        a = next(it, answers[-1] if answers else False)
        if isinstance(a, Exception):
            raise a
        return types.SimpleNamespace(success=a)
    m._jobs = types.SimpleNamespace(await_future=ans)
    return m, t, logs


def test_wait_returns_as_soon_as_nav_is_active(monkeypatch):
    m, t, logs = wait_env(monkeypatch, [False, TimeoutError("慢"), False, True])
    m._wait_nav_active()
    assert 2 <= t.now <= 4 and "導航就緒" in logs[-1]


def test_wait_gives_up_and_lets_the_rest_start(monkeypatch):
    m, t, logs = wait_env(monkeypatch, [False])
    m._wait_nav_active()
    assert t.now == pytest.approx(Mgr.NAV_READY_MAX_SEC, abs=2) and "先開其他功能" in logs[-1]


def test_wait_stops_when_nav_died(monkeypatch):
    m, t, _logs = wait_env(monkeypatch, [False], alive=False)
    m._wait_nav_active()
    assert t.now == 0


def test_wait_when_service_never_appears(monkeypatch):
    m, t, _logs = wait_env(monkeypatch, [], ready=False)
    m._wait_nav_active()
    assert t.now >= Mgr.NAV_READY_MAX_SEC
