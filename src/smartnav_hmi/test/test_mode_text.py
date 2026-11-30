"""畫面顯示目前模式（示範／一般）。★ 2026-11-30"""

import types

import pytest

from smartnav_hmi.core.state import HmiState
from smartnav_hmi.modules.system_control.booth import MODE_NO_DRIVE, MODE_NORMAL, BoothSettings
from smartnav_hmi.modules.system_control.manager import SystemControlManager as Mgr


def test_mode_is_shown_after_the_model_name():
    s = HmiState()
    s.set_system(llm_model="llama3.1:8b")
    assert s.snapshot()["system"]["llm_model"] == "llama3.1:8b"          # 還沒有模式文字：跟以前一樣
    s.set_mode_text(MODE_NO_DRIVE)
    assert s.snapshot()["system"]["llm_model"] == "llama3.1:8b　｜　示範模式（不行駛）"
    assert s.system["llm_model"] == "llama3.1:8b"                        # 內部的值不變，不會愈接愈長
    s.set_mode_text(MODE_NORMAL)
    assert s.snapshot()["system"]["llm_model"] == "llama3.1:8b　｜　一般模式（會行駛）"


def test_mode_is_shown_even_when_llm_is_off():
    s = HmiState()
    s.set_mode_text(MODE_NORMAL)
    assert s.snapshot()["system"]["llm_model"] == "— 未連線　｜　一般模式（會行駛）"


def test_only_a_real_change_is_pushed():
    s = HmiState()
    v = s.version
    s.set_mode_text(MODE_NORMAL)
    assert s.version == v + 1
    s.set_mode_text(MODE_NORMAL)
    assert s.version == v + 1


CASES = [b'{"no_drive": true}', b'{"no_drive": false}', b'{}', b'', b'not json', b'\xef\xbb\xbf{"no_drive": true}',
         b'{"no_drive": 1}', None]


@pytest.mark.parametrize("raw", CASES)
def test_shows_what_the_navigation_arbiter_really_does(tmp_path, monkeypatch, raw):
    ap = pytest.importorskip("smartnav_brain.access_policy")
    path = tmp_path / "access_policy.json"
    if raw is not None:
        path.write_bytes(raw)
    monkeypatch.setattr(ap, "POLICY_PATH", path)
    assert BoothSettings(tmp_path).no_drive() is bool(ap.load_policy().get("no_drive"))


@pytest.mark.parametrize("raw", [b"[1]", b'"x"', b"3"])
def test_odd_json_never_raises(tmp_path, raw):
    (tmp_path / "access_policy.json").write_bytes(raw)
    assert BoothSettings(tmp_path).no_drive() is False


def test_manager_pushes_the_mode_every_tick(tmp_path):
    m = object.__new__(Mgr)
    m.booth = BoothSettings(tmp_path)
    m._node = types.SimpleNamespace(state=HmiState())
    m._mode_tick()
    assert m._node.state.mode_text == MODE_NORMAL
    (tmp_path / "access_policy.json").write_text('{"no_drive": true}', encoding="utf-8")
    m._mode_tick()
    assert m._node.state.mode_text == MODE_NO_DRIVE
