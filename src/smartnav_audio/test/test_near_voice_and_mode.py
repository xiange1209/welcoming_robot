"""近距離說話判斷、收音來源設定晚到。★ 2026-11-30"""

import importlib.util
import json
import sys
import threading
import types
from collections import deque

import numpy as np
import pytest

# 先看 sys.modules：別的測試檔可能已經放了替身（替身沒有 __spec__，find_spec 會丟 ValueError）
if "sounddevice" not in sys.modules and importlib.util.find_spec("sounddevice") is None:
    _sd = types.ModuleType("sounddevice")
    _sd.__getattr__ = lambda name: type(name, (), {})
    sys.modules["sounddevice"] = _sd

from smartnav_audio import voice_trigger_node as vtn  # noqa: E402
from smartnav_audio.near_voice import PRESETS, NearVoiceGate  # noqa: E402

rng = np.random.default_rng(1)


def block(db):
    x = rng.standard_normal(512).astype(np.float32)
    return x * (10 ** (db / 20) / float(np.sqrt(np.mean(x ** 2))))


def settle(g, db=-40, n=300):
    for _ in range(n):
        g.update(block(db + rng.uniform(-2, 2)), False)


def test_off_by_default_lets_everything_through():
    g = NearVoiceGate()
    assert not g.enabled and g.update(block(-70), False) and PRESETS["normal"]["margin_db"] == 0


def test_background_talk_is_blocked_and_close_talk_passes():
    g = NearVoiceGate(margin_db=9)
    settle(g)
    assert not any(g.update(block(-40 + rng.uniform(-3, 3)), False) for _ in range(200))
    assert [g.update(block(-25), False) for _ in range(4)][-1]


def test_one_loud_click_is_not_enough():
    g = NearVoiceGate(margin_db=9)
    settle(g)
    assert not g.update(block(-28), False)


def test_louder_crowd_raises_the_bar():
    g = NearVoiceGate(margin_db=9)
    settle(g, -50)
    assert [g.update(block(-38), False) for _ in range(4)][-1]
    settle(g, -50)
    for _ in range(600):
        g.update(block(-44), False)                                           # 現場變吵（+6 dB）
    assert not [g.update(block(-38), False) for _ in range(4)][-1]


def test_ends_when_the_close_talker_stops_even_if_the_crowd_keeps_talking():
    g = NearVoiceGate(margin_db=9)
    settle(g)
    for _ in range(60):
        g.update(block(-24), True)
    res = [g.update(block(-40), True) for _ in range(40)]
    assert res[0] and not any(res[-20:])


def test_soft_syllables_do_not_end_the_sentence():
    g = NearVoiceGate(margin_db=9)
    settle(g)
    for _ in range(30):
        g.update(block(-24), True)
    assert all(g.update(block(-24 if i % 8 == 0 else -38), True) for i in range(64))


def test_silent_room_ignores_very_quiet_sound():
    g = NearVoiceGate(margin_db=9)
    settle(g, -80)
    assert not [g.update(block(-60), False) for _ in range(5)][-1]


def test_empty_block_does_not_crash():
    NearVoiceGate(margin_db=9).update(np.zeros(0, np.float32), False)


# ── 接到收音節點 ──────────────────────────────────────────
# 11/30 下午起三段的 margin 都是 0（真平板量出來沒用），音量判斷的機制還在 → 測機制時用這份數值
OLD_PRESETS = {
    "normal": {"label": "一般", "vad_threshold": 0.5, "margin_db": 0.0},
    "noisy": {"label": "吵雜", "vad_threshold": 0.5, "margin_db": 9.0},
    "very_noisy": {"label": "很吵", "vad_threshold": 0.7, "margin_db": 11.0},
}


def test_shipped_presets_do_not_judge_loudness():
    assert all(p["margin_db"] == 0 and p["vad_threshold"] == 0.5 for p in PRESETS.values())


@pytest.fixture
def node(tmp_path, monkeypatch):
    monkeypatch.setattr(vtn, "PRESETS", OLD_PRESETS)
    monkeypatch.setattr(vtn.Path, "home", lambda: tmp_path)
    (tmp_path / ".smartnav").mkdir()
    n = object.__new__(vtn.VoiceTriggerNode)
    n.logs, n.applied, n.sent = [], [], []
    log = types.SimpleNamespace(info=n.logs.append, warning=n.logs.append, debug=lambda m: None, error=n.logs.append)
    n.get_logger = lambda: log
    n._input_mode = n._active_mode = None
    n._apply_input_mode = lambda mode, fail_loud: n.applied.append(mode) or setattr(n, "_active_mode", mode)
    n.vad = types.SimpleNamespace(is_speech=lambda a: True)
    n._vad_base = n._vad_now = 0.5
    n._near, n._near_blocked, n._near_last_log = NearVoiceGate(), 0, -1e9
    n.made = []
    n._make_vad = lambda thr: n.made.append(thr) or types.SimpleNamespace(is_speech=lambda a: True)
    n._lock, n._state, n._audio_buffer = threading.RLock(), vtn.TriggerState.IDLE, deque(maxlen=15)
    n.speech_start_frames, n.command_initial_wait_frames, n.silence_frames_threshold = 3, 4, 8
    n._vad_positive_frames = n._silence_frames = n._command_wait_frames = 0
    n._in_command_initial_wait, n._mon_buf, n._gate_enabled, n._gate = False, None, False, None
    n._publish_audio = lambda a, is_final=False: n.sent.append(is_final)
    n.home = tmp_path / ".smartnav"
    return n


def msg(t):
    return types.SimpleNamespace(data=t)


def test_first_mode_message_that_arrives_late_is_applied(node):
    """11/30 實車：啟動等不到設定 → 用了機器人麥克風 → 設定晚到卻沒有切換，平板的聲音全部被丟掉"""
    node._active_mode = "robot"
    node._input_mode_cb(msg("browser"))
    assert node.applied == ["browser"]


def test_message_during_startup_is_only_remembered(node):
    node._input_mode_cb(msg("browser"))
    assert node.applied == [] and node._input_mode == "browser"


def test_later_changes_still_apply(node):
    node._active_mode = "robot"
    for m in ("browser", "robot", "browser"):
        node._input_mode_cb(msg(m))
    assert node.applied == ["browser", "robot", "browser"]


def test_unknown_mode_is_ignored(node):
    node._active_mode = "robot"
    node._input_mode_cb(msg("xx"))
    assert node.applied == []


@pytest.mark.parametrize("text,want", [('{"input": "browser"}', "browser"), ('{"input": "robot"}', "robot"),
                                       ("壞掉", "robot"), ("[]", "robot"), ('{"input": "xx"}', "robot"), (None, "robot")])
def test_saved_mode_is_the_fallback(node, text, want):
    if text is not None:
        (node.home / "voice_settings.json").write_text(text, encoding="utf-8")
    assert node._saved_setting("voice_settings.json", "input", ("browser", "robot"), "robot") == want


def test_sensitivity_changes_margin_and_vad_live(node):
    node._sensitivity_cb(msg("very_noisy"))
    assert node._near.margin_db == OLD_PRESETS["very_noisy"]["margin_db"] and node._vad_now == 0.7
    node._sensitivity_cb(msg("normal"))
    assert not node._near.enabled and node._vad_now == 0.5 and node.made == [0.7, 0.5]
    node._sensitivity_cb(msg("???"))
    assert not node._near.enabled


def test_camera_mic_keeps_its_low_threshold_in_normal(node):
    node._vad_base = node._vad_now = 0.25
    node._sensitivity_cb(msg("normal"))
    assert node._vad_now == 0.25 and node.made == []
    node._sensitivity_cb(msg("noisy"))
    assert node._vad_now == 0.5


def test_vad_swap_failure_keeps_listening(node):
    old = node.vad
    node._make_vad = lambda thr: None
    node._sensitivity_cb(msg("very_noisy"))
    assert node.vad is old and node._vad_now == 0.5 and node._near.enabled


def feed(n, db, k):
    for _ in range(k):
        n.process_audio_chunk(block(db))


def test_crowd_does_not_trigger_but_close_talk_does(node):
    node._sensitivity_cb(msg("noisy"))
    feed(node, -40, 300)
    assert node._state == vtn.TriggerState.IDLE and node.sent == []
    assert any("不夠近" in t for t in node.logs)
    feed(node, -24, 8)
    assert node._state == vtn.TriggerState.COMMAND


def test_sentence_ends_while_the_crowd_keeps_talking(node):
    node._sensitivity_cb(msg("noisy"))
    feed(node, -40, 300)
    feed(node, -24, 40)
    feed(node, -40, 60)
    assert node._state == vtn.TriggerState.IDLE and node.sent[-1] is True


def test_normal_level_behaves_exactly_as_before(node):
    feed(node, -40, 3)
    assert node._state == vtn.TriggerState.COMMAND


def test_preset_file_is_json_readable(node):
    (node.home / "voice_sensitivity.json").write_text(json.dumps({"level": "noisy"}), encoding="utf-8")
    assert node._saved_setting("voice_sensitivity.json", "level", tuple(PRESETS), "normal") == "noisy"
