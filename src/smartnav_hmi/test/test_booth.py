"""示範模式（不行駛）：展場設定的寫入／還原、情境怎麼接。★ 2026-11-30。全部在暫存資料夾，不碰車上的設定"""

import json
import os
import threading
import types

import pytest

from smartnav_hmi.modules.system_control import booth as bm
from smartnav_hmi.modules.system_control.booth import BoothSettings
from smartnav_hmi.modules.system_control.manager import SystemControlManager as Mgr
from smartnav_hmi.modules.system_control.supervisor import LaunchSupervisor

POLICY_TEXT = '{\n  "_說明": "原本的",\n  "vip_only_waypoints": ["貴賓室"],\n  "vip_grace_sec": 0\n}\n'


class Voice:
    """跟 HMI 的 VoiceSettings 一樣：改了就寫檔"""

    def __init__(self, home, output="robot", input_="robot", write=True):
        self.home, self.data = home, {"output": output, "input": input_, "robot_tts": True}
        if write:
            self._save()

    def _save(self):
        (self.home / bm.VOICE).write_text(json.dumps(self.data), encoding="utf-8")

    def get(self):
        return dict(self.data)

    def set(self, output, input_):
        self.data.update(output=output, input=input_)
        self._save()


@pytest.fixture
def env(tmp_path):
    (tmp_path / bm.POLICY).write_text(POLICY_TEXT, encoding="utf-8")
    v = Voice(tmp_path)
    return tmp_path, v, BoothSettings(home=tmp_path, get_voice=v.get, set_voice=v.set)


def load(home, name):
    return json.loads((home / name).read_text(encoding="utf-8"))


def snapshot(home):
    return {p.name: p.read_bytes() for p in home.iterdir()}


def test_apply_writes_exactly_the_booth_settings(env):
    home, v, b = env
    b.apply()
    pol = load(home, bm.POLICY)
    assert pol["no_drive"] is True and pol["vip_grace_sec"] == 0
    assert pol["vip_only_waypoints"] == ["貴賓室"] and pol["_說明"] == "原本的"      # 其他鍵照留
    assert load(home, bm.RECEPTION) == {"cooldown_sec": 30, "regreet_absent_sec": 30, "vip_shadow_sec": 12,
                                        "quiet_after_talk_sec": 5}
    assert v.get()["output"] == v.get()["input"] == "browser"
    assert b.active()


def test_restore_is_byte_for_byte_and_removes_files_that_did_not_exist(env):
    home, v, b = env
    before = snapshot(home)                              # 這時沒有 bank_reception.json
    b.apply()
    b.restore()
    assert snapshot(home) == before                      # 位元組相同、多出來的檔都刪掉（含備份）
    assert v.get()["output"] == v.get()["input"] == "robot"
    assert not b.active()


def test_restore_puts_back_an_existing_reception_file(env):
    home, _v, b = env
    (home / bm.RECEPTION).write_bytes('﻿{"cooldown_sec": 45}'.encode("utf-8"))   # 記事本存的，有 BOM
    before = snapshot(home)
    b.apply()
    b.restore()
    assert snapshot(home) == before


def test_voice_file_that_did_not_exist_is_removed(tmp_path):
    v = Voice(tmp_path, "browser", "browser", write=False)
    b = BoothSettings(home=tmp_path, get_voice=v.get, set_voice=v.set)
    b.apply()
    b.restore()
    assert list(tmp_path.iterdir()) == []


def test_pressing_booth_twice_keeps_the_original_backup(env):
    home, _v, b = env
    before = snapshot(home)
    b.apply()
    b.apply()
    b.restore()
    assert snapshot(home) == before


def test_pressing_booth_again_forces_no_drive_back(env):
    home, _v, b = env
    b.apply()
    (home / bm.POLICY).write_text('{"no_drive": false}', encoding="utf-8")            # 有人手動改掉
    b.apply()
    assert load(home, bm.POLICY)["no_drive"] is True


def test_survives_hmi_restart(env):
    home, v, b = env
    before = snapshot(home)
    b.apply()
    again = BoothSettings(home=home, get_voice=v.get, set_voice=v.set)               # 重開機之後
    assert again.active()
    again.restore()
    assert snapshot(home) == before


def test_restore_without_backup_changes_nothing(env):
    home, _v, b = env
    before = snapshot(home)
    b.restore()
    assert snapshot(home) == before


@pytest.mark.parametrize("bad", ["", "not json", "[1, 2]"])
def test_broken_policy_file_still_ends_up_not_driving(env, bad):
    home, _v, b = env
    (home / bm.POLICY).write_text(bad, encoding="utf-8")
    b.apply()
    assert load(home, bm.POLICY)["no_drive"] is True
    b.restore()
    assert (home / bm.POLICY).read_text(encoding="utf-8") == bad


def test_file_mode_is_kept(env):
    home, _v, b = env
    os.chmod(home / bm.POLICY, 0o640)
    b.apply()
    assert (home / bm.POLICY).stat().st_mode & 0o777 == 0o640
    b.restore()
    assert (home / bm.POLICY).stat().st_mode & 0o777 == 0o640


def test_apply_stops_before_touching_anything_else_when_policy_cannot_be_written(env, monkeypatch):
    home, v, b = env
    real = b._write

    def flaky(path, data):
        if path.name == bm.POLICY:
            raise OSError("唯讀")
        real(path, data)
    monkeypatch.setattr(b, "_write", flaky)
    with pytest.raises(OSError):
        b.apply()
    assert not (home / bm.RECEPTION).exists() and v.get()["input"] == "robot"


@pytest.mark.parametrize("failing", [bm.VOICE, bm.RECEPTION])
def test_restore_that_fails_halfway_stays_not_driving(env, monkeypatch, failing):
    home, _v, b = env
    (home / bm.RECEPTION).write_text('{"cooldown_sec": 45}', encoding="utf-8")
    b.apply()
    real = b._write

    def flaky(path, data):
        if path.name == failing:
            raise OSError("磁碟滿了")
        real(path, data)
    monkeypatch.setattr(b, "_write", flaky)
    with pytest.raises(OSError):
        b.restore()
    assert load(home, bm.POLICY)["no_drive"] is True and b.active()                   # 可以再試一次
    monkeypatch.setattr(b, "_write", real)
    b.restore()
    assert "no_drive" not in load(home, bm.POLICY)


def test_damaged_backup_refuses_to_restore_and_stays_not_driving(env):
    home, _v, b = env
    b.apply()
    b.backup_path.write_text("{}", encoding="utf-8")
    with pytest.raises(ValueError):
        b.restore()
    assert load(home, bm.POLICY)["no_drive"] is True


def test_reception_change_flags(env):
    _home, _v, b = env
    assert b.reception_changes_on_apply() and not b.reception_changes_on_restore()
    b.apply()
    assert not b.reception_changes_on_apply() and b.reception_changes_on_restore()


# ── 情境怎麼接 ────────────────────────────────────────────
DEMO = Mgr.SCENARIOS["demo"]["start"]


def make(env, running=(), navigating=False):
    _home, _v, b = env
    m = object.__new__(Mgr)
    m.booth = b
    m.nav_camera = types.SimpleNamespace(paused=lambda: False, forget=lambda: None)
    logs = []
    m._node = types.SimpleNamespace(
        state=types.SimpleNamespace(snapshot=lambda: {"system": {"navigating": navigating}}),
        get_logger=lambda: types.SimpleNamespace(info=logs.append, error=logs.append))
    label = Mgr.SYSTEM_UNITS["camera"]["variants"]["face"]["label"]
    m.system_status = lambda: [{"key": u, "running": True, "partial": False, "mode": label if u == "camera" else "",
                                "starting": False, "start_stuck": False} for u in running]
    m.query_nav_mode = lambda: "localization"
    reqs = []
    m._supervisor = types.SimpleNamespace(
        request_scenario=lambda key, steps, before=None: reqs.append((key, list(steps), before)) or (True, {}),
        run_unit_sync=lambda unit, action, variant=None: (True, "ok"), session_started_at=lambda u: None)
    return m, reqs, logs


UNITS = [i.partition(":")[0] for i in DEMO]


def test_booth_starts_the_same_units_as_all_on():
    assert Mgr.SCENARIOS["booth"]["start"] == DEMO
    note = Mgr.SCENARIOS["booth"]["note"]
    assert "請登出" in note and "不要按建圖或換地圖" in note


def test_booth_from_nothing(env):
    home, _v, b = env
    m, reqs, _ = make(env)
    ok, _ = m.scenario_request("booth")
    key, steps, before = reqs[-1]
    assert ok and [u for u, _a, _x in steps] == UNITS
    assert not b.active()                                # 還沒輪到它執行，設定不能先改
    before()
    assert load(home, bm.POLICY)["no_drive"] is True


def test_switching_from_all_on_only_restarts_reception(env):
    m, reqs, _ = make(env, running=UNITS)
    m.scenario_request("booth")
    assert reqs[-1][1] == [("bank_reception", "stop", None), ("bank_reception", "start", None)]


def test_pressing_booth_again_restarts_nothing(env):
    m, reqs, _ = make(env, running=UNITS)
    m.booth.apply()
    m.scenario_request("booth")
    assert reqs[-1][1] == []


def test_all_on_after_booth_restores_and_restarts_reception(env):
    home, _v, b = env
    b.apply()
    m, reqs, _ = make(env, running=UNITS)
    m.scenario_request("demo")
    _key, steps, before = reqs[-1]
    assert steps == [("bank_reception", "stop", None), ("bank_reception", "start", None)]
    assert load(home, bm.POLICY)["no_drive"] is True     # 還沒執行前仍然不行駛
    before()
    assert "no_drive" not in load(home, bm.POLICY) and not (home / bm.RECEPTION).exists()


def test_all_off_then_all_on_after_booth_restores(env):
    home, _v, b = env
    b.apply()
    m, reqs, _ = make(env, running=UNITS)
    m.scenario_request("all_off")
    assert reqs[-1][2] is None and b.active()            # 全部關閉不碰設定
    m, reqs, _ = make(env)
    m.scenario_request("demo")
    reqs[-1][2]()
    assert "no_drive" not in load(home, bm.POLICY)


def test_plain_all_on_is_unchanged(env):
    m, reqs, _ = make(env)
    m.scenario_request("demo")
    assert reqs[-1][2] is None and [u for u, _a, _x in reqs[-1][1]] == UNITS


def test_mapping_does_not_lift_no_drive(env):
    home, _v, b = env
    b.apply()
    m, reqs, _ = make(env)
    m.scenario_request("mapping")
    assert reqs[-1][2] is None and load(home, bm.POLICY)["no_drive"] is True


def test_booth_is_refused_while_the_car_is_driving(env):
    m, reqs, _ = make(env, running=UNITS, navigating=True)
    ok, res = m.scenario_request("booth")
    assert not ok and "正在帶位" in res["message"] and reqs == [] and not m.booth.active()


def test_failure_is_logged(env, monkeypatch):
    m, reqs, logs = make(env)
    m.scenario_request("booth")
    monkeypatch.setattr(m.booth, "_write", lambda p, d: (_ for _ in ()).throw(OSError("唯讀")))
    with pytest.raises(OSError):
        reqs[-1][2]()
    assert any("什麼都不開" in t for t in logs)


def test_scenario_apply_also_writes_and_stops_on_failure(env, monkeypatch):
    home, _v, b = env
    m, _reqs, _ = make(env)
    ok, steps = m.scenario_apply("booth")
    assert ok and load(home, bm.POLICY)["no_drive"] is True and len(steps) == len(UNITS)
    b.restore()
    monkeypatch.setattr(b, "_write", lambda p, d: (_ for _ in ()).throw(OSError("唯讀")))
    ok, steps = m.scenario_apply("booth")
    assert not ok and len(steps) == 1


# ── supervisor：before 失敗就一個單元都不開 ────────────────
def sup():
    s = object.__new__(LaunchSupervisor)
    s._lock, s._operations, s._unit_ops = threading.RLock(), {}, {}
    s.ran = []
    s.run_unit_sync = lambda unit, action, variant=None: s.ran.append(unit) or (True, "ok")
    return s


def wait(s, op):
    for _ in range(200):
        if s._operations[op["operation_id"]]["status"] in ("succeeded", "failed"):
            break
        threading.Event().wait(0.01)
    return s._operations[op["operation_id"]]


def test_supervisor_runs_before_then_steps():
    s, order = sup(), []
    ok, op = s.request_scenario("booth", [("llm", "start", None)], before=lambda: order.append(list(s.ran)))
    done = wait(s, op)
    assert ok and done["status"] == "succeeded" and order == [[]] and s.ran == ["llm"]


def test_supervisor_starts_nothing_when_before_fails():
    s = sup()

    def boom():
        raise OSError("磁碟滿了")
    ok, op = s.request_scenario("booth", [("llm", "start", None)], before=boom)
    done = wait(s, op)
    assert ok and done["status"] == "failed" and "什麼都沒開" in done["message"] and s.ran == []


def test_supervisor_does_not_touch_settings_when_busy():
    s, touched = sup(), []
    s._operations["x"] = {"scope": "unit", "status": "running"}
    ok, _ = s.request_scenario("demo", [], before=lambda: touched.append(1))
    assert not ok and touched == []
