"""展場不行駛（access_policy.no_drive）：放行也不送 /navigate，婉拒照舊。★ 2026-11-30"""

import threading
import types

import pytest

from smartnav_brain import access_policy as ap
from smartnav_brain import nav_arbiter_node as nan

GUEST, VIP, BLACKLIST = 0, 1, 3
R = nan.Req.Result
LLM, GUEST_UI, OPERATOR = nan.Req.Goal.SOURCE_LLM, nan.Req.Goal.SOURCE_GUEST_UI, nan.Req.Goal.SOURCE_OPERATOR


class Arb:
    def __init__(self, monkeypatch, no_drive=True):
        self.policy = {**ap.DEFAULT, "no_drive": no_drive}
        monkeypatch.setattr(ap, "load_policy", lambda: dict(self.policy))
        n = object.__new__(nan.NavArbiterNode)
        n._identity, n._last_vip, n._identity_lock = {}, None, threading.Lock()
        n._active, n._active_lock = None, threading.Lock()
        n._waypoints = lambda: [("w1", "櫃檯"), ("w2", "貴賓室")]
        self.sent, self.logs = [], []
        n.get_logger = lambda: types.SimpleNamespace(info=self.logs.append, warning=self.logs.append)

        def server(timeout_sec=0):
            self.sent.append("asked")                    # 有走到「要送 /navigate」這一步
            return False
        n.navigate_client = types.SimpleNamespace(wait_for_server=server)
        n.navigate_timeout_sec = 1.0
        self.n = n

    def see(self, kind, recognized=True):
        self.n._identity_cb(types.SimpleNamespace(
            recognized=recognized, user_type=types.SimpleNamespace(type=kind), user_name="A", description="",
            bbox=[1.0, 1.0, 9.0, 9.0]))

    def ask(self, source=LLM, waypoint="w1", pose=False):
        self.fb, self.ended = [], []
        goal = types.SimpleNamespace(source=source, use_target_pose=pose, target_pose=None, target_name="",
                                     waypoint_id=waypoint, quiet=False)
        handle = types.SimpleNamespace(request=goal, abort=lambda: self.ended.append("abort"),
                                       succeed=lambda: self.ended.append("succeed"), canceled=lambda: None,
                                       is_cancel_requested=False, publish_feedback=self.fb.append)
        return self.n._execute(handle)


@pytest.fixture
def arb(monkeypatch):
    return Arb(monkeypatch)


@pytest.mark.parametrize("source", [LLM, GUEST_UI, OPERATOR])
def test_every_entry_is_stopped(arb, source):
    arb.see(GUEST, recognized=False)
    res = arb.ask(source)
    assert res.message == "好的。今天在展場先不移動，帶位過程請看旁邊的影片。"
    assert arb.sent == [] and arb.fb == []               # 沒碰 /navigate，也沒發「出發」
    assert not res.success and arb.ended == ["abort"]
    assert any("示範模式：放行但不行駛" in t for t in arb.logs)


def test_operator_pose_goal_is_stopped_too(arb):
    assert arb.ask(OPERATOR, pose=True).message == ap.NO_DRIVE_REPLY and arb.sent == []


def test_vip_room_refusal_is_unchanged_for_visitors(arb):
    arb.see(GUEST, recognized=False)
    res = arb.ask(LLM, "w2")
    assert res.outcome == R.OUTCOME_DENIED
    assert res.message == "貴賓室是貴賓專屬的區域，需要的話請洽櫃檯行員協助。"


def test_vip_gets_the_no_drive_reply_for_vip_room(arb):
    arb.see(VIP)
    assert arb.ask(GUEST_UI, "w2").message == ap.NO_DRIVE_REPLY


def test_blacklist_refusal_is_unchanged(arb):
    arb.see(BLACKLIST)
    assert arb.ask(LLM).message == ap.BLOCKED_REPLY


def test_unknown_waypoint_is_unchanged(arb):
    assert arb.ask(LLM, "nope").outcome == R.OUTCOME_UNKNOWN_WAYPOINT


def test_not_left_busy_afterwards(arb):
    for _ in range(3):
        assert arb.ask().message == ap.NO_DRIVE_REPLY
    assert arb.n._active is None


def test_takes_effect_without_restart_in_both_directions(arb):
    assert arb.ask().message == ap.NO_DRIVE_REPLY
    arb.policy["no_drive"] = False
    assert arb.ask().outcome == R.OUTCOME_UNAVAILABLE and arb.sent == ["asked"]   # 走到真的要送 /navigate
    arb.policy["no_drive"] = True
    assert arb.ask().message == ap.NO_DRIVE_REPLY and arb.sent == ["asked"]


def test_default_is_to_drive():
    assert ap.DEFAULT["no_drive"] is False


def test_denied_outcome_so_callers_read_the_sentence_aloud(arb):
    assert arb.ask().outcome == R.OUTCOME_DENIED


# ── 使用者 11/30：「LLM 調用的工具 例如導航要跟我們在 HMI 按按鈕的呼叫一樣」────────
class _Stop(Exception):
    pass


def _goal_sent_to_navigate(monkeypatch, source, waypoint):
    arb, got = Arb(monkeypatch, no_drive=False), []
    arb.see(VIP)

    def send(goal):
        got.append(goal)
        raise _Stop
    arb.n.navigate_client = types.SimpleNamespace(wait_for_server=lambda timeout_sec=0: True, send_goal_async=send)
    with pytest.raises(_Stop):
        arb.n._run(types.SimpleNamespace(abort=lambda: None), types.SimpleNamespace(
            source=source, use_target_pose=False, target_pose=nan.Navigate.Goal().target_pose, target_name="",
            waypoint_id=waypoint, quiet=False))
    return got[0]


@pytest.mark.parametrize("waypoint", ["w1", "w2"])
def test_llm_and_buttons_send_exactly_the_same_goal(monkeypatch, waypoint):
    goals = [_goal_sent_to_navigate(monkeypatch, s, waypoint) for s in (LLM, GUEST_UI, OPERATOR)]
    assert goals[0] == goals[1] == goals[2]
