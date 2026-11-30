"""迎賓詞問「需要為您帶位到貴賓室嗎」之後，客人只回「好／需要」。★ 2026-11-30"""

import collections
import threading
import time
import types

import pytest

from smartnav_llm import llm_service_node as mod, nav_intent as ni

GREETING = "王先生貴賓您好，歡迎蒞臨，需要為您帶位到貴賓室嗎"


@pytest.mark.parametrize("said,place", [(GREETING, "貴賓室"), ("需要為您帶位到櫃檯嗎", "櫃檯"), ("您好，歡迎光臨智慧銀行，需要協助請跟我說", None),
                                        ("需要我帶您過去嗎", None), ("", None), (None, None)])
def test_only_the_greeting_question_counts_as_an_offer(said, place):
    assert ni.offered_place(said) == place


@pytest.mark.parametrize("text", ["好", "好的", "好啊", "好呀", "要", "需要", "我需要", "可以", "可以啊", "是的", "嗯好", "OK", "麻煩你", "麻煩你了",
                                  "好，謝謝", "好帶我去", "請帶我去", "好，請帶我過去", "那就麻煩您了", "走吧", "幫我帶路"])
def test_yes(text):
    assert ni.reply_to_offer(text) is True


@pytest.mark.parametrize("text", ["不用", "不用了", "不用謝謝", "不要", "不需要", "先不用", "沒關係", "等一下", "晚點再說", "不要帶我去貴賓去"])
def test_no(text):
    assert ni.reply_to_offer(text) is False


@pytest.mark.parametrize("text", ["我要開戶", "我要領錢", "今天美金匯率如何", "你叫什麼名字", "你好", "您好", "你好啊", "哈嘍你好", "謝謝", "他怎麼過不了", "我信用卡掉了要怎麼辦才好",
                                  "帶我去廁所", "帶我去貴賓室", "對面那個人", "他們我不想改他們哦我覺得還是算了", "", "   "])
def test_other_sentences_are_not_answers(text):
    assert ni.reply_to_offer(text) is None


@pytest.fixture
def llm():
    n = object.__new__(mod.LLMServiceNode)
    n.logs, n.nav, n.direct, n.model = [], [], [], []
    log = types.SimpleNamespace(info=n.logs.append, warning=n.logs.append, warn=n.logs.append, error=n.logs.append)
    n.get_logger = lambda: log
    n._customer_context = lambda: ""
    n.memory_lock, n.memory = threading.Lock(), types.SimpleNamespace(get_history_messages=lambda: [])
    n.stream_handler = types.SimpleNamespace(start_turn=lambda: None)
    n.direct_nav = True
    n._try_direct_navigation = lambda t: n.nav.append(t) or ("貴賓室" in t)
    n._answer_directly = lambda q, a: n.direct.append((q, a))
    n._fixed_answer = lambda t: None
    n._knowledge_section = lambda t, h: n.model.append(t) or (_ for _ in ()).throw(RuntimeError("走到模型了"))
    n._fail_turn = lambda *a, **k: None
    n.agent_busy_lock, n.is_agent_running = threading.Lock(), True
    n._robot_said, n._robot_said_lock = collections.deque(maxlen=20), threading.Lock()

    def say(text):
        try:
            n._run_agent_loop(text)
        except Exception:  # noqa: BLE001 —— 替身走到模型那一步就停，不重要
            pass
    n.say = say
    n.greet = lambda t=GREETING: n._robot_speech_cb(types.SimpleNamespace(data=t))
    return n


def test_yes_after_the_greeting_takes_the_same_path_as_saying_it_in_full(llm):
    llm.greet()
    llm.say("好")
    assert llm.nav == ["帶我去貴賓室"] and llm.current_user_text == "帶我去貴賓室" and not llm.model


def test_no_after_the_greeting_is_answered_politely(llm):
    llm.greet()
    llm.say("不用了")
    assert llm.direct == [("不用了", "好的，有需要再跟我說。")] and llm.nav == []


def test_the_offer_is_used_only_once(llm):
    llm.greet()
    llm.say("好")
    llm.say("好")
    assert llm.nav[0] == "帶我去貴賓室" and llm.nav[1] == "好"


def test_hello_after_the_greeting_is_not_taken_as_yes(llm):
    """貴賓聽完迎賓詞最常回的就是「你好」"""
    llm.greet()
    llm.say("你好")
    assert llm.nav == ["你好"]


def test_without_a_greeting_yes_is_just_a_normal_sentence(llm):
    llm.say("好")
    assert llm.nav == ["好"]


def test_too_late_does_not_count(llm):
    llm.greet()
    llm._offer = (time.monotonic() - llm.OFFER_SEC - 1, "貴賓室")
    llm.say("好")
    assert llm.nav == ["好"] and llm._offer is None


def test_visitor_greeting_is_not_an_offer(llm):
    llm.greet("您好，歡迎光臨智慧銀行，需要協助請跟我說")
    llm.say("好")
    assert llm.nav == ["好"]


def test_another_question_in_between_keeps_the_offer(llm):
    llm.greet()
    llm.say("你叫什麼名字")
    assert llm.nav == ["你叫什麼名字"] and llm._offer is not None
    llm.say("好帶我去")
    assert llm.nav[-1] == "帶我去貴賓室"


def test_saying_it_in_full_is_unchanged(llm):
    llm.greet()
    llm.say("帶我去貴賓室")
    assert llm.nav == ["帶我去貴賓室"]


def test_matches_the_text_the_greeting_node_really_says():
    """迎賓詞的預設文字改了，這裡要跟著改 —— 不然這個功能會靜靜失效"""
    from pathlib import Path
    p = Path(__file__).resolve().parents[2] / "smartnav_brain" / "smartnav_brain" / "bank_reception_node.py"
    if not p.is_file():
        pytest.skip("找不到迎賓節點的原始碼")
    text = next(line for line in p.read_text(encoding="utf-8").splitlines() if "貴賓您好，歡迎蒞臨" in line)
    assert ni.offered_place(text) == "貴賓室"
