"""匯率、日期時間、天氣由程式直接回答；查匯率的工具不怕模型亂填參數。★ 2026-11-30（不連網路、不連 Ollama）"""

import types
from datetime import datetime

import pytest

from smartnav_llm import llm_service_node as mod, nav_intent as ni, realtime_info as ri, tool_gate
from smartnav_llm.tools import make_tools

RATES = {"TWD": 32.929, "USD": 1.0, "JPY": 159.46, "EUR": 0.9153, "MOP": 8.0, "AUD": 1.5}


@pytest.fixture(autouse=True)
def offline(monkeypatch):
    monkeypatch.setattr(ri, "_load_usd_rates", lambda: dict(RATES))


@pytest.mark.parametrize("text,code", [
    ("今天美金匯率如何", "USD"), ("一美元換多少台幣", "USD"), ("日幣現在多少", "JPY"), ("日圓匯率", "JPY"), ("歐元匯率多少", "EUR"),
    ("USD 匯率", "USD"), ("澳門幣匯率", "MOP"), ("澳幣匯率", "AUD"), ("匯率多少", None), ("美金跟日幣哪個划算", None),
    ("我要開戶", None), ("bused", None), ("", None)])
def test_currency_comes_from_the_sentence(text, code):
    assert ri.currency_in(text) == code


@pytest.mark.parametrize("text,part", [("今天美金匯率如何", "1 美元約 32.93 元新台幣"), ("日幣匯率多少", "1 日圓約 0.2065 元新台幣"),
                                       ("一歐元換多少台幣", "1 歐元約 35.98 元新台幣")])
def test_exchange_answer(text, part):
    reply = ri.answer_exchange(text)
    assert part in reply and "以櫃檯牌告為準" in reply


@pytest.mark.parametrize("text", ["匯率多少", "我要換美金", "美金跟日幣哪個匯率好", "換美金手續費多少", "換美金要帶什麼證件", "我要開戶"])
def test_unclear_exchange_questions_go_to_the_model(text):
    assert ri.answer_exchange(text) is None


def test_no_internet_says_so_instead_of_making_up_a_number(monkeypatch):
    monkeypatch.setattr(ri, "_load_usd_rates", lambda: None)
    assert ri.answer_exchange("今天美金匯率如何") == "現在查不到匯率，請洽詢櫃檯的牌告匯率。"


NOW = datetime(2026, 11, 30, 13, 52)


@pytest.mark.parametrize("text,want", [
    ("現在幾點", "現在是下午 1 點 52 分。"), ("現在時間幾點", "現在是下午 1 點 52 分。"), ("現在幾點幾分", "現在是下午 1 點 52 分。"),
    ("請問現在幾點了", "現在是下午 1 點 52 分。"), ("幾點了", "現在是下午 1 點 52 分。"),
    ("今天幾號", "今天是 2026 年 11 月 30 日，星期一。"), ("今天幾月幾號", "今天是 2026 年 11 月 30 日，星期一。"),
    ("今天星期幾", "今天是 2026 年 11 月 30 日，星期一。"), ("今天是禮拜幾", "今天是 2026 年 11 月 30 日，星期一。")])
def test_now(text, want):
    assert ri.answer_now(text, NOW) == want


@pytest.mark.parametrize("hour,minute,want", [(0, 5, "現在是凌晨 0 點 5 分。"), (9, 0, "現在是上午 9 點整。"),
                                              (12, 0, "現在是中午 12 點整。"), (13, 0, "現在是下午 1 點整。"),
                                              (18, 30, "現在是晚上 6 點 30 分。"), (23, 59, "現在是晚上 11 點 59 分。")])
def test_clock_wording(hour, minute, want):
    assert ri.answer_now("現在幾點", datetime(2026, 12, 2, hour, minute)) == want


@pytest.mark.parametrize("text", ["你們幾點關門", "明天星期幾", "週六有營業嗎", "我今天幾點", "帶我去櫃檯", "我要開戶", "你好", "貴賓室幾點開"])
def test_not_asking_now(text):
    assert ri.answer_now(text, NOW) is None


@pytest.mark.parametrize("text,yes", [("今天天氣如何", True), ("你好今天天氣如何", True), ("外面會下雨嗎", True), ("今天幾度", True),
                                      ("我要開戶", False), ("幾點了", False)])
def test_weather(text, yes):
    assert ni.asks_weather(text) is yes


# ── 接到對話節點 ──────────────────────────────────────────
@pytest.fixture
def llm():
    n = object.__new__(mod.LLMServiceNode)
    n.knowledge = types.SimpleNamespace(full_text="## 營業時間\n- 週一到週五，上午九點到下午三點半。\n")
    n.tools_map = {tool_gate.DATETIME: None, tool_gate.EXCHANGE: None}
    n._guide_destinations = lambda: [("a", "櫃檯")]
    return n


def test_fixed_answers_in_the_node(llm):
    assert "美元約 32.93" in llm._fixed_answer("今天美金匯率如何")
    assert llm._fixed_answer("現在幾點").startswith("現在是")
    assert llm._fixed_answer("今天幾號").startswith("今天是")
    assert llm._fixed_answer("今天天氣如何") == "我這裡查不到天氣，請看手機的氣象資訊。"


def test_business_hours_still_win_over_the_clock(llm):
    assert llm._fixed_answer("你們幾點關門").startswith("本行的營業時間是")


@pytest.mark.parametrize("text", ["我要開戶需要帶什麼", "我的信用卡掉了要打哪支電話", "你叫什麼名字", "匯率多少"])
def test_other_questions_still_go_to_the_model(llm, text):
    assert llm._fixed_answer(text) is None


def test_help_requests_are_never_swallowed(llm):
    assert llm._fixed_answer("我被詐騙了請幫我通知行員現在幾點") is None


def test_can_be_turned_off(llm):
    llm.tools_map = {}
    assert llm._fixed_answer("今天美金匯率如何") is None and llm._fixed_answer("現在幾點") is None


# ── 工具：模型亂填參數也要查得到 ─────────────────────────
@pytest.mark.parametrize("args", [{"currency": "平亲", "amount": ""}, {"currency": "王布", "amount": ""}, {}, {"currency": "美金"},
                                  {"currency": "美金", "amount": 100}, {"currency": "美金", "amount": "100"}])
def test_tool_uses_the_customers_own_words(args):
    node = types.SimpleNamespace(current_user_text="今天美金匯率如何")
    out = make_tools(node, True)[tool_gate.EXCHANGE].invoke(args)
    assert out.startswith("執行結果: 成功") and "美元(USD) = 32.9290" in out
    assert ("100 美元" in out) is (str(args.get("amount")) == "100")


def test_tool_falls_back_to_the_models_currency():
    node = types.SimpleNamespace(current_user_text="那這個呢")
    out = make_tools(node, True)[tool_gate.EXCHANGE].invoke({"currency": "日幣"})
    assert "日圓(JPY)" in out
