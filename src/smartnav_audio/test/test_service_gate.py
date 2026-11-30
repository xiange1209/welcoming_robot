"""吵雜現場只理會跟服務有關的句子。★ 2026-11-30。句子取自 10/20～11/30 實車 log（旁人閒聊只留中性的）"""

import importlib.util
import sys
import types

import pytest

from smartnav_audio import service_gate as sg

ASKED = [
    "帶我去貴賓室", "帶我去櫃檯", "帶我去櫃台", "帶我去座位區", "帶我去廁所", "帶我去聽大", "我要去貴賓室", "廁所在哪裡",
    "那我可以去哪裡", "請問貴賓室在哪我要開戶", "我要領錢要去哪裡", "我要領先要去哪裡",
    "我要開戶需要帶什麼", "我要開戶", "我的信用卡掉了要打哪支電話", "我信用卡掉了怎麼辦", "我的信用卡不見了怎麼辦",
    "我被詐騙了請幫我通知行員", "我被詐騙的怎麼辦", "我要借錢", "今天美金匯率如何", "貸款要找誰",
    "我要領錢我想開戶信用卡不借禮拜給我", "我的號碼牌是一百二十八號",
    "今天天氣如何", "現在幾點幾分", "現在時間幾點", "今天幾月幾號", "你們營業到什麼時候", "你們幾點關門", "今天星期幾",
    "你能夠做什麼", "你會做什麼", "你能夠給我看地圖嗎", "可以幫我轉達給櫃檯人員嗎", "你可以幫我嗎",
    "請問你是誰", "你叫什麼名字", "你好請問你叫什麼名字", "請問你能做什麼", "那你提供什麼", "你是用什麼模型",
    "ATM 在哪裡", "VIP 室怎麼走", "我肚子餓了",
]
CHAT = [
    "他們我不想改他們哦", "早上了嗎", "對啊", "今天只有一個人知道嗎", "喂", "那你有準備", "這個專案", "還有這個裝",
    "對呀那不都可以等你", "世界好", "反正", "所以就是打一個", "然後一個", "好的啊", "走出來", "我想找我", "才按照三個", "對對",
    "我先講", "行了我在外邊洗", "右邊會沒", "可以嗎", "老闆啊", "你就晚了", "不會有中報之前也沒有", "很少", "可能說不定",
    "然後再錄一遍", "他怎麼過不了", "你沒有帶鑰匙", "說話啊", "壞掉了", "YOU ARE", "MUS", "THIS IS JOHN",
    "好像我們不會讓他送啊因為咱們站起來了空間很小我們就是一個海報牆而已",
    "超車違規行為一路況緊光將你今朝主義硬幣一方開發現說結果現在才能轉化度過的",
    "它裡面就最大然後二二日禮拜二禮拜日的時候會少一半",
]
GREET = ["你好", "哈嘍你好", "您好", "HELLO", "嗨"]
STOP = ["停下來", "停", "先停一下", "不要走了", "取消", "算了", "不用了", "STOP"]


@pytest.mark.parametrize("text", ASKED)
@pytest.mark.parametrize("level", ["normal", "noisy", "very_noisy"])
def test_real_questions_pass_at_every_level(text, level):
    assert sg.allowed(text, level)


@pytest.mark.parametrize("text", CHAT)
def test_bystander_chat_is_ignored(text):
    assert sg.allowed(text, "normal")
    assert not sg.allowed(text, "noisy")
    assert not sg.allowed(text, "very_noisy")


@pytest.mark.parametrize("text", GREET)
def test_greeting_passes_when_noisy_but_not_when_very_noisy(text):
    assert sg.allowed(text, "noisy") and not sg.allowed(text, "very_noisy")


@pytest.mark.parametrize("text", [t for t in STOP if t != "停"])
@pytest.mark.parametrize("level", ["normal", "noisy", "very_noisy"])
def test_stop_always_passes(text, level):
    assert sg.allowed(text, level)


def test_stop_passes_even_inside_a_long_sentence():
    assert sg.allowed("旁邊的人一直講話一直講話一直講話一直講話一直講話一直講話你停下來", "very_noisy")


def test_long_run_on_text_is_not_a_question():
    """好幾個人的話黏在一起，裡面剛好有服務詞也不算"""
    assert not sg.allowed("各位觀眾從這邊可以看到我覺得是期拍下有一名民眾站在橋上雙方起衝突今天天氣如何", "noisy")


def test_english_this_is_not_hi():
    assert not sg.allowed("THIS", "noisy")


@pytest.mark.parametrize("level", ["", "xx", None])
def test_unknown_level_lets_everything_through(level):
    assert sg.allowed("隨便聊聊", level)


@pytest.mark.parametrize("text", ["", "   "])
def test_empty_text(text):
    assert not sg.allowed(text, "noisy")


def test_stop_rule_is_the_same_as_the_llm_side():
    nav = pytest.importorskip("smartnav_llm.nav_intent")
    assert sg._STOP.pattern == nav._STOP.pattern


@pytest.mark.parametrize("text", ASKED)
def test_direct_navigation_sentences_are_never_blocked(text):
    nav = pytest.importorskip("smartnav_llm.nav_intent")
    if nav.has_nav_intent(text) or nav.asks_destinations(text) or nav.asks_business_hours(text) \
            or nav.asks_food(text) or nav.mentions_fraud(text):
        assert sg.allowed(text, "very_noisy")


@pytest.mark.parametrize("raw,want", [('{"level": "noisy"}', "noisy"), ('{"level": "x"}', "normal"), ("壞掉", "normal"),
                                      ("[]", "normal"), (None, "normal")])
def test_saved_level(tmp_path, raw, want):
    if raw is not None:
        (tmp_path / "voice_sensitivity.json").write_text(raw, encoding="utf-8")
    assert sg.saved_level(tmp_path) == want


def test_levels_match_the_hmi_buttons():
    mic = pytest.importorskip("smartnav_hmi.modules.system_control.mic_sensitivity")
    assert {k: v[0] for k, v in mic.LEVELS.items()} == sg.LEVEL_LABELS


# ── 接到辨識節點 ──────────────────────────────────────────
@pytest.fixture
def rec(monkeypatch):
    if importlib.util.find_spec("sherpa_onnx") is None:
        pytest.skip("沒有 sherpa_onnx")
    srn = pytest.importorskip("smartnav_audio.speech_recognizer_node")
    n = object.__new__(srn.SpeechRecognizerNode)
    import threading
    n.logs, n.sent, n.final = [], [], ""
    log = types.SimpleNamespace(info=n.logs.append, warning=n.logs.append, debug=lambda m: None, error=n.logs.append)
    n.get_logger = lambda: log
    n._playing_lock, n.is_playing = threading.Lock(), False
    n.stream = types.SimpleNamespace(accept_waveform=lambda r, a: None, input_finished=lambda: None)
    n.recognizer = types.SimpleNamespace(is_ready=lambda s: False, get_result=lambda s: n.final, is_endpoint=lambda s: False,
                                         create_stream=lambda: n.stream)
    n.sample_rate, n._dbg_enabled, n._stream_samples, n.max_utterance_sec = 16000, False, 0, 0
    n._sherpa_endpoint_ok, n.last_partial_result, n._echo_drops = False, None, 0
    n._convert_simplified_to_traditional = lambda t: t
    n._postprocess = lambda t: t
    n._is_echo = lambda t: False
    n._dump_debug_wav = lambda *a: None
    n.user_text_pub = types.SimpleNamespace(publish=lambda m: n.sent.append(m.data))
    n.partial = []
    n.partial_text_pub = types.SimpleNamespace(publish=lambda m: n.partial.append(m.data))

    def say(text):
        n.final = text
        n.recognize_audio([0.0] * 512, is_final=True)
    n.say = say
    return n


def test_default_level_publishes_everything(rec):
    rec.say("對啊")
    assert rec.sent == ["對啊"]


def test_noisy_level_drops_chat_and_says_so_in_the_log(rec):
    rec._gate_cb(types.SimpleNamespace(data="noisy"))
    for t in ("對啊", "我要開戶", "這個專案", "停下來"):
        rec.say(t)
    assert rec.sent == ["我要開戶", "停下來"]
    assert sum("🚧" in t for t in rec.logs) == 2 and rec._gate_drops == 2


def test_dropped_sentence_clears_the_half_written_text_on_screen(rec):
    """11/30 實車：被擋掉的「WENT是什麼」一直停在對話框，看起來像卡住"""
    rec._gate_cb(types.SimpleNamespace(data="noisy"))
    rec.say("這個專案")
    assert rec.partial == [""] and rec.sent == []
    rec.say("我要開戶")
    assert rec.partial == [""] and rec.sent == ["我要開戶"]      # 有送出的由 HMI 自己清


def test_too_short_or_echo_also_clears_it(rec):
    rec._postprocess = lambda t: None
    rec.say("嗯")
    rec._postprocess, rec._is_echo = (lambda t: t), (lambda t: True)
    rec.say("歡迎光臨")
    assert rec.partial == ["", ""] and rec.sent == []


def test_switching_back_takes_effect_immediately(rec):
    rec._gate_cb(types.SimpleNamespace(data="very_noisy"))
    rec.say("你好")
    rec._gate_cb(types.SimpleNamespace(data="normal"))
    rec.say("你好")
    assert rec.sent == ["你好"]


def test_unknown_level_message_is_ignored(rec):
    rec._gate_cb(types.SimpleNamespace(data="noisy"))
    rec._gate_cb(types.SimpleNamespace(data="???"))
    assert rec._gate_level == "noisy"


GREETING = "王先生貴賓您好，歡迎蒞臨，需要為您帶位到貴賓室嗎"
REPLIES = ["好", "好的", "要", "需要", "可以啊", "麻煩你了", "好帶我去", "不用了", "不要", "沒關係", "對啊"]


@pytest.mark.parametrize("text", REPLIES)
def test_short_answers_pass_only_right_after_the_greeting(rec, text):
    rec.min_text_length, rec.drop_uniform_text, rec.collapse_repeats = 2, True, 0
    rec.echo_filter_sec, rec.mute_during_tts = 0, False
    rec._gate_cb(types.SimpleNamespace(data="very_noisy"))
    rec._tts_cb(types.SimpleNamespace(data=GREETING))
    assert rec._is_offer_reply(text)
    rec.say(text)
    assert rec.sent == [text]
    assert not rec._is_offer_reply(text)


def test_only_the_first_answer_after_the_greeting_passes(rec):
    """11/30 實車：回答過之後又說的「好」被送給模型，回了不相干的話"""
    rec.echo_filter_sec, rec.mute_during_tts = 0, False
    rec._gate_cb(types.SimpleNamespace(data="noisy"))
    rec._tts_cb(types.SimpleNamespace(data=GREETING))
    rec.say("你叫什麼名字")
    rec.say("好的")
    rec.say("好的")
    assert rec.sent == ["你叫什麼名字", "好的"]


def test_visitor_greeting_does_not_open_the_window(rec):
    rec.echo_filter_sec, rec.mute_during_tts = 0, False
    rec._tts_cb(types.SimpleNamespace(data="您好，歡迎光臨智慧銀行，需要協助請跟我說"))
    assert not rec._is_offer_reply("好的")


@pytest.mark.parametrize("text", CHAT)
def test_chat_is_still_ignored_right_after_the_greeting(rec, text):
    """視窗開著也只多放行「只有回答」的句子（「對啊」這種本來就分不出是不是在回答，例外）"""
    rec.echo_filter_sec, rec.mute_during_tts = 0, False
    rec._gate_cb(types.SimpleNamespace(data="noisy"))
    rec._tts_cb(types.SimpleNamespace(data=GREETING))
    rec.say(text)
    assert rec.sent == ([text] if sg.short_reply(text) else [])


def test_few_chat_lines_look_like_an_answer():
    assert [t for t in CHAT if sg.short_reply(t)] == ["對啊", "好的啊", "對對"]


def test_rules_are_the_same_as_the_llm_side():
    nav = pytest.importorskip("smartnav_llm.nav_intent")
    for name in ("_OFFER", "_YES", "_YES_CORE", "_NO", "_HELLO"):
        assert getattr(sg, name).pattern == getattr(nav, name).pattern
    assert sg._PUNCT.pattern == nav._STRIP.pattern and sg.REPLY_MAX_CHARS == nav.REPLY_MAX_CHARS
    for t in REPLIES + CHAT + ASKED + [""]:
        assert sg.short_reply(t) is (nav.reply_to_offer(t) is not None)


def test_single_word_answer_is_not_dropped_as_too_short(rec):
    """「好」只有一個字：平常當雜訊丟，剛問完要留"""
    import importlib
    srn = importlib.import_module("smartnav_audio.speech_recognizer_node")
    rec.min_text_length, rec.drop_uniform_text, rec.collapse_repeats = 2, True, 0
    rec.echo_filter_sec, rec.mute_during_tts = 0, False
    assert srn.SpeechRecognizerNode._postprocess(rec, "好") is None
    rec._tts_cb(types.SimpleNamespace(data=GREETING))
    rec.enable_corrections, rec._hotword_set = False, set()
    assert srn.SpeechRecognizerNode._postprocess(rec, "好") == "好"


assert sys.version_info >= (3, 8)
