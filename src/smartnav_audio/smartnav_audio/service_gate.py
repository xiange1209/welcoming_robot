"""吵雜現場：語音辨識出來的句子，跟服務有關才往後送，其他當成旁人聊天（★ 2026-11-30 展場）。

為什麼看字、不看音量：11/30 用真的平板量過，同樣的人離 20 公分講話峰值 -1～-12 dBFS、離 1.5 公尺 -6～-16 dBFS，
兩段重疊 —— 平板的自動增益會把遠處的聲音放大，分不出是前面這位還是旁邊的人。
能分的是內容：客人問的是開戶、帶位、幾點；旁人聊的不是。拿真實 log 算（11/30 實驗室旁人聊天 55 句）：
擋掉 52 句，放行的 3 句都是使用者真的在問的；播新聞影片時 5 句全擋，同時間使用者問的一句都沒擋。

  normal      不看內容（跟以前一樣）
  noisy       30 字以內，而且有服務詞，或是簡短的打招呼
  very_noisy  同上，但單純打招呼不算（會場裡「你好」到處都是）

喊停的說法（停下來、取消、不要走了…）任何一段都放行，規則和 smartnav_llm 的 nav_intent.is_stop_request 一致。
只管「用講的」；打字不經過這裡。全部是純函式，測試：test/test_service_gate.py。
"""

import json
import re
from pathlib import Path

LEVEL_LABELS = {"normal": "一般", "noisy": "吵雜", "very_noisy": "很吵"}
# 超過這個長度幾乎都是好幾個人的話黏在一起（今天量到的雜訊句常在 30～80 字，真的問題最長 17 字）
MAX_CHARS = 30
GREET_MAX_CHARS = 8

# 和 nav_intent._STOP 相同（不 import smartnav_llm：語音套件不應該依賴對話套件；測試會比對兩邊一致）
_STOP = re.compile(
    r"(停下|停止|停車(?!場)|先停|停一下|快停|停住|別走了|不要走了|別動|不要動|取消|"
    r"不要去了|不去了|不用去了|不用帶了|不用了|算了|stop)"
)
_GREET = re.compile(r"(你好|您好|哈囉|哈嘍|哈羅|嗨|早安|午安|晚安|\bhello\b|\bhi\b|\bhey\b)")
_TASK = re.compile("|".join((
    # 帶位與地點
    r"帶我|帶路|帶位|貴賓|vip|櫃[檯台臺]|廁所|洗手間|化妝室|大廳|座位|門口|出口|地圖|在哪|哪裡|[在去到]那裡|怎麼走|怎麼去|去哪|電梯|停車場",
    # 時間、天氣
    r"幾點|幾分|幾月|幾號|星期|禮拜幾|日期|天氣|氣溫|營業|開門|關門|打烊",
    # 機器人自己
    r"你是誰|你是什麼|叫什麼|你的名字|(能夠?|會|可以)(幫我|為我)?做什麼|做什麼的|會什麼|提供什麼|什麼服務|哪些服務|服務項目|服務台|"
    r"什麼模型|機器人|自我介紹|誰做的|誰設計|誰開發|笑話",
    # 銀行業務
    r"銀行|開戶|[帳賬]戶|戶頭|存摺|印章|身[分份]證|健保卡|證件|信用卡|金融卡|提款|領錢|存錢|存款|定存|匯款|轉帳|匯率|換錢|換匯|"
    r"美[金元]|日[幣圓元]|歐元|台幣|外幣|貸款|房貸|信貸|借錢|借我錢|繳費|利率|利息|手續費|號碼牌|抽號|取號|叫號|atm|"
    r"理財|基金|保險|網銀|網路銀行|掛失|遺失|[卡摺]掉|[卡摺]不見|專線|客服",
    # 找人、求助
    r"詐騙|被騙|騙走|165|通知|轉達|(可以|能夠?|能不能)幫我|行員|專員|經理|主管|真人|需要幫忙|幫幫我|行動不便|輪椅|救命",
    # 11/24 有人問過、程式有固定答案的
    r"肚子餓|好餓|餓了|用餐|吃飯|餐廳",
)))
_SPACE = re.compile(r"\s+")
# 迎賓詞問「需要為您帶位到貴賓室嗎」之後的回答；四條規則和 smartnav_llm 的 nav_intent 相同（測試比對）
OFFER_SEC = 40.0
_OFFER = re.compile(r"需要為您帶位到(.{1,10}?)嗎")
_YES = re.compile(
    r"^(好|要|行|可以|需要|是|對|嗯|恩|喔|哦|啊|阿|呀|的|吧|了|啦|那|就|請|麻煩|拜託|謝謝|感謝|你|妳|您|我|ok|okay|yes|"
    r"沒問題|帶我|帶路|帶位|走|去|過去|一下|幫我)+$"
)
_YES_CORE = re.compile(r"(好|要|行|可以|需要|是|對|嗯|恩|ok|yes|沒問題|麻煩|拜託|帶我|帶路|帶位|走)")
_NO = re.compile(r"^(我|先|那|喔|哦|嗯|好|謝謝|不好意思)*(不用|不要|不需要|不必|不了|先不|沒關係|不去|等一下|等等|晚點|待會|下次)")
_HELLO = re.compile(r"([你妳您]好|早安|午安|晚安)")          # 「你好」每個字都在上面的表裡，要先排除
REPLY_MAX_CHARS = 12
_PUNCT = re.compile(r"[\s，。？！、,.?!：:；;「」『』（）()…~～\-—]")


def allowed(text: str, level: str) -> bool:
    """這一句要不要往後送。不認得的 level 當成 normal（寧可多送，不要整台沒反應）"""
    if level not in ("noisy", "very_noisy"):
        return True
    low = (text or "").lower()
    s = _SPACE.sub("", low)
    if _STOP.search(s):
        return True
    if not s or len(s) > MAX_CHARS:
        return False
    if _TASK.search(s):
        return True
    return level == "noisy" and len(s) <= GREET_MAX_CHARS and bool(_GREET.search(low) or _GREET.search(s))


def is_offer(said: str) -> bool:
    """機器人這句話是不是在問「要不要帶您去某處」"""
    return bool(_OFFER.search(said or ""))


def short_reply(text: str) -> bool:
    """整句只是在回答要或不要（只在 is_offer 之後 OFFER_SEC 秒內拿來用）"""
    s = _PUNCT.sub("", text or "").lower()
    if not s or len(s) > REPLY_MAX_CHARS or _HELLO.search(s):
        return False
    return bool(_NO.search(s) or (_YES.match(s) and _YES_CORE.search(s)))


def saved_level(home: Path = None) -> str:
    """平板選過的靈敏度（HMI 的 mic_sensitivity.py 寫的）；沒有檔或讀不懂＝一般"""
    path = (home or Path.home() / ".smartnav") / "voice_sensitivity.json"
    try:
        level = json.loads(path.read_text(encoding="utf-8")).get("level")
    except (OSError, ValueError, AttributeError):
        level = None
    return level if level in LEVEL_LABELS else "normal"
