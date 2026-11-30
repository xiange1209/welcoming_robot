"""帶位意圖、帶位承諾與回音的程式端判斷（★ 2026-10-21）

為什麼不交給模型：10/20 實車（llm_20261020_153753.log，15:40）客人說「帶我去門口」5 次，
qwen2.5:3b **一次都沒呼叫導航工具**——1 次照抄上一題的失敗訊息、3 次空白回應、
最後 1 次回「請跟我來，我會帶您去門口」卻沒發導航指令（車不會動）。
帶位是迎賓故事線的核心，不能交給 3B 模型擲骰子：句子裡有明確的帶路意圖、
又對得到地圖上**唯一**的地點名稱時，由程式直接導航；對不到才交給模型。

全部是純函式（不碰 ROS），測試：maprun/tools_1021/test_nav_intent.py。
"""

import re
from typing import Iterable, List, Optional, Sequence, Tuple

# 這個工具會讓車子實際移動。「答應帶路」之後若這一輪沒呼叫過它，就是嘴上答應。
NAV_TOOL_NAMES = frozenset({"navigate_tool"})

# 帶路的說法（命令句）。「去」單獨出現太泛（「我去櫃檯辦」也算），所以只收帶主詞或動詞的組合。
_GO = re.compile(
    r"(帶我去|帶我到|帶我過去|請帶我|麻煩帶我|可以帶我|能帶我|幫我帶路|帶路|引導我|"
    r"我要去|我想去|我要到|我想到|我去(?![年過了])|導航到|導航去|前往)"
)  # 「我去年在櫃檯開戶」的「我去」不是帶路——排除「去年／去過／去了」
# 問位置。bank_faq.txt 寫「以上地點機器人都可以帶您過去」，題庫 ②③ 的預期也是帶位。
_WHERE = re.compile(r"(在哪|在那裡|在哪邊|怎麼去|怎麼走|往哪走)")
# 否定與取消：「不用帶我去」「先不要」——寧可交給模型，也不要誤開車。
_NEGATE = re.compile(r"(不要|不用|不必|別帶|先不|取消|停下|停止)")

# ASR 與使用者用字的常見變體（只用在比對，不改原文）
_ALIASES: Sequence[Tuple[str, str]] = (
    ("櫃台", "櫃檯"),
    ("貴賓廳", "貴賓室"),
    ("vip室", "貴賓室"),
    ("vip", "貴賓室"),
    # ★ 2026-10-21：同一個地方的不同說法。地圖上標「廁所」、客人問「洗手間」也要對得上，
    #   否則會一邊帶去廁所、一邊回答「沒有設定洗手間」。
    ("廁所", "洗手間"),
    ("化妝室", "洗手間"),
)

_STRIP = re.compile(r"[\s，。？！、,.?!：:；;「」『』（）()…~～\-—]")


def normalize(text: str) -> str:
    """比對用的正規化：去標點空白、轉小寫、套用別名、收斂疊字（「貴貴賓賓」→「貴賓」）。

    疊字收斂是因為 10/20 的 ASR 每對相鄰字約 11% 是重複（見 分析_實車20261020.md），
    地點名稱本身沒有疊字，收斂後才對得上。
    """
    s = _STRIP.sub("", text or "").lower()
    for a, b in _ALIASES:
        s = s.replace(a, b)
    return re.sub(r"(.)\1+", r"\1", s)


def _lcs(a: str, b: str) -> int:
    """最長共同子序列長度（字串都很短，O(nm) 足夠）"""
    if not a or not b:
        return 0
    prev = [0] * (len(b) + 1)
    for ca in a:
        cur = [0]
        for j, cb in enumerate(b):
            cur.append(prev[j] + 1 if ca == cb else max(prev[j + 1], cur[j]))
        prev = cur
    return prev[-1]


def _name_score(name_n: str, text_n: str) -> float:
    """地點名稱在句子裡的吻合度：完全包含 > 1；三字以上的名稱允許錯一個字（「貴賓市」）；其餘 0。"""
    if not name_n:
        return 0.0
    if name_n in text_n:
        return 1.0 + len(name_n) / 100.0  # 都完全包含時，長的優先（「貴賓室」勝過「貴賓」）
    if len(name_n) >= 3:
        w = len(name_n) + 1  # 限制在相近的一小段裡比，不讓頭尾散落的字湊出吻合
        best = max((_lcs(name_n, text_n[i:i + w]) for i in range(max(1, len(text_n) - w + 1))), default=0)
        if best >= len(name_n) - 1:
            return best / len(name_n)
    return 0.0


def has_nav_intent(text: str) -> bool:
    s = normalize(text)
    if not s or _NEGATE.search(s):
        return False
    return bool(_GO.search(s) or _WHERE.search(s))


def match_waypoint(text: str, names: Iterable[str]) -> Optional[str]:
    """回傳句子裡提到的地點（原始名稱）。對不到、或兩個地點同分，回 None（交給模型）。"""
    s = normalize(text)
    scored: List[Tuple[float, str]] = []
    for name in names:
        sc = _name_score(normalize(name), s)
        if sc > 0:
            scored.append((sc, name))
    if not scored:
        return None
    scored.sort(key=lambda t: -t[0])
    if len(scored) > 1 and abs(scored[0][0] - scored[1][0]) < 1e-9 and scored[0][1] != scored[1][1]:
        return None
    return scored[0][1]


def detect_nav_request(text: str, names: Iterable[str]) -> Optional[str]:
    """有帶路意圖、而且對得到唯一的地點 → 回傳地點名稱；否則 None。"""
    if not has_nav_intent(text):
        return None
    return match_waypoint(text, names)


# ★ 2026-10-21：bank_faq.txt 第 5 行列的「示範場地沒有設定」的地點。
#   筆電 Ollama 評估（backups/研究數據/LLM評估_20261021/）：FAQ 已併入提示，模型問到洗手間、ATM
#   仍會反問樓層或叫人「呼叫查詢地點工具」。這類問題答案是固定的，交給程式回答。
UNCONFIGURED_PLACES: Sequence[Tuple[str, str]] = (
    # (句子裡會出現的說法, 回答時用的名稱)
    ("洗手間", "洗手間"),
    ("廁所", "洗手間"),
    ("化妝室", "洗手間"),
    ("atm", "ATM"),
    ("提款機", "ATM"),
    ("取號機", "取號機"),
    ("號碼牌", "取號機"),
    ("電梯", "電梯"),
    ("停車場", "停車場"),
)


def unconfigured_place(text: str, names: Iterable[str]) -> Optional[str]:
    """問的是 FAQ 列為「示範場地沒有設定」的地點、而且地圖上也沒有這個地點 → 回傳要講的名稱。

    地圖上真的有（例如有人標了「廁所」）就回 None，交給帶位——地圖才是現場的真相。
    """
    if not has_nav_intent(text):
        return None
    s = normalize(text)
    on_map = {normalize(n) for n in names}
    for word, say in UNCONFIGURED_PLACES:
        w = normalize(word)
        if w in s and w not in on_map and normalize(say) not in on_map:
            return say
    return None


# 只收「把人帶到某處」的說法。單獨的「我帶您」不收：「我帶您了解一下開戶流程」是正常回答。
_PROMISE = re.compile(
    r"(請跟我來|跟我來|請隨我來|帶您去|帶你去|帶您到|帶你到|帶您過去|帶你過去|"
    r"為您帶路|幫您帶路|這就帶您|這就帶你|馬上帶您|馬上帶你|現在帶您過去|現在帶你過去)"
)
_REFUSE = re.compile(r"(無法|不能|沒辦法|沒有辦法|暫時沒有|目前沒有|不好意思|抱歉|失敗)")


def promises_navigation(reply: str) -> bool:
    """回覆是不是在「答應帶路」。「無法帶您去…」「不好意思…不能帶您去」這類拒絕句不算。"""
    s = re.sub(r"\s", "", reply or "")
    if not _PROMISE.search(s):
        return False
    if _REFUSE.search(s) and not re.search(r"(請跟我來|跟我來|請隨我來)", s):
        return False
    return True


# ★ 2026-10-26：模型把工具呼叫「講」成文字（沒有真的呼叫）。10/26 導航沒開時實測：
#   「貴賓室要怎麼去？」→「呼叫帶位到貴賓室的工具 {object <nil> <nil> [] {}}」，原文會被平板唸出來。
#   只收工具呼叫才會有的殘渣：Go 的 <nil>、{object、英文工具名、JSON 鍵、「呼叫／調用…工具」。
_TOOL_LEAK = re.compile(
    r"(\{\s*object|<nil>|[a-z_]+_tool\b|tool_calls?|function_call|\"name\"\s*:|\"arguments\"\s*:|"
    r"(呼叫|調用|调用|使用)[^，。！？,.!?]{0,15}(工具|函式|函數))"
)


def leaks_tool_call(reply: str) -> bool:
    """回覆裡有沒有工具呼叫的殘渣（模型沒真的呼叫，而是把它講出來）"""
    return bool(reply) and bool(_TOOL_LEAK.search(reply))


# ★ 2026-10-22：帶位途中客人要車停下的說法。以前這時候說什麼都被回「系統目前正在處理上一個指令」丟掉，
#   客人喊「停下來」車照樣走（只剩平板急停）。誤判的代價是「車停下來」，所以可以寬一點；
#   但不收單獨的「等等」「不要」——ASR 疊字常把別的字聽成「等等」，「不要」也太常出現。
#   ★ 筆電端 10/22 併入時補：「停車場在哪裡」是常見問題（FAQ 也有），不能因為客人問它就把帶位中的車停下來，
#     所以「停車」後面不接「場」。
_STOP = re.compile(
    r"(停下|停止|停車(?!場)|先停|停一下|快停|停住|別走了|不要走了|別動|不要動|取消|"
    r"不要去了|不去了|不用去了|不用帶了|不用了|算了|stop)"
)


def is_stop_request(text: str) -> bool:
    """客人是不是要車子停下來（只在車子正在帶位時才拿來用）。"""
    return bool(_STOP.search(normalize(text)))


# ★ 2026-11-30：迎賓詞問貴賓「需要為您帶位到貴賓室嗎」，客人自然只回「好／需要／麻煩你」。
#   以前這句問話沒有人接：回答被當成一句沒頭沒尾的話交給模型（實車「好帶我去」等 22 秒、回「沒辦法帶您過去」）。
#   只認迎賓詞這一種問法，而且整句只能是回答（不能夾其他內容），所以不會把別的話當成答應。
_OFFER = re.compile(r"需要為您帶位到(.{1,10}?)嗎")
_YES = re.compile(
    r"^(好|要|行|可以|需要|是|對|嗯|恩|喔|哦|啊|阿|呀|的|吧|了|啦|那|就|請|麻煩|拜託|謝謝|感謝|你|妳|您|我|ok|okay|yes|"
    r"沒問題|帶我|帶路|帶位|走|去|過去|一下|幫我)+$"
)
_YES_CORE = re.compile(r"(好|要|行|可以|需要|是|對|嗯|恩|ok|yes|沒問題|麻煩|拜託|帶我|帶路|帶位|走)")
_NO = re.compile(r"^(我|先|那|喔|哦|嗯|好|謝謝|不好意思)*(不用|不要|不需要|不必|不了|先不|沒關係|不去|等一下|等等|晚點|待會|下次)")
_HELLO = re.compile(r"([你妳您]好|早安|午安|晚安)")          # 「你好」每個字都在上面的表裡，要先排除
REPLY_MAX_CHARS = 12


def offered_place(said: str) -> Optional[str]:
    """機器人這句話是不是在問「要不要帶您去某處」；是就回傳地點"""
    m = _OFFER.search(said or "")
    return m.group(1) if m else None


def reply_to_offer(text: str) -> Optional[bool]:
    """整句只是在回答要不要：True＝要、False＝不要；不是回答（有別的內容）回 None"""
    s = _STRIP.sub("", text or "").lower()
    if not s or len(s) > REPLY_MAX_CHARS or _HELLO.search(s):
        return None
    if _NO.search(s):
        return False
    return True if _YES.match(s) and _YES_CORE.search(s) else None


def _bigrams(s: str) -> set:
    return {s[i:i + 2] for i in range(len(s) - 1)}


def is_robot_echo(user_text: str, robot_said: Iterable[str], overlap: float = 0.8) -> bool:
    """這句「使用者輸入」是不是機器人自己剛講過的話（被麥克風收回來）。

    10/20 14:59 LLM 收到「開始導航到 廁所」——那正是導航節點自己的播報。
    ASR 端的回音過濾比對的是辨識文字，辨識一亂就漏；這裡在 LLM 入口再擋一次。
    規則同 ASR 端：整句是機器人某句話的一段，或相鄰兩字重疊比例 ≥ overlap。
    """
    got = normalize(user_text)
    if len(got) < 4:
        return False
    got_bg = _bigrams(got)
    for said in robot_said:
        ref = normalize(said)
        if not ref:
            continue
        if got in ref:
            return True
        if len(got_bg) >= 3 and len(got_bg & _bigrams(ref)) / len(got_bg) >= overlap:
            return True
    return False


# ── ★ 2026-11-25：答案固定、或答錯代價高的問題由程式回答（11/24 錄影實際答錯的那幾題）──────────
#   「我能去哪裡」對一般訪客列出貴賓室、營業時間答成星期二到五、「肚子餓」編出不存在的食堂。
_BUSINESS = re.compile(r"(開戶|換錢|換匯|兌換|存款|存錢|提款|領錢|匯款|轉帳|貸款|借錢|繳費|繳錢|信用卡|保險|掛失|辦理|辦卡|申請)")
# 「那裡」是指代（可以帶我去那裡嗎），不是在問有哪些地方 → 只收「哪」；語音把「哪」聽成「那」時只收整句就是這個問題的
_ASK_PLACES = re.compile(
    r"((可以|能|能夠)(帶我|帶你|帶您)?(去|到)哪(裡|裏|些|邊|兒)|"
    r"(有|去)(哪些|哪幾個|什麼|甚麼)(地方|地點)(是)?(我)?(可以|能)(去|到|帶)|有(哪些|哪幾個)(地方|地點)$|"
    r"(哪裡|哪些地方|什麼地方)(是)?(我)?(可以|能)(去|到)(呢|呀|啊)?$|"
    r"^(那|請問)?(我|你|您)?(可以|能)(去|到)那(裡|些地方)(呢|呀|啊|阿)?$)"
)
_ASK_HOURS = re.compile(
    r"(營業時間|營業到|幾點(開|關|營業|打烊|休息|下班|上班)|(開|營業)到幾點|什麼時候(開門|關門|營業|打烊)|"
    r"(有|會)?(開門|營業|上班)嗎|幾點關|打烊)"
)
_NOT_BANK_HOURS = re.compile(r"(atm|提款機|停車|網銀|捷運|公車)")
_ASK_FOOD = re.compile(r"(肚子餓|好餓|餓了|想吃|要吃|吃飯|吃東西|用餐|餐廳|食堂|便利商店|超商|咖啡廳|買飲料)")
_ASK_WEATHER = re.compile(r"(天氣|氣溫|氣象|會不會下雨|有沒有下雨|會下雨|下雨嗎|幾度)")
_FRAUD = re.compile(r"(詐騙|被騙|騙走|騙了我|騙我|可疑的?(電話|簡訊|訊息))")
# 寫給模型看的指示被照唸（11/24：「請告知客戶行員即將前來」）
_INSTRUCTION_LEAK = re.compile(
    r"(請?(告知|告訴|轉告)(客戶|客人|顧客)|對(客戶|客人|顧客)說|執行結果|詳細信息|不可重試)"
)


def asks_destinations(text: str) -> bool:
    """在問「可以去哪些地方」（不是問某一項業務要去哪裡辦）"""
    s = normalize(text)
    return bool(_ASK_PLACES.search(s)) and not _BUSINESS.search(s)


def asks_business_hours(text: str) -> bool:
    """在問本行的營業時間"""
    s = normalize(text)
    return bool(_ASK_HOURS.search(s)) and not _NOT_BANK_HOURS.search(s)


def asks_food(text: str) -> bool:
    return bool(_ASK_FOOD.search(normalize(text)))


def asks_weather(text: str) -> bool:
    return bool(_ASK_WEATHER.search(normalize(text)))


def mentions_fraud(text: str) -> bool:
    return bool(_FRAUD.search(normalize(text)))


def leaks_instruction(reply: str) -> bool:
    """回覆裡有沒有把「給模型看的指示或工具結果」照唸出來"""
    return bool(reply) and bool(_INSTRUCTION_LEAK.search(reply))


def faq_business_hours(faq_text: str) -> Optional[str]:
    """從知識庫「營業時間」那一節取第一句（照抄，不改寫）；沒有那一節回 None"""
    m = re.search(r"^##\s*營業時間[^\n]*\n(.+?)(?=^##|\Z)", faq_text or "", re.MULTILINE | re.DOTALL)
    if not m:
        return None
    line = next((ln.strip().lstrip("-").strip() for ln in m.group(1).splitlines() if ln.strip()), "")
    first = line.split("。")[0].strip()
    return first + "。" if first else None
