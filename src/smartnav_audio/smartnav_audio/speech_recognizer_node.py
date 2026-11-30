#!/usr/bin/env python3
"""語音辨識節點

使用 sherpa-onnx 實現 ASR
訂閱音訊話題，將音訊轉換為文字
"""

import os
import time
import queue
import threading
import wave
from typing import Optional
from opencc import OpenCC
import numpy as np
import sherpa_onnx

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String, Bool

from smartnav_msgs.msg import AudioData
from smartnav_audio import service_gate
from smartnav_audio.voice_utils import AudioCodec, get_model_path, validate_audio_data


def write_wav_int16(path, audio, sample_rate: int) -> float:
    """★ 2026-10-21：把 float 音訊（-1~1）寫成 16-bit 單聲道 WAV（標準庫 wave），回傳秒數。

    量化與 voice_utils.AudioCodec.encode_pcm_s16le 相同（x32768、四捨五入），
    所以 /audio_in 上的 s16 樣本寫進檔案是逐點相同的 —— 聽到的就是辨識器吃到的。
    超出 ±1 的值先削波：+1.0 -> 32767，不會溢位繞回 -32768 變成爆音。
    """
    pcm = np.nan_to_num(np.asarray(audio, dtype=np.float32).reshape(-1), nan=0.0, posinf=1.0, neginf=-1.0)
    pcm = np.clip(np.round(pcm * 32768.0), -32768.0, 32767.0).astype("<i2")
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(int(sample_rate))
        wf.writeframes(pcm.tobytes())
    return len(pcm) / float(sample_rate)



def drain_batch(q, first, max_chunks):
    """從佇列多取幾塊合成一批（★ 2026-11-24，見 audio_queue_size 的說明）。

    first：已經用 get() 取出的那一塊 (audio, is_final)，不可以是 None。
    只在佇列裡「已經有」的塊才合併（不等待），遇到句尾（is_final）就停在那一塊，
    遇到結束哨兵 None 也停下並回報 stop。
    回傳 (音訊陣列清單, 這批是否句尾, 這次一共取出幾項（task_done 要呼叫幾次）, 是否收到結束哨兵)。
    """
    audio, is_final = first
    parts, taken, stop = [audio], 1, False
    while not is_final and len(parts) < max_chunks:
        try:
            item = q.get_nowait()
        except queue.Empty:
            break
        taken += 1
        if item is None:
            stop = True
            break
        parts.append(item[0])
        is_final = bool(item[1])
    return parts, is_final, taken, stop

class SpeechRecognizerNode(Node):
    """語音辨識節點

    使用 sherpa-onnx 進行 ASR 處理，輸出辨識結果

    Subscriptions:
        /audio_in (smartnav_msgs/AudioData): 音訊數據流

    Publishers:
        /user_text (std_msgs/String): 辨識到的完整文字
        /partial_text (std_msgs/String): 辨識過程中的部分文字
    """

    # 收音靈敏度（service_gate.py），__init__ 會換成平板選過的
    _gate_level = "normal"
    _gate_drops = 0
    _offer_until = 0.0      # 迎賓詞剛問過要不要帶位：這個時刻之前，「好／需要」這種短回答也放行

    def __init__(self):
        """初始化語音辨識節點"""
        super().__init__("speech_recognizer_node")

        # 參數聲明
        self.declare_parameter("sample_rate", 16000)
        self.declare_parameter("num_threads", 4)
        # ★ 2026-10-28：辨識行程的 nice 值（-20~19，越小越優先；0 = 不調整）。
        #   見 __init__ 裡套用處的說明。
        self.declare_parameter(
            "process_nice", -10, ParameterDescriptor(description="辨識行程的 nice 值；0 = 不調整；需要 nice 權限")
        )
        self.declare_parameter("user_text_topic", "/user_text", ParameterDescriptor(description="辨識到的完整文字話題"))
        self.declare_parameter(
            "partial_text_topic", "/partial_text", ParameterDescriptor(description="辨識過程中的部分文字話題")
        )
        self.declare_parameter("audio_topic", "/audio_in", ParameterDescriptor(description="音訊數據流話題"))

        # ── 後處理（2026-08-14 新增）────────────────────────────
        #
        # 使用者實測後的原話：「有時候會抓不到字或是辨識錯誤等等，
        # 它沒有自動修正或是自動刪除」。在這之前，辨識結果是**原封不動**
        # 直接發到 /user_text 的 —— 一個字的雜訊、重複字、同音錯字全部照發。
        #
        # ★ 分工刻意這樣切：
        #   這裡只做「一定是錯的」那種清洗（太短、整句同一個字）；
        #   同音錯字交給 LLM 的系統提示詞用語意判斷（見 system_prompt.txt 第 10 節）。
        #   理由：同音字修正表是**脆的** —— 表越大，把對的改成錯的機會越高，
        #   而且每個新場景都要重寫。LLM 本來就在做語意理解，讓它一併吃掉更穩。
        #   下面的 corrections 只留「銀行情境下幾乎不可能是別的意思」那幾條當保險。
        self.declare_parameter(
            "min_text_length", 2, ParameterDescriptor(description="短於這個字數的最終結果直接丟棄（雜訊）")
        )
        self.declare_parameter(
            "drop_uniform_text", True, ParameterDescriptor(description="整句都是同一個字時丟棄，例如『嗯嗯嗯嗯』")
        )
        self.declare_parameter(
            "collapse_repeats",
            3,
            ParameterDescriptor(
                description="同一個字連續達到這個次數就截短，保留前 N-1 個。"
                "預設 3 = 連三個以上截成兩個（中文疊字合法，兩個要留）；0 = 關閉"
            ),
        )
        self.declare_parameter(
            "enable_corrections", True, ParameterDescriptor(description="是否套用內建的銀行詞彙同音修正表")
        )

        # ── 資源保護（2026-08-14 新增）★ 使用者：「我怕跟他講太多話它會把整機卡死」──
        #
        # 這個擔心是對的，而且**有一個具體的無界成長點**：
        #
        #   `is_final` 是由 voice_trigger 的 VAD 決定的，**不是** sherpa 自己判斷的。
        #   （2026-08-17 起 `is_endpoint()` 已接上，多了一條獨立的斷句路徑，
        #     但它需要**尾隨靜音**才會觸發 —— 持續噪音下一樣不會收句，
        #     所以下面這個時間上限仍然是最後一道防線，不能因為接了端點偵測就拿掉。）
        #   只要 VAD 一直判定「還在講話」（持續噪音、冷氣、人聲背景），
        #   同一個 stream 會一直被餵音訊，**永遠不會 reset**：
        #     - stream 內部的特徵緩衝隨時間線性成長
        #     - modified_beam_search 的假設集合也跟著長
        #   Pi 4 只有 8 GB 而相機＋導航已經吃掉大半，這是真的會撐爆的路徑。
        #
        # 對策：自己計時，超過 max_utterance_sec 就**強制收尾**（把目前結果發出去、
        # 重建 stream）。這同時也修好「一句話講太長就再也不出結果」的體感問題。
        # 20 秒是 sherpa 原本 rule3 的值，沿用它保持一致。
        self.declare_parameter(
            "max_utterance_sec",
            20.0,
            ParameterDescriptor(description="單一語句最長時間，超過就強制收尾並重建 stream（防記憶體無界成長）"),
        )
        # 佇列積壓警告門檻。RTF 實測 0.76，餘裕只有 24%，導航/相機一忙就會
        # 超過 1.0 -> 佇列愈積愈多 -> 延遲愈來愈大，而**這件事原本完全看不見**。
        self.declare_parameter(
            "queue_warn_depth", 20, ParameterDescriptor(description="音訊佇列積壓超過這個數就警告")
        )
        # ★ 2026-11-24：11/24 錄影時「音訊處理佇列已滿」1400～2400 次／半小時（全天 1 萬多次）。
        #   原因：每塊 32 ms 都要做一整套（解碼、端點判斷、取結果、簡轉繁），處理器一忙就追不上，
        #   佇列只有 50 塊（1.6 秒）一下就滿。改成：積壓時一次取多塊合成一段再辨識（固定開銷少很多），
        #   佇列加大吸收觸發瞬間連發的預錄塊。沒有積壓時行為跟以前一樣（一次一塊）。
        self.declare_parameter(
            "audio_queue_size", 150, ParameterDescriptor(description="音訊佇列容量（塊；一塊 32 ms）")
        )
        self.declare_parameter(
            "max_batch_chunks", 16, ParameterDescriptor(description="積壓時一次最多合併幾塊再辨識（1＝不合併）")
        )

        # ── ★★ 2026-08-17（筆電端）：接上 sherpa 自己的端點偵測 ★★ ─────────
        #
        # 在此之前，`enable_endpoint_detection=True` 與那三條 rule 全是**死設定**
        # ——程式從來沒有呼叫過 `recognizer.is_endpoint(stream)`。斷句 100% 由
        # voice_trigger 的 VAD 決定，於是兩個方向都會壞：
        #
        #   VAD 太早收   -> 句子被切一半，漏字
        #   VAD 一直不收 -> 好幾句累積在同一個 stream，解碼結果黏在一起且重複
        #                   （8/17 實機症狀：「你是誰**你誰你好你好**喂」）
        #
        # 現在多一個**獨立**的斷句來源：模型自己聽到足夠的尾隨靜音就收句。
        # 兩者是 **OR**：VAD 說結束仍然算結束，所以這是純粹的增益，不會讓
        # 原本會斷的地方變得不斷。
        #
        # ★ 為什麼 sherpa 這條真的會先觸發：VAD 的 silence_timeout 是 500 ms，
        #   照理說永遠比 rule2 的 1.2 s 早。但實機黏句正好證明**噪音讓 VAD 卡在
        #   「還在講話」**——那正是 sherpa 這條當備援的時機。它看的是自己解碼出
        #   的 blank 幀，不受 VAD 的能量門檻影響。
        # ★ 2026-08-17：模型檔精度。原本寫死 encoder/decoder 用 fp32、只有 joiner 用 int8
        #   —— 把最不影響效能的那塊量化了，最重的 encoder（315 MB fp32）反而沒有。
        #   詳見 _init_sherpa_onnx_asr 的長註解。false = 退回舊行為。
        # ★★ 2026-08-19：機器人「聽到自己講話」的兩種擋法 ★★
        #
        # (A) 硬靜音：TTS 播放期間丟掉所有音訊。有效，但**代價很大** ——
        #     使用者指出的：「VIP 或訪客不一定可以觸發語音輸入」。
        #     機器人講一句 100 字的回覆時客人完全講不了話，體驗很差，
        #     而迎賓場景客人本來就常在機器人講到一半時插話。
        #
        # (B) 文字層回音過濾：照常聽，但辨識出來的字**如果和機器人剛講的話高度重疊
        #     就丟掉**。客人隨時能講話，而機器人自己的聲音進不了 /user_text。
        #
        # 預設走 (B)。(A) 保留成參數 `mute_during_tts`，若實機發現回音過濾
        # 擋不住（例如客人與機器人同時講話產生的混合亂碼），再打開它。
        # ★ 2026-10-21：擋不住的情況出現了 —— 10/20 實車文字層回音過濾 0/2（辨識太亂、比對不上），
        #   LLM 自己跟自己對話。asr_chain.launch.py（平板按鈕與 demo 走的路）改成預設 true
        #   （環境變數 ASR_MUTE_DURING_TTS=false 可退回）。節點本身的預設仍是 False，
        #   ros2 run／run_asr_cc.sh 的行為不變。
        self.declare_parameter(
            "mute_during_tts",
            False,
            ParameterDescriptor(description="TTS 播放期間丟棄音訊。★ 會讓客人無法插話，預設關"),
        )
        self.declare_parameter(
            "echo_filter_sec",
            25.0,
            ParameterDescriptor(description="辨識結果與這麼多秒內機器人講過的話比對，重疊就丟掉；0 = 關閉"),
        )
        self.declare_parameter(
            "echo_overlap_ratio", 0.8, ParameterDescriptor(description="重疊比例門檻。太低會把客人複述的話也丟掉")
        )
        # ★★ 2026-09-18：bigram 抓不到「開頭對、後半爛掉」的回音 ★★
        #
        # 9/17 實驗室實測到的漏網之魚（asr_recognizer.log）：
        #   機器人說：好的請問您遇到了什麼問題或者需要什麼幫助呢
        #   ASR 聽成：好的請問您遇到的什麼工作的那麼睡到
        #   共用 bigram 7/16 = 0.44 < 0.80  ->  判定「不是回音」，送進 LLM
        #
        # 這不是門檻調錯。ASR 把後半段整段聽爛時 bigram 本來就掉得很快，
        # 而調低門檻會把「客人用機器人的詞回答」那類（0.60）一起誤殺，
        # 正是 8/20 換成 bigram 要解決的問題。兩者無法用同一個門檻分開。
        #
        # 但**開頭**幾乎不爛：上例前 7 字逐字相同。原因是 TTS 一出聲麥克風
        # 立刻收到最乾淨的一段，之後才被自身殘響與 VAD 切段拖垮。
        # 所以補一條獨立規則：共同前綴夠長就算回音。
        #
        # 為什麼安全（人開口的方式跟複誦不一樣）：
        #   機器人「請問您要辦理什麼業務呢」/ 客人「我要辦理業務」-> 共同前綴 0
        #   機器人「您好歡迎光臨」        / 客人「您好我要開戶」-> 共同前綴 2
        # 客人幾乎不會連續 6 個字複製機器人的句首。設 0 可關閉本規則。
        self.declare_parameter(
            "echo_prefix_chars",
            6,
            ParameterDescriptor(
                description="與機器人剛講的話共同前綴達這麼多字就算回音（抓 ASR 聽爛後半段的情況）；0 = 關閉"
            ),
        )

        # ★ 2026-09-18：模型路徑可覆寫。留空 = 走預設搜尋順序
        #   （SMARTNAV_AUDIO_MODELS_DIR -> 套件 share 的 models/asr -> 功能包原始碼的 models/asr）。
        #   9/17 現場靠在 install/ 底下手動做軟連結才跑起來，
        #   而 install/ 會被下一次 colcon build 清掉 —— 這個參數就是那個臨時解的正式版。
        self.declare_parameter(
            "asr_model_dir",
            "",
            ParameterDescriptor(description="ASR 模型目錄，留空則自動搜尋（見 voice_utils.get_model_path）"),
        )

        self.declare_parameter(
            "prefer_int8_model",
            True,
            ParameterDescriptor(description="模型檔有 .int8 版就優先載入（只套用到 int8_components 列出的元件）"),
        )
        # ★★ 2026-10-22：decoder 不可以用 int8 ★★
        #   同一批合成語音（asr_cer 的 10 句 × 2 位 TTS 語者）、同一套解碼設定，只換模型檔精度：
        #       全 int8（8/17 起的現況）            CER 80.9%  RTF 0.43  ← 大量疊字（「逛逛逛逛」「朋友朋友」）與句首錯
        #       encoder int8＋decoder fp32＋joiner int8  CER 21.7%  RTF 0.41
        #       encoder int8＋decoder int8＋joiner fp32  CER 84.9%
        #       全 fp32                               CER 27.0%  RTF 0.62
        #   壞的是 decoder（14 MB、運算量很小），換回 fp32 幾乎不花 CPU。
        #   10/20 實車的疊字（每對相鄰字約 11% 重複）與句首錯，跟這裡 int8 decoder 的錯誤型態一模一樣。
        #   工具與數據：~/maprun/tools_1020/asr_bench.py、verify_out/asr_int8_20261022/。
        self.declare_parameter(
            "int8_components",
            "encoder,joiner",
            ParameterDescriptor(description="哪些元件用 int8（逗號分隔：encoder,decoder,joiner）。decoder 用 int8 會讓 CER 從約 22% 變約 81%"),
        )

        self.declare_parameter(
            "use_sherpa_endpoint",
            True,
            ParameterDescriptor(description="除了 VAD 之外，也讓 sherpa 自己判斷句尾（OR 關係）"),
        )
        # ★ 這三個值在接上 is_endpoint() 之後**才開始真的有作用**。
        #   （舊註解寫「調這幾個數字會白調」——那在 2026-08-17 之前是對的，現在不是了。）
        self.declare_parameter(
            "rule1_min_trailing_silence", 2.4, ParameterDescriptor(description="還沒解出任何字時，靜音多久算句尾（秒）")
        )
        self.declare_parameter(
            "rule2_min_trailing_silence",
            1.2,
            ParameterDescriptor(description="★ 已經解出字之後，靜音多久算句尾（秒）—— 這條最常觸發"),
        )
        self.declare_parameter(
            "rule3_min_utterance_length",
            20.0,
            ParameterDescriptor(description="單句長度上限（秒），與 max_utterance_sec 對齊"),
        )

        # ── 熱詞（contextual biasing）：專治同音錯字，見 _init_sherpa_onnx_asr ──
        self.declare_parameter(
            "hotwords_file",
            "",
            ParameterDescriptor(description="熱詞檔路徑；留空會自動找模型目錄或 config/hotwords.txt"),
        )
        self.declare_parameter(
            "hotwords_score", 1.8, ParameterDescriptor(description="熱詞加分權重。太高會讓模型把不相干的話也扭曲成熱詞")
        )
        self.declare_parameter(
            "max_active_paths",
            4,
            ParameterDescriptor(
                description="beam 寬度。調大較準但較慢 —— 實測 RTF 已經 0.76，"
                "只剩 24% 餘裕，調到 8 很可能讓佇列積壓，先確認 CPU 有空再動"
            ),
        )

        # ── ★★ 2026-10-21：除錯錄音 —— 把每一段送進辨識器的音訊原樣存成 WAV ★★ ──
        #
        # 10/20 實車 10 句參考稿、單一說話者，五輪 CER 42.1~51.3%：
        #   句首 2 字錯誤率 68.8% vs 句尾 2 字 33.3%（48 句）；疊字（「信信用卡」「在在哪裡」）遍布整句。
        # voice_trigger 觸發那一塊被送兩次已修，但那只解釋得了段首 ——
        # 其他位置每對相鄰字仍有 11.0% 疊字。是收音（溢位丟塊、重複塊）還是解碼器，
        # 只看文字分不出來，要拿「辨識器實際吃到的音訊」對照著聽。
        #
        # 每次重設 stream（VAD 斷句、sherpa 端點斷句）寫一個檔，**沒有辨識結果也寫**——
        # 被吞掉的句子最需要聽。目錄裡 asr_*.wav 達到上限就停止再寫（只 log 一次），**絕不刪檔**。
        # 預設關；asr_chain.launch.py 用環境變數 ASR_DEBUG_WAV_DIR 打開。
        self.declare_parameter(
            "debug_wav_dir", "", ParameterDescriptor(description="除錯錄音目錄；空字串 = 關閉")
        )
        self.declare_parameter(
            "debug_wav_max_files",
            1000,
            ParameterDescriptor(description="目錄裡的 asr_*.wav 達到這個數就停止再寫（不會刪任何檔）"),
        )

        self.max_utterance_sec = self.get_parameter("max_utterance_sec").get_parameter_value().double_value
        self.queue_warn_depth = self.get_parameter("queue_warn_depth").get_parameter_value().integer_value
        self.audio_queue_size = max(10, int(self.get_parameter("audio_queue_size").value))
        self.max_batch_chunks = max(1, int(self.get_parameter("max_batch_chunks").value))
        self._stream_samples = 0  # 目前這個 stream 已經吃進多少取樣點
        self._queue_warned = False

        # 端點偵測（2026-08-17）。★ `_sherpa_endpoint_ok` 是**執行期**的能力旗標：
        # 舊版 sherpa-onnx 沒有 `is_endpoint()`，第一次呼叫失敗就永久退回純 VAD 斷句，
        # 只警告一次。絕對不能讓「多一個斷句來源」這種增益功能害整個辨識掛掉。
        self.mute_during_tts = self.get_parameter("mute_during_tts").get_parameter_value().bool_value
        self.echo_filter_sec = self.get_parameter("echo_filter_sec").get_parameter_value().double_value
        self.echo_overlap = self.get_parameter("echo_overlap_ratio").get_parameter_value().double_value
        self.echo_prefix_chars = int(self.get_parameter("echo_prefix_chars").get_parameter_value().integer_value)
        self._robot_said = []  # [(時刻, 正規化後的字串)]
        self._echo_drops = 0
        self.prefer_int8_model = self.get_parameter("prefer_int8_model").get_parameter_value().bool_value
        self.int8_components = {
            c.strip()
            for c in self.get_parameter("int8_components").get_parameter_value().string_value.split(",")
            if c.strip()
        }
        self.use_sherpa_endpoint = self.get_parameter("use_sherpa_endpoint").get_parameter_value().bool_value
        self.rule1_min_trailing_silence = (
            self.get_parameter("rule1_min_trailing_silence").get_parameter_value().double_value
        )
        self.rule2_min_trailing_silence = (
            self.get_parameter("rule2_min_trailing_silence").get_parameter_value().double_value
        )
        self.rule3_min_utterance_length = (
            self.get_parameter("rule3_min_utterance_length").get_parameter_value().double_value
        )
        self._sherpa_endpoint_ok = self.use_sherpa_endpoint
        self._endpoint_hits = 0  # sherpa 斷了幾句（VAD 沒斷的那些）

        self.min_text_length = self.get_parameter("min_text_length").get_parameter_value().integer_value
        self.drop_uniform_text = self.get_parameter("drop_uniform_text").get_parameter_value().bool_value
        self.collapse_repeats = self.get_parameter("collapse_repeats").get_parameter_value().integer_value
        self.enable_corrections = self.get_parameter("enable_corrections").get_parameter_value().bool_value

        # 參數獲取
        self.sample_rate = self.get_parameter("sample_rate").get_parameter_value().integer_value
        self.num_threads = self.get_parameter("num_threads").get_parameter_value().integer_value
        self._apply_process_nice(self.get_parameter("process_nice").get_parameter_value().integer_value)
        self.user_text_topic = self.get_parameter("user_text_topic").get_parameter_value().string_value
        self.partial_text_topic = self.get_parameter("partial_text_topic").get_parameter_value().string_value
        audio_topic = self.get_parameter("audio_topic").get_parameter_value().string_value

        # ★ 2026-10-21：除錯錄音（說明見參數宣告處）。一定要在背景辨識執行緒啟動之前建好。
        self._dbg_chunks = []  # 目前這個 stream 從上次重設到現在吃進去的音訊
        self._dbg_enabled = False
        self._dbg_count = 0
        self.debug_wav_dir = os.path.expanduser(
            self.get_parameter("debug_wav_dir").get_parameter_value().string_value.strip()
        )
        self.debug_wav_max_files = self.get_parameter("debug_wav_max_files").get_parameter_value().integer_value
        if self.debug_wav_dir:
            try:
                os.makedirs(self.debug_wav_dir, exist_ok=True)
                # 上限算整個目錄：重開語音鏈不會每次又多寫一輪
                self._dbg_count = sum(
                    1 for f in os.listdir(self.debug_wav_dir) if f.startswith("asr_") and f.endswith(".wav")
                )
                if self._dbg_count >= self.debug_wav_max_files:
                    self.get_logger().warning(
                        f"🎙 除錯錄音目錄已有 {self._dbg_count} 個檔（上限 {self.debug_wav_max_files}），本次不錄。"
                        f"不會刪任何檔；要錄請換目錄或把舊檔搬走：{self.debug_wav_dir}"
                    )
                else:
                    self._dbg_enabled = True
                    self.get_logger().info(
                        f"🎙 除錯錄音已開啟：{self.debug_wav_dir}"
                        f"（目錄已有 {self._dbg_count} 個，上限 {self.debug_wav_max_files}）"
                    )
            except OSError as e:
                self.get_logger().warning(f"除錯錄音目錄無法使用，本次不錄（辨識不受影響）: {e}")

        # 初始化 OpenCC 轉換器 (簡體中文 -> 繁體中文)
        self.opencc = None
        try:
            # 2026-08-14：這裡原本寫 "s2twp.json"，但這版 opencc 會自己補上 .json 副檔名，
            # 變成找 s2twp.json.json → 初始化失敗被 except 吃掉，辨識結果就一直是簡體。
            # smartnav_llm/llm_service_node.py 用的是不帶副檔名的 "s2twp"，這裡對齊它。
            self.opencc = OpenCC("s2twp")  # 簡體 -> 繁體
            self.get_logger().info("OpenCC 轉換器已初始化")
        except Exception as e:
            self.get_logger().warning(f"OpenCC 初始化失敗: {e}")

        # 初始化 sherpa-onnx ASR 模型
        self.recognizer = None
        self.stream = None
        self._init_sherpa_onnx_asr()

        # 追蹤上一次發佈的部分結果，避免發佈重複的結果
        self.last_partial_result = None

        # 多線程處理隊列
        self.audio_queue = queue.Queue(maxsize=self.audio_queue_size)
        self.is_running = True
        self.worker_thread = threading.Thread(target=self._process_audio_queue, daemon=True)
        self.worker_thread.start()

        # ★★ 2026-08-19：接上 TTS 靜音 —— 這個旗標原本是死碼 ★★
        #
        # `is_playing` 只在這裡被設成 False，**全檔沒有任何地方設成 True**，
        # 所以第 470/507 行那兩道防護從來沒生效過。實機症狀：
        # 機器人講完迎賓詞，自己的聲音被麥克風收回去、被辨識成使用者輸入，
        # 於是對話變得很亂（使用者原話：「他會辨識到自己朗讀的話導致會很亂」）。
        #
        # 訂 /speech_text（TTS 的入口）當作「開始講話」的訊號，
        # 依字數估播放時間再自動解除。★ 用估計而不是等 TTS 回報結束，
        # 是因為 TTS 端沒有發布「講完了」的話題 —— 加一個新話題要動兩個包，
        # 而估計已經夠用（寧可多靜音一點，也不要把自己的聲音當成使用者輸入）。
        self.is_playing = False
        self._playing_until = 0.0
        self._playing_lock = threading.Lock()
        # ★ 這個訂閱一定要**在 `_playing_lock` 建立之後**才註冊。
        #   原本寫在參數區（第 163 行附近），而 lock 在這裡才建立。
        #   今天不會炸是因為 rclpy 要 spin 起來才會派送回呼，而 spin 在
        #   __init__ 之後；但只要有人把節點改成建構期就 spin（例如加進
        #   已在跑的 executor），`_tts_cb` 就會 AttributeError。
        #   這種順序相依是隱形的，順手排掉。
        self.create_subscription(String, "speech_text", self._tts_cb, 10)

        # ★ 2026-11-30：收音靈敏度（平板快捷鈕，HMI 的 mic_sensitivity.py 用 latched 話題廣播）。
        #   先讀檔再訂閱：全開時 DDS 配對可能要好幾秒，這段時間也要照平板選過的做。
        self._gate_level = service_gate.saved_level()
        self._gate_drops = 0
        self.create_subscription(
            String,
            "voice_sensitivity",
            self._gate_cb,
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
            ),
        )
        if self._gate_level != "normal":
            self._gate_announce()

        self.callback_group = ReentrantCallbackGroup()

        # QoS 設定
        # ★★ 2026-10-28：depth 5 -> 40（跟 voice_trigger_node 一起改，說明在那邊）★★
        #   觸發瞬間會連發 15 塊預錄；depth 5 時句首被 DDS 靜默丟掉，這裡的「佇列已滿」計數也看不到。
        audio_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=40,
        )
        # ★★ 2026-08-20：durability 從 TRANSIENT_LOCAL 改回 VOLATILE ★★
        #
        # 這裡原本要 TRANSIENT_LOCAL，而 playback_status 有兩個發布端：
        #   voice_playback_node:81   TRANSIENT_LOCAL（車上喇叭；車上沒喇叭，不會跑）
        #   hmi_server_node:1043     VOLATILE（★ 平板 TTS 真訊號，唯一會跑的那個）
        #
        # DDS 規則是「發布端提供的必須 >= 訂閱端要求的」，所以
        # VOLATILE 發布端配 TRANSIENT_LOCAL 訂閱端 -> **完全不連線**，
        # 而且不會報錯，只是永遠收不到 —— 8/19 加的整套「平板 TTS 真訊號」
        # 其實一則都沒送到過。
        #
        # 改成 VOLATILE 對兩個發布端都相容（TRANSIENT_LOCAL 發布端 > VOLATILE 訂閱端）。
        # ★ 而且 VOLATILE 才是對的語意：這是**狀態訊號**，晚加入的訂閱者
        #   不該收到一則歷史的 True 然後當場靜音。
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # 訂閱器
        self.audio_sub = self.create_subscription(
            AudioData,
            audio_topic,
            self._audio_callback,
            audio_qos,
            callback_group=self.callback_group,
        )

        # 發佈器
        self.user_text_pub = self.create_publisher(String, self.user_text_topic, 10)
        self.partial_text_pub = self.create_publisher(String, self.partial_text_topic, 10)
        # 訂閱器
        self.playback_status_sub = self.create_subscription(
            Bool,
            "playback_status",
            self._playback_status_callback,
            status_qos,
            callback_group=self.callback_group,
        )

        # ★★ 2026-08-20：靜音到期必須由計時器解除，不能靠音訊佇列 ★★
        #
        # `_tts_expire()` 原本只在 `_process_audio_queue` 從佇列取到東西之後才呼叫。
        # 但 `_audio_callback` 在 `is_playing` 為真時**直接 return，不入佇列**，
        # 於是佇列很快見底 -> `get(timeout=0.5)` 丟 queue.Empty -> `continue`
        # -> **永遠走不到 `_tts_expire()`**。
        #
        # 後果：只要 is_playing 曾經為真而解除訊號沒來（平板中途關分頁、
        # onend 沒送出），ASR 就**永久聾**，而且外觀跟麥克風壞掉一模一樣。
        # 天花板 TTS_MAX_MUTE_SEC 形同虛設 —— 它要有人去比對才會生效。
        #
        # 現在多一條獨立計時器，不管佇列有沒有東西都會到期解除。
        self._tts_expire_timer = self.create_timer(0.2, self._tts_expire, callback_group=self.callback_group)

        self.get_logger().info("✓ 語音辨識節點已初始化")
        self.get_logger().info(f"  訂閱話題: {audio_topic}")
        self.get_logger().info(f"  發布話題: {self.user_text_topic}")
        self.get_logger().info(f"  發布話題: {self.partial_text_topic}")
        self.get_logger().info(f"  採樣率: {self.sample_rate} Hz")

    def _init_sherpa_onnx_asr(self) -> None:
        """初始化 sherpa-onnx ASR 模型

        載入 ASR 模型檔案並創建語音辨識流
        """
        try:
            # 使用本地 ASR 模型
            # ★ 2026-09-18：加上可覆寫路徑（見 voice_utils.get_model_path 的說明）。
            #   參數留空時走 share -> 功能包原始碼 models/asr 的搜尋順序。
            asr_model_dir = get_model_path(
                "asr",
                override=self.get_parameter("asr_model_dir").get_parameter_value().string_value,
                logger=self.get_logger(),
            )
            if asr_model_dir:
                # ★★ 2026-08-17：優先載入 int8 版本 ★★
                #
                # 原本寫死成 encoder/decoder 用 fp32、**只有 joiner 用 int8**：
                #
                #     encoder-epoch-99-avg-1.onnx        fp32  315 MB   ← 幾乎全部的運算量
                #     decoder-epoch-99-avg-1.onnx        fp32   14 MB
                #     joiner-epoch-99-avg-1.int8.onnx    int8  3.1 MB   ← 最小、最不影響效能的那塊
                #
                # 這個組合看起來是意外：**把最不重要的那塊量化了，最重的那塊留在全精度**。
                # sherpa-onnx 官方對資源受限裝置的建議就是全部用 int8
                # （encoder int8 版是 174 MB，比 fp32 小 45%）。
                #
                # 為什麼這件事重要：實測 RTF **0.76**、餘裕只剩 24%，
                # 相機一開就把佇列塞爆（「音訊處理佇列已滿」1405 筆）。
                # encoder 量化是**不換模型、不掉準確率等級**就能拿到的效能，
                # 在 Cortex-A72 上 int8 走 NEON dot-product 路徑，
                # 【推論】約 1.5~2 倍——這比換任何模型都便宜。
                #
                # ⚠ 仍然是【推論】，上機要用 8/18 驗證清單段九實測 RTF 對照。
                # 想退回舊行為（例如懷疑準確率掉了）：`-p prefer_int8_model:=false`
                def _pick(stem, component):
                    """同一個 stem 有 int8 就用 int8（限 int8_components 列出的元件），沒有就退回 fp32。

                    ★ 刻意不加 `-> Path` 型別標註：這個檔沒有 `from pathlib import Path`
                      （`asr_model_dir` 是 `get_model_path()` 回傳的），
                      標註會在 def 當下就 NameError。
                    """
                    if self.prefer_int8_model and component in self.int8_components:
                        cand = asr_model_dir / f"{stem}.int8.onnx"
                        if cand.exists():
                            return cand
                    return asr_model_dir / f"{stem}.onnx"

                encoder_file = _pick("encoder-epoch-99-avg-1", "encoder")
                decoder_file = _pick("decoder-epoch-99-avg-1", "decoder")
                joiner_file = _pick("joiner-epoch-99-avg-1", "joiner")
                tokens_file = asr_model_dir / "tokens.txt"

                if not all(f.exists() for f in [encoder_file, decoder_file, joiner_file, tokens_file]):
                    self.get_logger().warning(f"ASR 模型文件不完整: {asr_model_dir}")
                    return

                self.get_logger().info(f"載入 ASR 模型: {asr_model_dir}")
                # ★ 逐檔印出精度與大小。這是唯一能證明「int8 真的生效」的憑據——
                #   `ros2 param get` 只會告訴你參數是 true，不會告訴你檔案存不存在。
                for label, f in (("encoder", encoder_file), ("decoder", decoder_file), ("joiner", joiner_file)):
                    prec = "int8" if ".int8." in f.name else "fp32"
                    self.get_logger().info(f"    {label}: {prec}  {f.stat().st_size / 1024 / 1024:.0f} MB  ({f.name})")

                # ★★ 2026-08-14：啟用熱詞（contextual biasing）★★
                #
                # 使用者回報「辨識錯誤」，而中文 ASR 的錯幾乎都是**同音字**
                # （開護/開戶、帶款/貸款、題款/提款）。熱詞就是為這件事設計的：
                # 解碼時對清單裡的詞加分，讓同音候選裡的正確那個勝出。
                #
                # ★ 前提條件本來就已經滿足：熱詞只在 decoding_method 為
                #   "modified_beam_search" 時有效，而這裡本來就是。
                #   （greedy_search 用不了 —— 它每步只留一個候選，沒有東西可以加分。）
                #
                # 檔案格式：一行一個詞，字與字之間空一格（char-based 中文模型的
                # token 就是單字）。詞尾可加 `:分數` 覆寫個別權重。
                # 預設檔在 smartnav_audio/config/hotwords.txt。
                #
                # ⚠ hotwords_score 不要調太高：分數過大會讓模型「聽到什麼都往
                #   熱詞靠」，把不相干的句子也扭曲成銀行詞彙。1.5~2.0 是常用區間，
                #   這裡取 1.8。調高之前先確認錯的真的是同音字而不是漏字。
                hot_file = self.get_parameter("hotwords_file").get_parameter_value().string_value
                hot_score = self.get_parameter("hotwords_score").get_parameter_value().double_value
                if not hot_file:
                    # asr_model_dir = <share>/smartnav_audio/models/asr
                    #   .parent        -> models/
                    #   .parent.parent -> <share>/smartnav_audio/
                    # ★ 不要用 get_model_path("config") —— 那個函式一律接在
                    #   models/ 底下，會解析成 models/config（不存在）。
                    share_dir = asr_model_dir.parent.parent
                    for cand in (
                        share_dir / "config" / "hotwords.txt",
                        asr_model_dir.parent / "hotwords.txt",
                        asr_model_dir / "hotwords.txt",
                    ):
                        if cand.exists():
                            hot_file = str(cand)
                            break

                kwargs = dict(
                    tokens=str(tokens_file),
                    encoder=str(encoder_file),
                    decoder=str(decoder_file),
                    joiner=str(joiner_file),
                    num_threads=self.num_threads,
                    sample_rate=self.sample_rate,
                    feature_dim=80,
                    decoding_method="modified_beam_search",
                    max_active_paths=self.get_parameter("max_active_paths").get_parameter_value().integer_value,
                    # ★ 2026-08-17 起這三條 rule **會真的生效**了 —— `recognize_audio()`
                    #   已接上 `recognizer.is_endpoint(stream)`。在那之前它們是死設定，
                    #   斷句 100% 由 voice_trigger 的 VAD（silence_timeout 500 ms）決定。
                    #   現在兩個來源是 OR：誰先判定句尾就誰收句。
                    #   ⚠ 調小 rule2 會讓 sherpa 變成主要斷句者、回應更快但更容易切斷
                    #     講話中間的停頓；調大則退回幾乎全由 VAD 決定。
                    enable_endpoint_detection=True,
                    rule1_min_trailing_silence=self.rule1_min_trailing_silence,
                    rule2_min_trailing_silence=self.rule2_min_trailing_silence,
                    rule3_min_utterance_length=self.rule3_min_utterance_length,
                )

                # ★★ 2026-08-17：sherpa-onnx **不會**忽略 `#` 註解行 ★★
                #
                # hotwords.txt 原本的檔頭註解寫「以 # 開頭的行與空行會被 sherpa-onnx
                # 忽略」，**那是錯的**。它逐行解析，而說明格式用的範例
                # 「詞尾可加 `:分數`，例如 `貴 賓 室 :2.5`」本身就在註解裡，
                # 於是解析器拿 `:2.5` 去 std::stof 而丟出例外：
                #
                #     熱詞載入失敗（沿用無熱詞模式，辨識仍可用）: stof
                #
                # 因為有 try/except 退回無熱詞模式，**辨識照常運作、只是熱詞從沒生效**
                # —— 8/17 實機把「櫃檯」認成「貴」「貴臺」，正是熱詞要治的病。
                # ★ 這種「功能靜默失效但系統看起來正常」是這個專案最常見的失敗型態。
                #
                # 解法：餵給 sherpa 之前先濾掉註解與空行，寫成暫存檔。
                # 這樣原檔可以保留給人看的說明，又不會炸。
                if hot_file:
                    try:
                        import tempfile

                        clean = []
                        # ★ 這個檔案沒有 import pathlib，用內建 open 就好
                        with open(hot_file, "r", encoding="utf-8") as _hf:
                            _lines = _hf.read().splitlines()
                        for raw in _lines:
                            line = raw.strip()
                            if line and not line.startswith("#"):
                                clean.append(line)
                        if clean:
                            tf = tempfile.NamedTemporaryFile(mode="w", suffix=".txt", delete=False, encoding="utf-8")
                            tf.write("\n".join(clean) + "\n")
                            tf.close()
                            self._hotwords_clean = tf.name  # 保留參考，避免被 GC
                            # ★★ 2026-08-19：另存一份「繁體、去空白」的熱詞供後處理用 ★★
                            # 熱詞檔是**簡體且字間有空白**（sherpa 要求的格式），
                            # 而 _postprocess 拿到的是 opencc 轉過的**繁體連續文字**。
                            # 要用熱詞當「這個疊字是不是錯的」的判準，就得先對齊這兩點。
                            _hw = set()
                            for _w in clean:
                                _t = _w.split(":")[0].replace(" ", "")
                                if self.opencc is not None:
                                    try:
                                        _t = self.opencc.convert(_t)
                                    except Exception:
                                        pass
                                if len(_t) >= 2:
                                    _hw.add(_t)
                            self._hotword_set = _hw
                            # ★ 一定要印出來：這個集合是「疊字摺疊（熱詞變體）」的唯一依據，
                            #   空的話那條規則會完全不作用**而且不報錯**。
                            self.get_logger().info(f"  後處理用的熱詞集合：{len(_hw)} 個" f"（範例 {sorted(_hw)[:4]}）")
                            self.get_logger().info(f"熱詞檔已濾除註解：{len(clean)} 個詞（原檔 {hot_file}）")
                            hot_file = tf.name
                        else:
                            self.get_logger().warning(f"熱詞檔濾除註解後是空的：{hot_file}")
                            hot_file = ""
                    except Exception as e:  # noqa: BLE001
                        self.get_logger().warning(f"熱詞檔前處理失敗，改用原檔: {e}")

                recognizer = None
                if hot_file:
                    try:
                        recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(
                            hotwords_file=hot_file, hotwords_score=hot_score, **kwargs
                        )
                        self.get_logger().info(f"✓ 熱詞已啟用：{hot_file}（score {hot_score:.1f}）")
                    except Exception as e:  # noqa: BLE001
                        # 不同 sherpa-onnx 版本的參數名不一定相同。熱詞是加分項，
                        # 不能因為它讓整個 ASR 起不來 —— 退回沒有熱詞的版本。
                        self.get_logger().warning(f"熱詞載入失敗（沿用無熱詞模式，辨識仍可用）: {e}")
                        recognizer = None
                if recognizer is None:
                    recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(**kwargs)
                    if not hot_file:
                        self.get_logger().info("未提供熱詞檔（hotwords_file），跳過熱詞")

                self.recognizer = recognizer
                self.stream = recognizer.create_stream()
            else:
                # ★★ 2026-09-18：warning -> error ★★
                # 原本只印一行 warning 就繼續，`self.recognizer` 留在 None。
                # 節點照樣啟動、照樣訂閱 /audio_in、**永遠不吐辨識結果**，
                # 而 9/17 現場花了很久才發現是模型沒載入而不是麥克風有問題。
                # get_model_path 已經把找過的路徑清單印出來了，這裡補一句後果。
                self.get_logger().error(
                    "✗ ASR 模型未載入 —— 本節點會正常運行但**永遠不會輸出辨識結果**。"
                    "請依上面的路徑清單確認模型位置，或設定 asr_model_dir 參數。"
                )
        except Exception as e:
            self.get_logger().error(f"初始化 ASR 模型失敗: {e}")

    def _apply_process_nice(self, nice: int) -> None:
        """把辨識的 CPU 優先級調得比背景的相機、導航高（nice 越小越優先）

        ★ 2026-10-28：實測辨識會「趕不上即時」。Pi 4 只有 4 顆核心，相機、影像壓縮、HMI、
          導航全擠在一起（load average 16~19）；辨識本來 RTF 就有 0.76，被搶走一點就大於 1，
          音訊佇列塞滿、丟塊，輕則漏字、重則整句沒有結果。
        Linux 的 setpriority 只作用在呼叫的那條執行緒，之後建立的執行緒才繼承 —— 所以要在
        建立辨識執行緒、載入 onnxruntime 之前呼叫（見 __init__ 的位置）。
        用 nice 而不是即時排程：辨識是長時間吃滿 CPU 的運算，用 SCHED_FIFO 會把其他節點餓死。
        權限來自 /etc/security/limits.d/99-ros-realtime.conf（nice -19）；失敗只警告一次。
        """
        if nice == 0:
            return
        try:
            os.setpriority(os.PRIO_PROCESS, 0, int(nice))
            self.get_logger().info(f"✓ 辨識行程 nice={os.getpriority(os.PRIO_PROCESS, 0)}（優先於背景節點）")
        except (AttributeError, PermissionError, OSError) as exc:
            self.get_logger().warning(f"無法調整辨識行程優先級（{exc}）——CPU 吃緊時辨識可能趕不上即時")

    def _is_offer_reply(self, text: str) -> bool:
        """迎賓詞剛問過「需要為您帶位到○○嗎」，而這一句只是在回答要不要"""
        return time.monotonic() < self._offer_until and service_gate.short_reply(text)

    def _gate_announce(self) -> None:
        label = service_gate.LEVEL_LABELS[self._gate_level]
        what = "什麼都往後送" if self._gate_level == "normal" else "只理會跟服務有關的句子（喊停一律放行）"
        self.get_logger().info(f"收音「{label}」：{what}")

    def _gate_cb(self, msg: String) -> None:
        level = msg.data.strip()
        if level in service_gate.LEVEL_LABELS and level != self._gate_level:
            self._gate_level = level
            self._gate_announce()

    def _audio_callback(self, msg: AudioData) -> None:
        """音訊話題回呼函數

        Args:
            msg: 音訊訊息
        """
        with self._playing_lock:
            if self.is_playing:
                return

        try:
            # 驗證採樣率
            if msg.sample_rate != self.sample_rate:
                self.get_logger().error(f"採樣率不匹配: 期望 {self.sample_rate} Hz，收到 {msg.sample_rate} Hz")
                return

            # 解碼音訊數據
            audio = self._decode_audio(msg)
            if audio is None or len(audio) == 0:
                return

            # 進行語音辨識
            self.audio_queue.put_nowait((audio, msg.is_final))
        except queue.Full:
            if msg.is_final:
                # ★ 2026-10-28：句尾標記不能丟。佇列滿時 put_nowait 丟掉的是「最新」那塊，
                #   而 is_final 與結尾的靜音塊正好是最後才到的 —— 辨識端少了句尾，
                #   sherpa 不會收句，整句話永遠不輸出（實測：3.4 秒的語音丟了 19 塊，之後 70 秒都沒出字）。
                #   所以句尾到時，寧可丟最舊的一塊來騰位置。
                try:
                    self.audio_queue.get_nowait()
                    self.audio_queue.task_done()
                    self.audio_queue.put_nowait((audio, True))
                    self.get_logger().warning("音訊處理佇列已滿，丟棄最舊的音訊塊以保留句尾標記")
                except (queue.Empty, queue.Full):
                    self.get_logger().warning("音訊處理佇列已滿，句尾標記也丟失了")
            else:
                self.get_logger().warning("音訊處理佇列已滿，丟棄當前音訊塊")
        except Exception as e:
            self.get_logger().error(f"處理音訊失敗: {e}")

    def _process_audio_queue(self) -> None:
        """背景工作執行緒，處理語音辨識推理

        持續從音訊隊列中取出數據並進行語音辨識
        """
        while self.is_running:
            try:
                # 設定 timeout 讓執行緒能定期檢查 self.is_running
                queue_item = self.audio_queue.get(timeout=0.5)
                if queue_item is None:
                    self.audio_queue.task_done()
                    break

                parts, is_final, taken, stop = drain_batch(self.audio_queue, queue_item, self.max_batch_chunks)

                self._tts_expire()
                with self._playing_lock:
                    playing = self.is_playing
                if not playing and parts:
                    audio = parts[0] if len(parts) == 1 else np.concatenate(parts)
                    self.recognize_audio(audio, is_final=is_final)
                for _ in range(taken):
                    self.audio_queue.task_done()
                if stop:
                    break
            except queue.Empty:
                continue
            except Exception as e:
                self.get_logger().error(f"背景辨識執行緒出錯: {e}")

    def _decode_audio(self, msg: AudioData) -> Optional[np.ndarray]:
        """解碼音訊數據

        Args:
            msg: 音訊訊息

        Returns:
            Optional[np.ndarray]: 解碼後的音訊數據 (float32)
        """
        try:
            # 根據格式解碼
            if msg.format == "pcm_s16le":
                audio = AudioCodec.decode_pcm_s16le(bytes(msg.data))
            elif msg.format == "pcm_f32le":
                audio = AudioCodec.decode_pcm_f32le(bytes(msg.data))
            elif msg.format == "pcm_s32le":
                audio = AudioCodec.decode_pcm_s32le(bytes(msg.data))
            else:
                self.get_logger().warning(f"✗ 不支援的音訊格式: {msg.format}")
                return None

            valid, error = validate_audio_data(audio, msg.sample_rate)
            if not valid:
                self.get_logger().warning(f"✗ 無效的音訊數據: {error}")
                return None

            return audio
        except Exception as e:
            self.get_logger().error(f"解碼音訊失敗: {e}")
            return None

    def recognize_audio(self, audio: np.ndarray, is_final: bool = False) -> None:
        """進行語音辨識

        Args:
            audio: 音訊數據陣列 (float32 格式)
            is_final: 是否為最終音訊塊 (true 表示說話已結束)
        """
        with self._playing_lock:
            if self.is_playing:
                return

        if self.recognizer is None or self.stream is None:
            self.get_logger().warning("ASR 模型未初始化")
            return

        if len(audio) == 0:
            self.get_logger().warning("接收到空音訊")
            return

        try:
            # 接受波形數據
            self.stream.accept_waveform(self.sample_rate, audio)
            # ★ 2026-10-21：除錯錄音 —— 累積「辨識器實際吃到的」音訊，重設 stream 時寫成 WAV
            if self._dbg_enabled:
                self._dbg_chunks.append(audio)

            # ★ 2026-08-14 防記憶體無界成長：VAD 一直不說結束時強制收尾。
            #   `is_final` 來自 voice_trigger 的 VAD，不是 sherpa 自己判斷的，
            #   所以持續噪音會讓同一個 stream 永遠不 reset（見 __init__ 的長註解）。
            self._stream_samples += len(audio)
            if not is_final and self.max_utterance_sec > 0:
                secs = self._stream_samples / float(self.sample_rate)
                if secs >= self.max_utterance_sec:
                    self.get_logger().warning(
                        f"⏱ 單句已達 {secs:.1f} 秒（上限 {self.max_utterance_sec:.0f}），"
                        "強制收尾並重建 stream —— VAD 可能被持續噪音卡在『還在講話』"
                    )
                    is_final = True

            # 最終塊，通知引擎結束輸入
            if is_final:
                self.stream.input_finished()

            # 檢查流是否已準備好進行解碼
            while self.recognizer.is_ready(self.stream):
                self._tts_expire()
                with self._playing_lock:
                    if self.is_playing:
                        return

                self.recognizer.decode_stream(self.stream)

            # ★★ 2026-08-17：問 sherpa 自己「這裡是不是句尾」★★
            #
            # 必須在 get_result() **之前**問、在 reset() **之後**才失效 ——
            # 端點狀態是解碼器內部的尾隨靜音計數，reset 會把它清掉。
            # 只在 VAD 還沒收句時才問（is_final 已經是句尾，不用再問一次）。
            endpoint = False
            if not is_final and self._sherpa_endpoint_ok:
                try:
                    endpoint = bool(self.recognizer.is_endpoint(self.stream))
                except Exception as exc:
                    # 舊版 sherpa-onnx 可能沒有這個方法 -> 永久退回純 VAD 斷句。
                    # 只警告一次，之後完全靜默（否則每 512 取樣就洗一行）。
                    self._sherpa_endpoint_ok = False
                    self.get_logger().warning(f"sherpa 端點偵測不可用，改由 VAD 單獨斷句（辨識不受影響）: {exc}")

            result = self.recognizer.get_result(self.stream)
            heard = ""  # ★ 2026-10-21：除錯錄音的 log 用 —— 後處理之前的原始結果（疊字要看沒摺疊過的）
            if result and result.strip():
                converted_text = self._convert_simplified_to_traditional(result)
                heard = converted_text or ""
                if converted_text:
                    if is_final or endpoint:
                        src = "VAD" if is_final else "sherpa 端點"
                        self.get_logger().info(f"✓ 最終結果（{src} 斷句）: '{converted_text}'")
                        # ★ 2026-08-14：發出去之前先清洗。回傳 None 代表這句是雜訊，
                        #   直接不發 —— 這就是使用者要的「自動刪除」。
                        #   ⚠ 丟棄要 log，否則現場會變成「我明明有講話卻沒反應」，
                        #     而那跟麥克風壞掉、VAD 沒觸發長得一模一樣。
                        cleaned = self._postprocess(converted_text)
                        # ★ 回音過濾放在**發布之前**、清洗之後：
                        #   要比對的是最終會送進 LLM 的那個字串。
                        if cleaned and self._is_echo(cleaned):
                            self._echo_drops += 1
                            self.get_logger().info(
                                f"🔁 丟棄回音（機器人自己講的）: '{cleaned}'" f"（累計 {self._echo_drops} 次）"
                            )
                            cleaned = None
                        # ★ 2026-11-30 展場：收音選「吵雜／很吵」時，跟服務無關的句子當作旁人聊天（service_gate.py）
                        if (
                            cleaned
                            and not service_gate.allowed(cleaned, self._gate_level)
                            and not self._is_offer_reply(cleaned)
                        ):
                            self._gate_drops += 1
                            self.get_logger().info(
                                f"🚧 收音「{service_gate.LEVEL_LABELS[self._gate_level]}」：跟服務無關，當作旁人聊天："
                                f"'{cleaned}'（累計 {self._gate_drops} 句）"
                            )
                            cleaned = None
                        if cleaned:
                            self.user_text_pub.publish(String(data=cleaned))
                            if self._is_offer_reply(cleaned):
                                self._offer_until = 0.0     # 回答過一次就關掉，後面的「好」不再當成回答
                        else:
                            # ★ 2026-11-30：這句沒往後送（旁人聊天、太短、回音）→ 把畫面上的半截字清掉。
                            #   以前只有送出時才會清，被擋掉的句子會一直停在對話框，看起來像卡住。
                            self.partial_text_pub.publish(String(data=""))
                        # 重置上一次部分結果
                        self.last_partial_result = None
                    else:
                        # 只在部分結果與上一次不同時才發佈
                        if converted_text != self.last_partial_result:
                            self.get_logger().debug(f"▶ 部分結果: '{converted_text}'")
                            self.partial_text_pub.publish(String(data=converted_text))
                            self.last_partial_result = converted_text

            if is_final:
                # 立即重置流，準備下一句識別
                self.stream = self.recognizer.create_stream()
                self._stream_samples = 0  # ★ 重建 stream 一定要歸零，否則計時器會一路累加
                self._dump_debug_wav("VAD", heard)  # ★ 2026-10-21：除錯錄音（關閉時什麼都不做）
            elif endpoint:
                # ★ sherpa 斷句用 `reset()` 而**不是** `create_stream()`：
                #   VAD 還在說「人在講話」，音訊會繼續進來。reset 只清掉解碼假設與
                #   端點計數、保留同一個 stream 物件，下一段音訊接得上；
                #   create_stream 則會把 accept_waveform 之後尚未消化的內部緩衝丟掉，
                #   造成句與句交界處漏字 —— 這正是我們想修的症狀。
                self._reset_stream_for_endpoint()
                self._dump_debug_wav("sherpa", heard)  # ★ 2026-10-21：除錯錄音
        except Exception as e:
            self.get_logger().error(f"✗ 語音辨識失敗: {e}")
            # 重置流
            self.stream = self.recognizer.create_stream()
            # ★ 2026-10-21：stream 重建了，累積的除錯錄音跟著清掉，下一個檔才對得上辨識器吃到的東西
            self._dbg_chunks = []

    @staticmethod
    def _norm_for_echo(text: str) -> str:
        """比對回音前先正規化：只留中文字與英數，去掉標點與空白。

        ★ 不能直接比原字串：ASR 出來的沒有標點，而 TTS 收到的有。
        """
        return "".join(ch for ch in text if ch.isalnum())

    def _is_echo(self, text: str) -> bool:
        """這句是不是機器人自己剛講的話。

        ★★ 2026-08-20：從「字元集合重疊」改成「字元 bigram 重疊」★★

        舊指標是 `|set(got) ∩ set(said)| / |set(got)|`，**完全不看順序**，
        於是「用機器人的詞造一個新句子」和「複誦機器人的句子」得分一樣高。
        實算給的兩個反例：

            機器人「請問您要辦理什麼業務呢」，客人答「我要辦理業務」
              -> 舊: 5/6 = 0.83 >= 0.6，長度 6 >= 5.5 -> **誤判成回音丟掉**
                 而這是銀行場景最自然的回答方式。
            機器人講 40 字，ASR 只切到 15 字的片段
              -> 舊: len(got) >= 0.5*len(said) 不成立 -> **真回音漏掉**
                 而 VAD 把長 TTS 切成好幾段是常態。

        兩條互相矛盾：放寬長度條件會讓第一條更糟。加再多門檻都調不出來，
        因為**指標本身沒有鑑別力**。

        bigram 隱含順序，同樣那兩句話就分得開了：
            「我要辦理業務」   共用 3/5 bigram = 0.60  -> 不是回音
            「辦理什麼業務」   共用 5/5 bigram = 1.00  -> 是回音

        門檻 0.80 在 14 個手寫案例（含客人短問句、客人用共同詞、
        回音頭段/中段/尾段/完整）上 14/14 正確。長度條件整個拿掉了 ——
        bigram 的順序敏感度已經取代它的功能。
        """
        if self.echo_filter_sec <= 0 or not self._robot_said:
            return False
        got = self._norm_for_echo(text)
        if len(got) < 4:
            return False  # 太短沒有鑑別力
        got_bg = self._bigrams(got)
        if len(got_bg) < 3:
            return False
        now = time.monotonic()
        for said_t, said in self._robot_said:
            if now - said_t > self.echo_filter_sec or not said:
                continue
            said_bg = self._bigrams(said)
            if not said_bg:
                continue
            ratio = len(got_bg & said_bg) / len(got_bg)
            if ratio >= self.echo_overlap:
                self.get_logger().info(
                    f"⊘ 判定為回音（bigram 重疊 {ratio:.2f} >= {self.echo_overlap:.2f}）：" f"'{text}' ~ '{said}'"
                )
                return True
            # ★ 第二條規則：開頭逐字相同（bigram 抓不到「後半段被聽爛」的回音）
            #   ratio 已經算過且沒過門檻，走到這裡才檢查，所以不影響原本的判定。
            if self.echo_prefix_chars > 0:
                n = self._common_prefix_len(got, said)
                if n >= self.echo_prefix_chars:
                    self.get_logger().info(
                        f"⊘ 判定為回音（共同前綴 {n} 字 >= {self.echo_prefix_chars}，"
                        f"bigram 僅 {ratio:.2f}）：'{text}' ~ '{said}'"
                    )
                    return True
        return False

    @staticmethod
    def _common_prefix_len(a: str, b: str) -> int:
        """兩個字串從頭算起有幾個字相同。"""
        n = 0
        for ca, cb in zip(a, b):
            if ca != cb:
                break
            n += 1
        return n

    @staticmethod
    def _bigrams(s: str) -> set:
        """相鄰兩字的集合。單字元字串回空集合。"""
        return {s[i : i + 2] for i in range(len(s) - 1)}

    def _reset_stream_for_endpoint(self) -> None:
        """sherpa 判定句尾後，把解碼器狀態清乾淨但**保留同一個 stream**。

        `OnlineRecognizer.reset(stream)` 是官方端點偵測範例的用法。舊版若沒有這個
        方法，退回 `create_stream()` —— 會在交界處漏一點音訊，但總比整個節點掛掉好。
        """
        try:
            self.recognizer.reset(self.stream)
        except Exception as exc:
            self.get_logger().warning(f"reset(stream) 不可用，改用重建 stream: {exc}")
            self.stream = self.recognizer.create_stream()
        self._stream_samples = 0
        self.last_partial_result = None
        self._endpoint_hits += 1
        # ★ 每 10 句印一次。這個數字是判斷「VAD 是不是根本沒在斷句」的關鍵指標：
        #   若它跟總句數差不多，代表 VAD 幾乎從不收句（被噪音卡住），
        #   該回頭調 voice_trigger 的門檻，而不是繼續在 ASR 這端加工。
        if self._endpoint_hits % 10 == 0:
            self.get_logger().info(f"（sherpa 端點已接手斷句 {self._endpoint_hits} 句）")

    def _dump_debug_wav(self, src: str, text: str) -> None:
        """★ 2026-10-21：把這個 stream 從上次重設到現在吃進去的音訊寫成一個 WAV，然後清空累積。

        在兩個重設點呼叫（VAD 斷句 -> create_stream；sherpa 端點 -> _reset_stream_for_endpoint），
        **沒有辨識結果也寫**。寫檔失敗只警告 —— 除錯功能絕不能拖垮辨識。
        """
        chunks, self._dbg_chunks = self._dbg_chunks, []
        if not self._dbg_enabled or not chunks:
            return
        if self._dbg_count >= self.debug_wav_max_files:
            self._dbg_enabled = False  # 之後連累積都停掉，這行 log 只會出現一次
            self.get_logger().warning(
                f"🎙 除錯錄音已達上限 {self.debug_wav_max_files} 個（{self.debug_wav_dir}），之後不再寫。"
                "不會刪任何檔；要繼續錄請換目錄（ASR_DEBUG_WAV_DIR）或把舊檔搬走後重啟語音鏈"
            )
            return
        self._dbg_count += 1
        path = os.path.join(
            self.debug_wav_dir, f"asr_{time.strftime('%Y%m%d_%H%M%S')}_{self._dbg_count:04d}_{src}.wav"
        )
        try:
            secs = write_wav_int16(path, np.concatenate(chunks), self.sample_rate)
            self.get_logger().info(f"🎙 除錯錄音 {path}（{secs:.2f} 秒，{src} 斷句）辨識：'{text}'")
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f"除錯錄音寫入失敗（不影響辨識）: {path}: {e}")

    # ── 後處理 ────────────────────────────────────────────────
    #
    # 只放「銀行情境下幾乎不可能是別的意思」的詞。★ 加新條目前先問一句：
    # 「有沒有哪個客人可能真的想講左邊那個詞？」有的話就不要加，交給 LLM 判斷。
    # 例：不要加「保鮮->保險」——真的有人會問保鮮膜；那條放在系統提示詞裡由語意處理。
    ASR_CORRECTIONS = {
        "開護": "開戶",
        "開互": "開戶",
        "題款": "提款",
        "帶款": "貸款",
        "代款": "貸款",
        "櫃台": "櫃檯",
        "服務台": "服務檯",
        "型員": "行員",
    }

    # 中文 TTS 大約每字 0.22 秒；尾巴多留 1.2 秒給播放啟動延遲
    TTS_SEC_PER_CHAR = 0.22
    TTS_TAIL_SEC = 1.2
    # ★ 2026-08-19（筆電端）：靜音的絕對上限。
    #   平板現在會用 /api/tts_state 回報真實的 onstart/onend，
    #   但它可能在唸到一半離線、關分頁、瀏覽器被系統回收 —— onend 就永遠不來。
    #   沒有這個上限，ASR 會永久靜音，而且症狀跟麥克風壞掉完全一樣（最難查的那種）。
    TTS_MAX_MUTE_SEC = 30.0

    def _tts_cb(self, msg: String) -> None:
        """收到 /speech_text -> 先按字數估一段靜音時間。

        ★ 這是**後備**：平板連著時 `/api/tts_state` 會送來真實的 onstart/onend，
          真訊號一到就覆蓋這裡的估計（onend 會直接解除，不必等估計時間到）。
          平板沒連線時就靠這個估計 —— 但那種情況其實**根本沒出聲**，
          靜音是白靜的，所以估計值不要調大。
        """
        if service_gate.is_offer(msg.data):
            self._offer_until = time.monotonic() + service_gate.OFFER_SEC
        # ★ 不論有沒有硬靜音，都要記下「機器人講了什麼」給回音過濾用
        if self.echo_filter_sec > 0 and msg.data:
            now = time.monotonic()
            self._robot_said.append((now, self._norm_for_echo(msg.data)))
            self._robot_said = [(t, x) for (t, x) in self._robot_said if now - t <= self.echo_filter_sec]
        if not self.mute_during_tts:
            return  # 走文字層過濾，不丟音訊（客人隨時能插話）
        secs = min(len(msg.data) * self.TTS_SEC_PER_CHAR + self.TTS_TAIL_SEC, self.TTS_MAX_MUTE_SEC)
        # ★★ 2026-08-25：本檔五處計時全部從 time.time() 改成 time.monotonic() ★★
        #   RPi4 沒有 RTC 電池，開機是 fake-hwclock 回填的舊時間，
        #   連上熱點後 NTP 會把系統時間**階躍**校正。這五處（回音視窗 ×2、
        #   靜音視窗 ×3）量的都是「經過多久」，牆鐘一跳就全錯：
        #     往後跳 -> _playing_until 遠在未來 -> 麥克風靜音到跳幅結束，
        #               現場看起來就是「語音壞了」，而且不會有任何錯誤訊息
        #     往前跳 -> 靜音提早解除、回音視窗被清空 -> TTS 被自己聽回去
        #   五處是互相比較的，一起換才一致。
        with self._playing_lock:
            self.is_playing = True
            self._playing_until = time.monotonic() + secs
        self.get_logger().info(f"🔇 TTS 播放中，辨識靜音 {secs:.1f} 秒（{len(msg.data)} 字）")

    def _tts_expire(self) -> None:
        """靜音到期就解除。由音訊回呼順手呼叫，不另外開計時器。"""
        with self._playing_lock:
            if self.is_playing and time.monotonic() >= self._playing_until:
                self.is_playing = False
                self.get_logger().info("🔊 TTS 播放結束，恢復辨識")

    def _postprocess(self, text: str) -> Optional[str]:
        """清洗最終辨識結果。回傳 None 代表這句該丟掉。

        ★ 每一條規則都會 log「改了什麼」，因為**沒有量測就不知道規則是幫忙還是幫倒忙**。
          明天要拿這些 log 統計各條規則的觸發次數，觸發卻改錯的就砍掉。
        """
        raw = text.strip()
        if not raw:
            return None

        # (1) 太短 = 雜訊。VAD 誤觸發時常常吐出一兩個字。
        if len(raw) < self.min_text_length and not self._is_offer_reply(raw):
            self.get_logger().info(f"⊘ 丟棄（太短 {len(raw)} < {self.min_text_length}）: '{raw}'")
            return None

        # (2) 整句同一個字：「嗯嗯嗯」「啊啊啊啊」。這是持續噪音的典型輸出。
        #
        # ★ 必須排除長度 2 —— 中文的兩字疊詞是合法且高頻的：
        #   **「謝謝」**、「好好」、「慢慢」、「快快」。第一版寫成
        #   `len(set(raw)) == 1` 就把「謝謝」丟掉了，而那是迎賓場景最常聽到的一句。
        #   症狀會是「我明明有講謝謝，它完全沒反應」，跟麥克風壞掉一模一樣。
        #   （寫完當場用假資料跑一遍才發現的 —— 這種規則一定要先餵幾句真實例句。）
        if self.drop_uniform_text and len(raw) >= 3 and len(set(raw)) == 1:
            self.get_logger().info(f"⊘ 丟棄（整句同一個字）: '{raw}'")
            return None

        out = raw

        # (3) 連續重複字摺疊。串流辨識在音訊斷斷續續時會把同一個字吐很多次。
        #     ★ 門檻設 3 而不是 2 —— 中文本來就有「謝謝」「好好」「慢慢」這種疊字，
        #       連續兩個字是正常的，三個以上才幾乎一定是辨識問題。
        if self.collapse_repeats and self.collapse_repeats >= 2:
            chars, run, prev = [], 0, None
            for ch in out:
                run = run + 1 if ch == prev else 1
                prev = ch
                if run <= self.collapse_repeats - 1:
                    chars.append(ch)
            collapsed = "".join(chars)
            if collapsed != out:
                self.get_logger().info(f"✎ 摺疊重複字: '{out}' -> '{collapsed}'")
                out = collapsed

        # (3b) ★★ 2026-08-19：摺疊連續重複的**詞組**（長度 >= 2）★★
        #
        # (3) 只處理單字重複，而且門檻是 3 —— 那個設計是對的（要保護「謝謝」
        # 「好好」「慢慢」這種正常疊字）。但 8/19 量 CER 時發現**主要的錯誤來源
        # 是重複，而且是雙字詞組的重複**：
        #
        #     「今天的匯率是多少」 -> 「今天的匯匯率是多少多少啊」
        #                                    ↑↑        ↑↑↑↑
        #     每一個字都認對了，50% 的 CER 全部來自重複。
        #
        # 中文**極少**把一個雙字詞連續講兩次（「多少多少」「開戶開戶」都不是正常說法），
        # 所以摺疊長度 >= 2 的重複詞組是安全的，而且不會動到單字疊詞。
        # ★ 刻意**不**降低 (3) 的門檻到 2 —— 那會把「謝謝」變成「謝」。
        #
        # 只摺疊「緊鄰的一次重複」（ABAB -> AB），不做更激進的多次摺疊：
        # 重複三次以上通常代表音訊真的有問題，那種句子本來就不該當成有效輸入。
        if len(out) >= 4:
            _before = out
            for _n in (4, 3, 2):  # 先長後短，避免長詞被短詞拆散
                _i = 0
                _buf = []
                while _i < len(out):
                    if _i + 2 * _n <= len(out) and out[_i : _i + _n] == out[_i + _n : _i + 2 * _n]:
                        _buf.append(out[_i : _i + _n])
                        _i += 2 * _n
                    else:
                        _buf.append(out[_i])
                        _i += 1
                out = "".join(_buf)
            if out != _before:
                self.get_logger().info(f"✎ 摺疊重複詞組: '{_before}' -> '{out}'")

        # (3c) ★★ 2026-08-19：用熱詞把「疊字變體」換回正確的詞 ★★
        #
        # (3) 的門檻是 3，刻意不碰兩個字的疊字 —— 中文有「謝謝」「好好」「慢慢」。
        # 但實測真人講話產生的錯誤**大量正是兩個字的疊字**（`匯匯率`），
        # 而單靠字形永遠分不出「匯匯（錯）」與「謝謝（對）」。
        #
        # ★ 第一版的判準寫錯了：我寫成「摺疊之後如果冒出新熱詞就摺疊」，
        #   但「匯匯率」**本來就包含**「匯率」這個子字串，所以條件永遠不成立、
        #   規則一次都沒觸發。
        #
        # 正確的做法是反過來：**對每個熱詞產生它的疊字變體，在文字裡找到就換回去**。
        #     熱詞 匯率 -> 變體 匯匯率 / 匯率率
        #     文字含「匯匯率」-> 換成「匯率」
        # 這樣只會動到「已知正確詞的疊字版本」，不會碰任何其他疊字。
        #
        # ★ 涵蓋範圍 = 熱詞表的涵蓋範圍。治不了熱詞以外的疊字（例如「今天天」），
        #   那是刻意的：沒有依據就不要改使用者說的話。
        _hw = getattr(self, "_hotword_set", None)
        if _hw:
            _before = out
            for _w in _hw:
                for _k in range(len(_w)):
                    _var = _w[: _k + 1] + _w[_k] + _w[_k + 1 :]
                    if _var in out:
                        out = out.replace(_var, _w)
            if out != _before:
                self.get_logger().info(f"✎ 疊字摺疊（熱詞變體）: '{_before}' -> '{out}'")

        # (4) 同音修正表（保守，只有幾條）
        if self.enable_corrections:
            for wrong, right in self.ASR_CORRECTIONS.items():
                if wrong in out:
                    out = out.replace(wrong, right)
                    self.get_logger().info(f"✎ 同音修正: '{wrong}' -> '{right}'")

        # 摺疊之後可能又變太短
        if len(out) < self.min_text_length and not self._is_offer_reply(out):
            self.get_logger().info(f"⊘ 丟棄（處理後太短）: '{raw}' -> '{out}'")
            return None

        if out != raw:
            self.get_logger().info(f"✓ 後處理: '{raw}' -> '{out}'")
        return out

    def _playback_status_callback(self, msg: Bool) -> None:
        """說話狀態回呼。★ 這是**真實**訊號（平板 speechSynthesis 的 onstart/onend），
        優先權高於 `_tts_cb` 的字數估計。

        ★★ 這裡有一個一定要處理的互動：`_tts_expire()` 是拿 `_playing_until`
        跟現在時間比。真實訊號說「開始講」時若不同步把 `_playing_until` 推遠，
        它還停在上一次的舊值（甚至 0.0），下一個音訊區塊進來就會
        **立刻解除靜音** —— 真訊號等於沒作用。所以 True 時要一併設定天花板。

        天花板存在的理由：平板可能在唸到一半就離線／關分頁，onend 永遠不來。
        沒有天花板的話 ASR 會**永久靜音**，而且外觀跟麥克風壞掉一模一樣。
        """
        # ★★ 2026-08-20：這裡原本無條件硬靜音，繞過了 `mute_during_tts` ★★
        #
        # `mute_during_tts` 預設是 **False**，那是刻意的決定：
        # VIP／訪客不一定能觸發語音輸入，客人必須隨時能插話，
        # 所以防回音走**文字層**（`_is_echo`），不丟音訊。
        #
        # 舊版收到平板的 onstart 就 is_playing=True + 清空佇列 + 重建 stream，
        # 等於把那個決定整個推翻。之所以現場沒發作，只是因為
        # QoS 不相容讓這個回呼從來沒被呼叫過（同日一併修好）——
        # 兩個 bug 互相抵銷，最惡劣的那種，因為修好其中一個就會爆。
        if not self.mute_during_tts:
            # 不靜音，但要留下 log：這行是「QoS 修好了、平板真訊號有進來」的唯一證據。
            self.get_logger().info(
                f"🔈 平板回報{'開始' if msg.data else '結束'}朗讀"
                f"（mute_during_tts=False，不靜音，回音走文字層過濾）"
            )
            return

        with self._playing_lock:
            self.is_playing = bool(msg.data)
            if self.is_playing:
                self._playing_until = time.monotonic() + self.TTS_MAX_MUTE_SEC
            else:
                self._playing_until = 0.0
        self.get_logger().info("🔇 平板回報開始朗讀，辨識靜音" if msg.data else "🔊 平板回報朗讀結束，恢復辨識")

        if self.is_playing:
            while not self.audio_queue.empty():
                try:
                    self.audio_queue.get_nowait()
                except queue.Empty:
                    break

            if self.recognizer and self.stream:
                self.stream = self.recognizer.create_stream()
                self._stream_samples = 0  # ★ 重建 stream 一定要歸零，否則計時器會一路累加
                # ★ 2026-10-21：除錯錄音的累積跟著 stream 一起清（launch 預設開 mute 之後這條路會常走）
                self._dbg_chunks = []

            self.last_partial_result = None

    def _convert_simplified_to_traditional(self, text: str) -> str:
        """將簡體中文轉換為繁體中文

        Args:
            text: 原始文字

        Returns:
            str: 轉換後的繁體中文文字
        """
        if not self.opencc:
            return text

        try:
            return self.opencc.convert(text)
        except Exception as e:
            self.get_logger().warning(f"OpenCC 轉換失敗: {e}")
            return text

    def destroy_node(self) -> None:
        """關閉節點並清理執行緒

        停止背景工作執行緒並呼叫父類的 destroy_node
        """
        self.is_running = False
        self.audio_queue.put(None)
        if self.worker_thread.is_alive():
            self.worker_thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    """語音辨識節點進入點"""
    rclpy.init(args=args)
    node = SpeechRecognizerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
