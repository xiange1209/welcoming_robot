#!/usr/bin/env python3
"""語音喚醒觸發節點

使用 VAD 實現語音喚醒
監聽麥克風，在檢測到喚醒詞時發佈音訊
"""

import json
import math
import threading
import time
import sherpa_onnx
import numpy as np
from enum import Enum
from collections import deque
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32MultiArray, String

from smartnav_msgs.msg import AudioData
from smartnav_audio.voice_utils import AudioCodec, get_model_path, validate_audio_data
from smartnav_audio.audio_recorder import AudioRecorder
from smartnav_audio.near_voice import PRESETS, NearVoiceGate
from smartnav_audio.presence_gate import PresenceGate
from smartnav_audio.mic_array import (
    DEFAULT_COEFFS,
    DEFAULT_GAIN,
    DEFAULT_LAG,
    DEFAULT_PRE,
    DualMicMixer,
)


class TriggerState(Enum):
    """三階段狀態列舉"""

    IDLE = "idle"  # 第一階段：休眠監測
    COMMAND = "command"  # 第三階段：指令解析


def parse_audio_latency(value):
    """★ 2026-10-21：audio_latency 參數值 -> sd.InputStream 的 latency 引數。

    "low"／"high"（不分大小寫）原樣回傳；數字或數字字串 -> 秒數 float；
    其他（空字串、負數、NaN、打錯字）回 None，由呼叫端退回 "high" 並警告。
    """
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)):
        secs = float(value)
    else:
        text = str(value).strip().lower()
        if text in ("low", "high"):
            return text
        try:
            secs = float(text)
        except ValueError:
            return None
    return secs if math.isfinite(secs) and secs > 0 else None


class VoiceTriggerNode(Node):
    """語音喚醒觸發節點

    使用 VAD 實現語音喚醒功能

    Publishers:
        /audio_in (smartnav_msgs/AudioData): 音訊數據流
        /voice_triggered (std_msgs/Bool): 喚醒觸發事件
    """

    def __init__(self) -> None:
        """初始化語音喚醒觸發節點

        宣告所有必要參數，初始化音訊處理引擎
        """
        super().__init__("voice_trigger_node")

        # ============ 參數聲明 ============

        # 基本音訊參數
        # ★ 2026-09-18：VAD 模型路徑可覆寫。留空 = 走預設搜尋順序
        #   （SMARTNAV_AUDIO_MODELS_DIR -> 套件 share 的 models/vad -> 功能包原始碼的 models/vad）。
        #   9/17 實測：套件裡根本沒有 models/ 目錄，VAD 一次都沒觸發過，
        #   而症狀跟「沒人講話」一模一樣，現場很難分辨。
        self.declare_parameter(
            "vad_model_dir",
            "",
            ParameterDescriptor(description="VAD 模型目錄，留空則自動搜尋（見 voice_utils.get_model_path）"),
        )
        self.declare_parameter("sample_rate", 16000)
        self.declare_parameter("chunk_size", 512)
        # ★ 2026-10-21：收音緩衝。audio_recorder 原本寫死 latency="low"（PortAudio 最小緩衝），
        #   10/20 實車 input overflow 全開 74 次/分、連閒置都有 1~2 次/分 —— 每次溢位就丟一段音訊，
        #   丟在句子中間就是漏字。預設改 "high"；也可直接給秒數（例 0.2）。"low" = 10/20 以前的行為。
        #   ★ dynamic_typing：launch_ros 會把 "0.2" 這種字串自動轉成 double（命令列 -p audio_latency:=0.2 也是），
        #     宣告成純字串的話，型別不符會在宣告當下丟例外 -> voice_trigger 起不來 -> 整條 ASR 鏈跟著關。
        self.declare_parameter(
            "audio_latency",
            "high",
            ParameterDescriptor(
                description="收音緩衝：low／high（PortAudio 依裝置給的預設）或秒數如 0.2；low = 2026-10-20 以前的行為",
                dynamic_typing=True,
            ),
        )
        # ★ 2026-10-28：收音執行緒用即時排程（SCHED_FIFO），對策 input overflow。
        #   溢位是突發的（log 實測：一次 76 次集中在 3 個時間點），都對得上 CPU 被佔滿，回呼本身很輕。
        #   0 = 不申請；沒有 rtprio 權限時只會警告一次，不影響收音（見 AudioRecorder._request_realtime）。
        self.declare_parameter(
            "audio_rt_priority",
            30,
            ParameterDescriptor(description="收音執行緒的 SCHED_FIFO 優先權 1~99；0 = 關閉"),
        )
        self.declare_parameter("device", -1)
        self.declare_parameter(
            "device_name_match", "",
            ParameterDescriptor(description="非空時每次開啟輸入串流前重新依裝置名稱解析 index"),
        )
        self.declare_parameter("device_open_retries", 1)
        self.declare_parameter("dtype", "float32")
        self.declare_parameter("output_format", "pcm_s16le")

        # ★ 2026-08-17 加：Astra S 的雙麥克風處理模式。
        #   可選：left / right / average / beamform / cancel
        #
        #   預設 cancel：離線量到人站正前方時 SNR 比 left 好 +8.2 dB
        #   （噪音 -13.6 dB、人聲 -5.4 dB，差值就是淨賺），
        #   且 ±86 度內每個角度都是正的。係數的泛化跨過一次完整重開機驗證過。
        #
        #   ★ 單聲道退路：mic_mode:=left 就完全回到 2026-08-17 之前的行為
        #     —— 連 InputStream 都會退回開單聲道，不只是繞過 mixer。
        #     實機如果變差，先改這個參數，不要改程式。
        self.declare_parameter(
            "mic_mode", "cancel", ParameterDescriptor(description="雙麥克風處理模式 left/right/average/beamform/cancel")
        )
        # 預設就是驗證過的那組係數（定義在 mic_array.DEFAULT_COEFFS，
        # 讓節點與 ~/maprun/tools_0817 的分析工具共用同一份，不會各改各的）。
        #
        # ★ 絕對不要把預設值寫成空 list []。rclpy 從預設值推型別時，
        #   空 list 會走到 `all(isinstance(v, bytes) for v in [])` == True 這一條，
        #   被推成 BYTE_ARRAY；之後用 -p mic_cancel_coeffs:=[1.0,...] 傳浮點數
        #   會直接丟型別錯誤，而且訊息看起來跟麥克風完全無關。
        #   現在給的是非空的 float list，型別會正確推成 DOUBLE_ARRAY。
        self.declare_parameter(
            "mic_cancel_coeffs",
            list(DEFAULT_COEFFS),
            ParameterDescriptor(description="mic_mode=cancel 用的 FIR 係數，由 mic_snr_cc.py --fit 產生"),
        )
        self.declare_parameter("mic_cancel_pre", DEFAULT_PRE)
        self.declare_parameter("mic_lag", DEFAULT_LAG)
        # ★ 補回 cancel 壓掉的人聲位準（+5.41 dB = x1.86）。
        #   不補的話人聲會比現況小 5.4 dB，VAD threshold 0.25 是在現況位準下
        #   校出來的，可能反而更難觸發。設 1.0 就是不補。
        self.declare_parameter(
            "mic_output_gain",
            DEFAULT_GAIN,
            ParameterDescriptor(description="雙麥克風輸出補回增益（倍率），1.0 = 不補"),
        )

        # VAD 參數
        self.declare_parameter("vad_num_threads", 2)
        # ★ 2026-08-14 加：silero VAD 的判定門檻，越低越靈敏。
        #   sherpa-onnx 預設 0.5 在這台車實測只有 2% 正幀，湊不出連續三幀。
        #   0.25 是實測掃出來的值，推導見 _init_vad 裡的註解。
        self.declare_parameter("vad_threshold", 0.25)

        # 狀態轉移參數 (毫秒)
        self.declare_parameter("speech_start_timeout", 100)
        self.declare_parameter("silence_timeout", 500)
        self.declare_parameter("command_initial_wait_timeout", 3000)

        # Topic 名稱參數
        self.declare_parameter("audio_topic", "/audio_in", ParameterDescriptor(description="音訊數據流話題"))
        self.declare_parameter("triggered_topic", "/voice_triggered", ParameterDescriptor(description="喚醒觸發話題"))

        # ============ 參數獲取 ============

        # 音訊參數
        self.sample_rate: int = self.get_parameter("sample_rate").get_parameter_value().integer_value
        self.chunk_size: int = self.get_parameter("chunk_size").get_parameter_value().integer_value
        self.device: int = self.get_parameter("device").get_parameter_value().integer_value
        self.device_name_match = self.get_parameter("device_name_match").get_parameter_value().string_value
        self.device_open_retries = max(1, self.get_parameter("device_open_retries").get_parameter_value().integer_value)
        self.dtype: str = self.get_parameter("dtype").get_parameter_value().string_value
        self.output_format: str = self.get_parameter("output_format").get_parameter_value().string_value
        # ★ 2026-10-21：收音緩衝（見宣告處）。看不懂的值退回 high —— 不能讓一個打錯字的參數害麥克風開不起來。
        raw_latency = self.get_parameter("audio_latency").value
        self.audio_latency = parse_audio_latency(raw_latency)
        if self.audio_latency is None:
            self.get_logger().warning(f"✗ audio_latency={raw_latency!r} 無法辨識（要 low／high／正的秒數），改用 high")
            self.audio_latency = "high"

        # VAD 參數
        self.vad_num_threads: int = self.get_parameter("vad_num_threads").get_parameter_value().integer_value

        # 狀態轉移參數 (毫秒轉幀數)
        speech_start_timeout_ms: int = self.get_parameter("speech_start_timeout").get_parameter_value().integer_value
        silence_timeout_ms: int = self.get_parameter("silence_timeout").get_parameter_value().integer_value
        command_initial_wait_timeout_ms: int = (
            self.get_parameter("command_initial_wait_timeout").get_parameter_value().integer_value
        )

        # Topic 名稱參數
        audio_topic: str = self.get_parameter("audio_topic").get_parameter_value().string_value
        triggered_topic: str = self.get_parameter("triggered_topic").get_parameter_value().string_value

        # 轉換毫秒為幀數 (frames = ms * sample_rate / 1000 / self.chunk_size)
        self.speech_start_frames: int = max(1, int(speech_start_timeout_ms * self.sample_rate / 1000 / self.chunk_size))
        self.silence_frames_threshold: int = max(1, int(silence_timeout_ms * self.sample_rate / 1000 / self.chunk_size))
        self.command_initial_wait_frames: int = max(
            1, int(command_initial_wait_timeout_ms * self.sample_rate / 1000 / self.chunk_size)
        )

        # sherpa-onnx 初始化
        self.vad: Optional[sherpa_onnx.VadModel] = None
        self._init_sherpa_onnx()

        # 三階段狀態機
        self._state = TriggerState.IDLE
        # ★★ 2026-08-19：知道「機器人正在講話」★★
        #
        # 平板固定在車上，所以麥克風**一定**會收到 TTS 的聲音，而且又近又大聲。
        # 後果不是「多辨識一句」那麼單純：
        #   VAD 會被持續的 TTS 聲音一路判成「還在講話」-> COMMAND 狀態不結束
        #   -> 同一個 ASR stream 被餵好幾句 -> 黏句、重複、記憶體成長。
        #
        # ★ 但**不能**直接把音訊丟掉：使用者指出「VIP 或訪客不一定可以觸發語音輸入」。
        #   客人常在機器人講到一半時插話，丟掉音訊等於聽不到他們。
        #
        # 折衷：TTS 開始與結束時**強制切句**（把目前累積的送出去、回到 IDLE），
        # 音訊照收。這樣 TTS 那一段會變成一句獨立的（由 ASR 的文字層回音過濾丟掉），
        # 客人插話的部分則是另一句，不會黏在一起。
        self._tts_active = False
        self.create_subscription(Bool, "playback_status", self._playback_cb, 10)
        self._lock = threading.Lock()

        # Idle 階段：連續 VAD 正幀計數，用於檢測語音起點
        self._vad_positive_frames: int = 0

        # Command 階段：初始等待計數器和說話結束檢測
        self._command_wait_frames: int = 0
        self._in_command_initial_wait: bool = False

        # 麥克風錄製器初始化（★ 2026-11-03：改到發布器建好、知道收音來源之後才開，見下方「收音來源」）
        self._audio_buffer = deque(maxlen=15)
        self._recorder: Optional[AudioRecorder] = None

        # 建立 QoS 配置檔
        # ★★ 2026-10-28：depth 5 -> 40 ★★
        #   觸發時把 _audio_buffer 的 15 塊預錄（480 ms）一口氣送出；訂閱端 depth 5 時 DDS 只留最新 5 塊，
        #   **最早的那幾塊（＝句首）被靜默覆蓋**。車上重現：15 則連發、depth 5 只收到 6 則，depth 30 全收。
        #   10/27 實車辨識結果幾乎每句都掉句首 1~2 字（我要開戶→不要開戶、機器人你→人你）就是這個。
        #   訂閱端（speech_recognizer_node）要一起改，兩邊取小的那個才是實際值。
        audio_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=40,
        )

        self.audio_pub = self.create_publisher(AudioData, audio_topic, audio_qos)
        self.triggered_pub = self.create_publisher(Bool, triggered_topic, 10)

        # ── 收音來源（★ 2026-11-03，HMI 的「語音輸入」開關）──────────────────
        #   robot   = 本機麥克風（原本的行為）
        #   browser = 平板錄音：HMI 的 /ws/mic 轉成 remote_mic_audio（16 kHz、pcm_s16le），
        #             切成跟麥克風一樣的 chunk_size 塊、餵進同一個 process_audio_chunk ——
        #             VAD 斷句、預錄緩衝、TTS 邊界切句全部共用，兩種來源行為一致。
        #             這個模式下**不開**本機麥克風（機器人沒接麥克風也能用）。
        #   模式由 latched 話題 voice_input_mode 決定；啟動時最多等 input_mode_wait_sec，
        #   等不到（HMI 沒在跑）就照舊用本機麥克風。
        self.declare_parameter("input_mode_wait_sec", 3.0)
        # 平板斷線（關分頁、WiFi 掉）時 COMMAND 狀態等不到靜音而卡住：超過這麼久沒收到音訊就強制收句
        self.declare_parameter("remote_audio_timeout_sec", 1.0)
        self._remote_timeout = float(self.get_parameter("remote_audio_timeout_sec").value)
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.status_pub = self.create_publisher(String, "voice_input_status", latched)
        self._input_mode: Optional[str] = None      # 收到的設定
        self._active_mode: Optional[str] = None     # 實際生效的來源
        self._remote_buf = np.zeros(0, dtype=np.float32)
        self._remote_last = 0.0
        self._remote_warned = False
        self.create_subscription(String, "voice_input_mode", self._input_mode_cb, latched)
        # ★ 2026-11-03：語音輸入波形（HMI 語音頁的測試用）。每 4 塊發一則，每塊 [峰值, VAD 有聲, 收句中]
        self.monitor_pub = self.create_publisher(
            Float32MultiArray, "voice_input_monitor",
            QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=20))
        self._mon_buf: list = []
        self.create_subscription(AudioData, "remote_mic_audio", self._remote_audio_cb, audio_qos)
        self.create_timer(0.5, self._remote_watchdog)

        # ★ 2026-11-24：收音距離閘門 —— 車頭前方 1 公尺內有人才觸發（說明在 presence_gate.py）。
        #   ★ 一定要在 _apply_input_mode 之前建好：開始收音後，音訊執行緒馬上就會用到它。
        self.declare_parameter("presence_gate_enable", True)
        self.declare_parameter("presence_distance_m", 1.0)
        self.declare_parameter("presence_front_offset_m", 0.31)    # senior_akm：雷射在後輪軸前 0.089 m、車頭在 0.40 m
        self.declare_parameter("presence_half_width_m", 0.6)
        self.declare_parameter("presence_min_points", 3)
        self.declare_parameter("presence_hold_sec", 3.0)
        self.declare_parameter("presence_scan_topic", "/scan")
        # ★ 2026-11-25：收句中門連續關這麼久就收尾（送去辨識）。原本只在「開始收音」那一刻看門，
        #   進入收句後會場人聲不斷就會一直收下去。0 = 不收尾（原本的行為）。
        self.declare_parameter("presence_cut_sec", 2.5)
        self._gate_cut_sec = float(self.get_parameter("presence_cut_sec").value)
        self._gate_closed_since: Optional[float] = None
        self._nav_flag = False
        self._gate_blocked = 0
        self._gate_last_log = 0.0
        # ★ 2026-11-25：閘門物件一律建好，用 _gate_enabled 決定要不要擋 —— 現場才能不重啟就切換
        self._gate_enabled = bool(self.get_parameter("presence_gate_enable").value)

        def gp(name):
            return self.get_parameter(name).value
        self._gate: Optional[PresenceGate] = PresenceGate(
            distance_m=float(gp("presence_distance_m")), front_offset_m=float(gp("presence_front_offset_m")),
            half_width_m=float(gp("presence_half_width_m")), min_points=int(gp("presence_min_points")),
            hold_sec=float(gp("presence_hold_sec")))
        self.create_subscription(LaserScan, str(gp("presence_scan_topic")), self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, self.NAV_ACTIVE_TOPIC, self._nav_active_cb, latched)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        # ★ 2026-11-30：近距離說話判斷（收音靈敏度，說明在 near_voice.py）。啟動時讀 HMI 存的檔（不靠話題，
        #   一次全開時話題常常來不及），之後平板改了用 latched 話題即時換。
        self._near = NearVoiceGate()
        self._near_blocked = 0
        self._near_last_log = 0.0
        self._vad_base = float(self.get_parameter("vad_threshold").value)
        self._vad_now = self._vad_base
        self._apply_sensitivity(self._saved_setting("voice_sensitivity.json", "level", tuple(PRESETS), "normal"))
        self.create_subscription(String, "voice_sensitivity", self._sensitivity_cb, latched)

        wait = float(self.get_parameter("input_mode_wait_sec").value)
        deadline = time.monotonic() + max(0.0, wait)
        while self._input_mode is None and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        mode = self._input_mode
        if mode is None:
            # ★ 2026-11-30：等不到就用 HMI 存的設定，不要退回本機麥克風。一次全開時負載高，3 秒常常等不到
            #   （11/30 實車：平板顯示正在收音，機器人卻一直聽自己的麥克風，平板的聲音全部丟掉）。
            mode = self._saved_setting("voice_settings.json", "input", ("browser", "robot"), "robot")
            self.get_logger().info(f"{wait:.0f} 秒內沒收到 voice_input_mode，先用存檔的設定：{mode}（之後收到會再套用）")
        # 啟動時的本機麥克風照舊「開不起來就讓節點失敗」（不能顯示 ASR 已啟動、實際上沒在收音）
        self._apply_input_mode(mode, fail_loud=True)

        self.get_logger().info("✓ 語音喚醒觸發節點已初始化")
        if self._gate_enabled:
            g = self._gate
            self.get_logger().info(
                f"  收音距離閘門：車頭前方 {g.distance_m:.1f} m、左右 {g.half_width_m:.1f} m 內有人才觸發"
                f"（帶位中、沒有雷射資料時不限；presence_gate_enable:=false 關掉）")
        else:
            self.get_logger().info("  收音距離閘門：關閉（不限距離）")
        self.get_logger().info(f"  發布話題: {audio_topic}")
        self.get_logger().info(f"  發布話題: {triggered_topic}")
        self.get_logger().info(f"  採樣率: {self.sample_rate} Hz")
        self.get_logger().info(f"  語音起點檢測: {speech_start_timeout_ms} ms ({self.speech_start_frames} 幀)")
        self.get_logger().info(f"  靜音結束檢測: {silence_timeout_ms} ms ({self.silence_frames_threshold} 幀)")
        self.get_logger().info(
            f"  Command 初始等待: {command_initial_wait_timeout_ms} ms ({self.command_initial_wait_frames} 幀)"
        )

    def _init_sherpa_onnx(self) -> None:
        """初始化 sherpa-onnx 引擎

        載入 VAD 模型，並轉換喚醒關鍵字為音素格式
        """
        # 初始化 VAD
        try:
            vad_model_dir = get_model_path(
                "vad",
                override=self.get_parameter("vad_model_dir").get_parameter_value().string_value,
                logger=self.get_logger(),
            )
            if vad_model_dir:
                vad_model_path = vad_model_dir / "silero_vad.onnx"
                if vad_model_path.exists():
                    vad_config = sherpa_onnx.VadModelConfig()
                    vad_config.silero_vad.model = str(vad_model_path)
                    vad_config.sample_rate = self.sample_rate
                    vad_config.num_threads = self.vad_num_threads

                    # ★★ 2026-08-14：threshold 原本沒設，吃 sherpa-onnx 預設 0.5，
                    #    在這台車的 SNR 下**太嚴，VAD 一次都觸發不了**。
                    #
                    #    拿一段「ASR 確實認得出『你好请问柜台在哪里』」的 15 秒實錄
                    #    離線掃門檻，正幀比例：
                    #
                    #        0.50（預設） 10/468 =  2%
                    #        0.40         14/468 =  3%
                    #        0.30         14/468 =  3%
                    #        0.20         64/468 = 14%
                    #
                    #    而 `speech_start_timeout` 要求**連續 3 幀**才算語音起點 ——
                    #    2% 且分散的正幀湊不出連續三幀，所以狀態機永遠停在 IDLE，
                    #    `/audio_in` 一則都不會發，看起來像「ASR 壞了」，
                    #    實際上模型與收音都是好的。**全程沒有任何錯誤訊息。**
                    #
                    #    ⚠ 這個值跟 SNR 綁在一起。當時的條件是：麥克風增益 33 dB
                    #    （`run_asr_cc.sh` 的 GAIN=66）、距離約 30~50 cm、底噪 -26.5 dBFS、
                    #    人聲高出 6~13 dB。**換場地或改增益要重新掃這個門檻。**
                    #    調太低的代價是誤觸發（把冷氣聲當人聲），要一起看
                    #    `voice_trigger` 有沒有在沒人講話時亂進 COMMAND。
                    vad_threshold = self.get_parameter("vad_threshold").get_parameter_value().double_value
                    try:
                        vad_config.silero_vad.threshold = vad_threshold
                    except Exception as e:
                        self.get_logger().warning(f"✗ 設定 vad_threshold 失敗，沿用預設: {e}")

                    self.vad = sherpa_onnx.VadModel.create(vad_config)
                    self.get_logger().info(f"✓ VAD 模型已載入（threshold {vad_threshold:.2f}）")
                else:
                    self.get_logger().warning(f"✗ VAD 模型文件不存在: {vad_model_path}")
            else:
                # ★ 2026-09-18：warning -> error。VAD 沒載入時整條語音鏈不動，
                #   但節點照常啟動、麥克風照常錄音，外觀跟「現場很安靜」無法區分。
                self.get_logger().error(
                    "✗ VAD 模型未載入 —— 本節點會正常運行但**永遠不會觸發語音輸入**。"
                    "請依上面的路徑清單確認，或設定 vad_model_dir 參數。"
                )
        except Exception as e:
            self.get_logger().warning(f"✗ 載入 VAD 模型失敗: {e}")

    def _build_mic_mixer(self):
        """依 mic_mode 建立雙麥克風處理器

        Returns:
            (channels, mixer)：channels=1 表示沿用舊的單聲道路徑
        """
        mode = self.get_parameter("mic_mode").get_parameter_value().string_value or "left"
        if mode == "left":
            # ★ 單聲道退路：完全走 2026-08-17 之前的路徑，連 InputStream 都還是
            #   開單聲道，確保行為一個位元組都沒變。
            self.get_logger().info("  雙麥克風模式: left（單聲道擷取，與 2026-08-17 之前完全相同）")
            return 1, None

        # 有預設值了，正常情況不會丟；但參數若被外部覆寫成空陣列還是要接得住。
        try:
            coeffs = list(self.get_parameter("mic_cancel_coeffs").get_parameter_value().double_array_value)
        except Exception:
            coeffs = []
        pre = self.get_parameter("mic_cancel_pre").get_parameter_value().integer_value
        lag = self.get_parameter("mic_lag").get_parameter_value().integer_value
        gain = self.get_parameter("mic_output_gain").get_parameter_value().double_value
        try:
            mixer = DualMicMixer(mode=mode, coeffs=coeffs or None, lag=lag, pre=pre, gain=gain)
        except Exception as e:
            # ★ 任何一步失敗都退回單聲道。這個專題不能因為麥克風處理壞掉就整個沒聲音。
            self.get_logger().error(f"✗ 建立雙麥克風處理器失敗（退回 left 單聲道）: {e}")
            return 1, None

        # ★ 這幾行是實機驗證唯一的憑據（ros2 param get 不算）。
        #   把真正生效的數字全印出來，才能確認參數有吃進去。
        self.get_logger().info(f"  雙麥克風模式: {mode}（雙聲道擷取）")
        if mode == "cancel":
            is_default = len(coeffs) == len(DEFAULT_COEFFS) and all(
                abs(a - b) < 1e-9 for a, b in zip(coeffs, DEFAULT_COEFFS)
            )
            src = "內建驗證過的預設值" if is_default else "外部覆寫"
            self.get_logger().info(
                f"    FIR {len(coeffs)} 抽頭（{src}）  pre={pre}  " f"係數最大絕對值 {max(abs(c) for c in coeffs):.2f}"
            )
            self.get_logger().info("    預期：底噪 -13.6 dB、人聲 -5.4 dB -> SNR 淨賺 +8.2 dB（正前方）")
        elif mode == "beamform":
            self.get_logger().info(f"    lag={lag}（2 = 指向車子側面，不是正前方）")
        gain_db = 20.0 * math.log10(gain) if gain > 0 else float("-inf")
        self.get_logger().info(f"    輸出補回增益: x{gain:.2f}（{gain_db:+.2f} dB）")
        return 2, mixer

    def _init_recorder(self) -> None:
        """初始化並啟動麥克風錄製器

        建立 AudioRecorder 實例並啟動音訊捕獲
        """
        last_error = None
        # 給秒數時多留一次機會，用來退回 'high'（見下方 except）
        extra = 0 if isinstance(self.audio_latency, str) else 1
        for attempt in range(self.device_open_retries + extra):
            try:
                device = self.device
                if self.device_name_match:
                    import sounddevice as sd
                    match = next(
                        (
                            index for index, item in enumerate(sd.query_devices())
                            if item["max_input_channels"] > 0
                            and self.device_name_match.upper() in item["name"].upper()
                        ),
                        None,
                    )
                    if match is None:
                        raise RuntimeError(f"找不到輸入裝置：{self.device_name_match}")
                    device = match
                    self.device = device
                channels, mixer = self._build_mic_mixer()
                self._recorder = AudioRecorder(
                    sample_rate=self.sample_rate,
                    chunk_size=self.chunk_size,
                    device=device,
                    audio_callback=self.process_audio_chunk,
                    logger=self.get_logger(),
                    channels=channels,
                    mono_mixer=mixer,
                    latency=self.audio_latency,  # ★ 2026-10-21：原本 recorder 內寫死 "low"
                    rt_priority=self.get_parameter("audio_rt_priority").get_parameter_value().integer_value,
                )
                self._recorder.start()
                self.get_logger().info(f"✓ 麥克風錄製已啟動（device={device}）")
                return
            except Exception as exc:  # noqa: BLE001
                last_error = exc
                self._recorder = None
                # ★ 2026-10-27：預設改成給秒數（0.2）之後，萬一這個裝置不接受，退回 "high"（10/21~27 實車一直能開的設定）
                #   再試，最差就是跟以前一樣，不會讓整條 ASR 起不來。
                if not isinstance(self.audio_latency, str):
                    self.get_logger().warning(
                        f"麥克風用 latency={self.audio_latency!r} 開不起來（{exc}），退回 'high' 再試")
                    self.audio_latency = "high"
                    continue
                if attempt + 1 < self.device_open_retries:
                    delay = 0.25 * (2 ** attempt)
                    self.get_logger().warning(
                        f"麥克風開啟失敗，{delay:.2f} 秒後重試 ({attempt + 1}/{self.device_open_retries})：{exc}"
                    )
                    time.sleep(delay)
        # 不能只寫 log 後繼續：那會讓 HMI 顯示 ASR 已啟動，但其實完全沒有收音。
        raise RuntimeError(f"初始化麥克風錄製器失敗（重試耗盡）：{last_error}")

    def _stop_recorder(self) -> None:
        """停止麥克風錄製

        停止音訊捕獲並釋放資源
        """
        if self._recorder:
            try:
                self._recorder.stop()
                self.get_logger().info("✓ 麥克風錄製已停止")
            except Exception as e:
                self.get_logger().error(f"✗ 停止麥克風錄製失敗: {e}")

    # ── 收音來源切換（★ 2026-11-03）──────────────────────────────

    def _publish_status(self, text: str) -> None:
        self.status_pub.publish(String(data=text))

    def _input_mode_cb(self, msg: String) -> None:
        mode = msg.data.strip().lower()
        if mode not in ("browser", "robot"):
            self.get_logger().warning(f"voice_input_mode 收到不認得的值：{msg.data!r}")
            return
        self._input_mode = mode
        # ★ 2026-11-30：啟動完成之後才到的「第一則」也要套用。以前第一則一律只記下來，晚到就永遠沒有切換。
        #   啟動中（_active_mode 還是 None）只記下來，由 __init__ 套用。
        if self._active_mode is not None:
            self._apply_input_mode(mode, fail_loud=False)

    def _saved_setting(self, filename: str, key: str, allowed: tuple, default: str) -> str:
        """HMI 存在 ~/.smartnav 的設定；沒有檔、讀不懂、值不認得都回 default"""
        try:
            data = json.loads((Path.home() / ".smartnav" / filename).read_text(encoding="utf-8"))
            value = data.get(key)
        except (OSError, ValueError, AttributeError):
            return default
        return value if value in allowed else default

    def _sensitivity_cb(self, msg: String) -> None:
        self._apply_sensitivity(msg.data.strip())

    def _apply_sensitivity(self, level: str) -> None:
        """收音靈敏度：normal／noisy／very_noisy（near_voice.PRESETS）。即時生效，不用重開語音"""
        preset = PRESETS.get(level)
        if preset is None:
            self.get_logger().warning(f"voice_sensitivity 收到不認得的值：{level!r}")
            return
        self._near = NearVoiceGate(margin_db=preset["margin_db"])
        # 相機麥克風聲音小，門檻本來就低（0.25）：「一般」維持啟動時的值，另外兩段只會更嚴
        want = self._vad_base if level == "normal" else max(self._vad_base, preset["vad_threshold"])
        if want != self._vad_now and self.vad is not None:
            vad = self._make_vad(want)
            if vad is not None:
                self.vad, self._vad_now = vad, want
        self.get_logger().info(
            f"收音靈敏度：{preset['label']}（"
            + (f"要比背景大 {preset['margin_db']:.0f} dB" if preset["margin_db"] > 0 else "不看音量，內容由辨識節點判斷")
            + f"、VAD 門檻 {self._vad_now:.2f}）")

    def _make_vad(self, threshold: float):
        try:
            model_dir = get_model_path(
                "vad", override=self.get_parameter("vad_model_dir").get_parameter_value().string_value,
                logger=self.get_logger())
            config = sherpa_onnx.VadModelConfig()
            config.silero_vad.model = str(model_dir / "silero_vad.onnx")
            config.silero_vad.threshold = threshold
            config.sample_rate = self.sample_rate
            config.num_threads = self.vad_num_threads
            return sherpa_onnx.VadModel.create(config)
        except Exception as e:  # noqa: BLE001 — 換不成就沿用原本的，不能讓收音停掉
            self.get_logger().error(f"✗ 換 VAD 門檻失敗，沿用 {self._vad_now:.2f}：{e}")
            return None

    def _near_allows(self, audio: np.ndarray, speech: bool, in_command: bool) -> bool:
        """VAD 有聲時，這一塊算不算近距離說話。擋下時累計，log 每 10 秒最多一行"""
        near = getattr(self, "_near", None)
        if near is None or not near.enabled:
            return speech
        ok = near.update(audio, in_command)
        if speech and not ok and not in_command:
            self._near_blocked += 1
            now = time.monotonic()
            if now - self._near_last_log >= 10.0:
                self._near_last_log = now
                self.get_logger().info(
                    f"🔇 有人聲但不夠近（比背景大 {near.level - near.floor:.0f} dB，要 {near.margin_db:.0f}）：不收"
                    f"（累計 {self._near_blocked * 0.032:.0f} 秒）")
        return speech and ok

    def _cut_current_utterance(self) -> None:
        """正在收句時強制收尾（送 is_final），回到 IDLE"""
        with self._lock:
            in_command = self._state == TriggerState.COMMAND
        if in_command:
            self._publish_audio(np.zeros(self.chunk_size, dtype=np.float32), is_final=True)
            self._set_state(TriggerState.IDLE)

    def _apply_input_mode(self, mode: str, fail_loud: bool) -> None:
        if mode == self._active_mode:
            return
        self._cut_current_utterance()
        if mode == "browser":
            self._stop_recorder()
            self._recorder = None
            self._remote_buf = np.zeros(0, dtype=np.float32)
            self._active_mode = "browser"
            self.get_logger().info("收音來源：平板錄音（remote_mic_audio），本機麥克風已關閉")
            self._publish_status("browser")
            return
        try:
            self._init_recorder()
        except Exception as exc:  # noqa: BLE001
            self._active_mode = "robot"
            self._publish_status(f"robot:error:{exc}")
            if fail_loud:
                raise
            self.get_logger().error(f"切到本機麥克風失敗：{exc}")
            return
        self._active_mode = "robot"
        self.get_logger().info("收音來源：本機麥克風")
        self._publish_status("robot:ok")

    def _remote_audio_cb(self, msg: AudioData) -> None:
        if self._active_mode != "browser":
            return
        if msg.format != "pcm_s16le" or msg.channels != 1 or msg.sample_rate != self.sample_rate:
            if not self._remote_warned:
                self._remote_warned = True
                self.get_logger().warning(
                    f"平板音訊格式不對（{msg.format}、{msg.channels} 聲道、{msg.sample_rate} Hz），"
                    f"要 pcm_s16le、1 聲道、{self.sample_rate} Hz —— 丟棄")
            return
        audio = AudioCodec.decode_pcm_s16le(bytes(msg.data))
        self._remote_last = time.monotonic()
        buf = np.concatenate([self._remote_buf, audio.astype(np.float32).reshape(-1)])
        n = self.chunk_size
        while len(buf) >= n:
            self.process_audio_chunk(buf[:n].copy())
            buf = buf[n:]
        self._remote_buf = buf

    def _nav_watchdog(self) -> None:
        """導航在「帶位中」掛掉時沒有人會再發 False，閘門會以為還在帶位而一直開著 → 發布端不見就復位

        做法比照 smartnav_vision 的 face_embedding_node._nav_watchdog。
        """
        if not self._nav_flag:
            return
        try:
            if self.count_publishers(self.NAV_ACTIVE_TOPIC) > 0:
                return
        except Exception:  # noqa: BLE001 —— 查不到就當作正常
            return
        self._nav_flag = False
        self._gate.set_navigating(False)
        self.get_logger().warning("⚠ /navigation_active 的發布端消失（導航節點掛了？）→ 收音距離閘門恢復正常判斷")

    def _remote_watchdog(self) -> None:
        self._nav_watchdog()
        if self._active_mode != "browser" or self._remote_last == 0.0:
            return
        if time.monotonic() - self._remote_last > self._remote_timeout:
            with self._lock:
                in_command = self._state == TriggerState.COMMAND
            if in_command:
                self.get_logger().info("平板音訊中斷，強制收句")
                self._cut_current_utterance()
            self._remote_buf = np.zeros(0, dtype=np.float32)
            self._remote_last = 0.0

    def _playback_cb(self, msg: Bool) -> None:
        """機器人開始／結束講話。★ 在**邊界**強制切句，不丟音訊。"""
        active = bool(msg.data)
        if active == self._tts_active:
            return
        self._tts_active = active
        with self._lock:
            in_command = self._state == TriggerState.COMMAND
        if in_command:
            # 邊界切句：讓 ASR 收到 is_final，把目前這段收乾淨，
            # 否則 TTS 的聲音會跟客人的話黏在同一個 stream 裡。
            #
            # ★ `_set_state(IDLE)` 本身**不會**送 is_final（只是重置計數器），
            #   所以要自己補一個帶 is_final 的音訊塊。
            # ★ 不能送空陣列 —— 辨識端 `if len(audio) == 0: return`
            #   會直接丟掉，連 is_final 都不會處理。送一小段靜音。
            self.get_logger().info(f"🔀 TTS {'開始' if active else '結束'}，強制切句（音訊照收，客人仍可插話）")
            self._publish_audio(np.zeros(512, dtype=np.float32), is_final=True)
            self._set_state(TriggerState.IDLE)

    def _scan_cb(self, msg: LaserScan) -> None:
        self._gate.on_scan(msg.angle_min, msg.angle_increment, msg.ranges, msg.range_min, msg.range_max)

    NAV_ACTIVE_TOPIC = "/navigation_active"

    def _nav_active_cb(self, msg: Bool) -> None:
        self._nav_flag = bool(msg.data)
        self._gate.set_navigating(msg.data)

    def _on_set_parameters(self, params) -> SetParametersResult:
        """現場可調：閘門開關、距離、收尾秒數（改了就真的生效，不只是 param get 變）"""
        for p in params:
            if p.name == "presence_gate_enable":
                self._gate_enabled = bool(p.value)
                self._gate_closed_since = None
                self.get_logger().info(f"收音距離閘門：{'開' if self._gate_enabled else '關（不限距離）'}")
            elif p.name == "presence_distance_m":
                self._gate.distance_m = float(p.value)
                self.get_logger().info(f"收音距離閘門：{self._gate.distance_m:.1f} m")
            elif p.name == "presence_cut_sec":
                self._gate_cut_sec = float(p.value)
        return SetParametersResult(successful=True)

    def _gate_should_cut(self) -> bool:
        """正在收句，而門已經連續關了 presence_cut_sec → 該收尾了（帶位中、沒有雷射資料時門本來就是開的）"""
        if not getattr(self, "_gate_enabled", False) or self._gate_cut_sec <= 0:
            return False
        if self._gate.is_open()[0]:
            self._gate_closed_since = None
            return False
        now = time.monotonic()
        if self._gate_closed_since is None:
            self._gate_closed_since = now
        return now - self._gate_closed_since >= self._gate_cut_sec

    def _gate_allows(self) -> bool:
        """收音距離閘門開著嗎（沒啟用＝開著）。擋下時累計，log 每 10 秒最多一行。"""
        gate = getattr(self, "_gate", None)
        if gate is None or not getattr(self, "_gate_enabled", False):
            return True
        ok, why = gate.is_open()
        if ok:
            return True
        self._gate_blocked += 1
        now = time.monotonic()
        if now - self._gate_last_log >= 10.0:
            self._gate_last_log = now
            self.get_logger().info(f"🔇 有人聲但{why}：不收（累計 {self._gate_blocked} 次）")
        return False

    def _set_state(self, new_state: TriggerState) -> None:
        """轉移到新狀態

        Args:
            new_state: 目標狀態
        """
        with self._lock:
            if self._state == new_state:
                return

            old_state = self._state
            self._state = new_state

            # 日誌輸出
            transition_str = f"{old_state.value.upper()} -> {new_state.value.upper()}"
            self.get_logger().info(f"[狀態轉移] {transition_str}")

            # 狀態開始初始化
            self._on_state_enter(new_state)

    def _on_state_enter(self, state: TriggerState) -> None:
        """處理進入新狀態時的初始化

        根據新狀態重置相關計數器和狀態變數

        Args:
            state: 新狀態
        """
        if state == TriggerState.IDLE:
            self._vad_positive_frames = 0
            self._silence_frames = 0
            self._command_wait_frames = 0
            self._in_command_initial_wait = False
        elif state == TriggerState.COMMAND:
            self._gate_closed_since = None
            self._silence_frames = 0
            self._command_wait_frames = 0
            self._in_command_initial_wait = True

    def _publish_audio(self, audio: np.ndarray, is_final: bool = False) -> None:
        """發佈音訊數據

        Args:
            audio: 音訊數據 (float32 numpy array)
            is_final: 是否為最終語音塊（語音已結束）
        """
        try:
            valid, error = validate_audio_data(audio, self.sample_rate)
            if not valid:
                self.get_logger().warning(f"✗ 無效的音訊數據，無法發佈: {error}")
                return

            if self.output_format == "pcm_s16le":
                audio_bytes = AudioCodec.encode_pcm_s16le(audio)
                format_str = "pcm_s16le"
            elif self.output_format == "pcm_s32le":
                audio_bytes = AudioCodec.encode_pcm_s32le(audio)
                format_str = "pcm_s32le"
            elif self.output_format == "pcm_f32le":
                audio_bytes = AudioCodec.encode_pcm_f32le(audio)
                format_str = "pcm_f32le"
            else:
                self.get_logger().warning(f"✗ 不支援的音訊格式: {self.output_format}")
                return

            msg = AudioData()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "microphone"
            msg.data = audio_bytes
            msg.format = format_str
            msg.sample_rate = self.sample_rate
            msg.channels = 1
            msg.is_final = is_final

            self.audio_pub.publish(msg)

        except Exception as e:
            self.get_logger().error(f"✗ 發佈音訊失敗: {e}")

    def process_audio_chunk(self, audio: np.ndarray) -> bool:
        """處理音訊塊並進行三階段狀態機轉移

        執行喚醒檢測，根據當前狀態進行相應的處理，發佈音訊或觸發事件

        Args:
            audio: 音訊數據 (float32 numpy array)

        Returns:
            bool: 是否觸發喚醒
        """
        triggered = False
        # ★ 2026-10-21：這一塊是不是「觸發的那一塊」—— 它已經隨緩衝送出，COMMAND 分支不能再送（見下方）
        just_triggered = False

        # 確保 audio 為 float32
        if audio.dtype != np.float32:
            if audio.dtype == np.int16:
                audio = audio.astype(np.float32) / 32768.0
            else:
                audio = audio.astype(np.float32)

        # 執行 VAD
        speech_detected = False
        if self.vad:
            try:
                audio_list = audio.tolist()
                speech_detected = self.vad.is_speech(audio_list)

            except Exception as e:
                self.get_logger().error(f"✗ VAD 檢測失敗: {e}")
                return False

        # ============ 三階段狀態機邏輯 ============

        # Idle 階段
        with self._lock:
            current_state = self._state

        # ★ 2026-11-30：不夠近的人聲當成沒有聲音（收句中也是，旁人一直講這句才結束得了）
        speech_detected = self._near_allows(audio, speech_detected, current_state == TriggerState.COMMAND)

        # ★ 2026-11-03：波形監看（便宜：一個 max、三個 float；沒人訂閱時 DDS 也不送出去）
        mon = getattr(self, "_mon_buf", None)
        if mon is not None:
            mon.extend((float(np.max(np.abs(audio))) if audio.size else 0.0,
                        1.0 if speech_detected else 0.0,
                        1.0 if current_state == TriggerState.COMMAND else 0.0))
            if len(mon) >= 12:
                self._mon_buf = []
                # 麥克風回呼在 sounddevice 自己的執行緒：關機時 context 先收掉、回呼還會再跑幾拍
                if self.context.ok():
                    try:
                        self.monitor_pub.publish(Float32MultiArray(data=mon))
                    except Exception:  # noqa: BLE001 —— 監看資料掉了無所謂，不能影響收音
                        pass

        if current_state == TriggerState.IDLE:
            self._audio_buffer.append(audio)
            if speech_detected:
                self._vad_positive_frames += 1
                self.get_logger().debug(f"[IDLE] VAD 正幀計數: {self._vad_positive_frames}/{self.speech_start_frames}")
                if self._vad_positive_frames >= self.speech_start_frames and not self._gate_allows():
                    self._vad_positive_frames = 0       # 前方沒人：這段人聲不收（預錄緩衝照樣滾動）
                elif self._vad_positive_frames >= self.speech_start_frames:
                    # VAD 連續正幀達到閾值，轉入 Command 階段
                    self._set_state(TriggerState.COMMAND)

                    for buffered_audio in self._audio_buffer:
                        self._publish_audio(buffered_audio)
                    self._audio_buffer.clear()
                    just_triggered = True  # 目前這塊在上面 append 進緩衝、已經送出了

                    self.get_logger().info(f"語音起點檢測 (連續 {self._vad_positive_frames} 幀語音)")
            else:
                if self._vad_positive_frames > 0:
                    self.get_logger().debug(f"[IDLE] VAD 正幀計數重置 (從 {self._vad_positive_frames} 幀)")
                self._vad_positive_frames = 0

        # Command 階段
        with self._lock:
            current_state = self._state

        if current_state == TriggerState.COMMAND and not just_triggered and self._gate_should_cut():
            self._publish_audio(audio, is_final=True)
            self._set_state(TriggerState.IDLE)
            self.get_logger().info(f"🔇 前方已沒人 {self._gate_cut_sec:.1f} 秒，這句收尾送去辨識")
            return triggered

        if current_state == TriggerState.COMMAND:
            if self._in_command_initial_wait:
                # 初始等待期：累積幀數直到超過初始等待時長
                self._command_wait_frames += 1
                # ★★ 2026-10-21：觸發的那一塊不能再送一次 ★★
                #   IDLE 分支先把目前這塊 append 進 _audio_buffer、達門檻時整批送出；
                #   同一次呼叫往下走到這裡，原本又 _publish_audio(audio) 一次
                #   -> 同一段 32 ms 進辨識器兩次 = 段首疊字的來源之一。
                #   10/20 實車：段首就疊字的段 14.3%，其他位置每對相鄰字也有 11.0% ——
                #   所以這只修得到段首這一份，其餘疊字的根因要靠除錯錄音
                #   （speech_recognizer 的 debug_wav_dir）查。
                #   計數照加：初始等待的長度跟以前一模一樣。
                if not just_triggered:
                    self._publish_audio(audio)
                if self._command_wait_frames >= self.command_initial_wait_frames:
                    # 初始等待期結束，開始監測說話結束
                    self._in_command_initial_wait = False
                    self._silence_frames = 0
                    self.get_logger().debug(
                        f"[Command] 初始等待期結束 ({self._command_wait_frames} 幀)，"
                        f"開始監測語音結束 (靜音閾值: {self.silence_frames_threshold} 幀)"
                    )
            else:
                # 監測說話結束
                if speech_detected:
                    self._silence_frames = 0
                    self._publish_audio(audio)
                    self.get_logger().debug("[Command] 偵測到語音，靜音計數重置")
                else:
                    self._silence_frames += 1
                    if self._silence_frames >= self.silence_frames_threshold:
                        # 語音結束，發佈最終塊
                        self._publish_audio(audio, is_final=True)
                        # 重置回 IDLE 狀態，供下一次喚醒
                        self._set_state(TriggerState.IDLE)
                        self.get_logger().info("VAD 檢測說話結束，重置為 IDLE")
                    else:
                        self._publish_audio(audio)

        return triggered


def main(args: Optional[list] = None) -> None:
    """語音喚醒觸發節點進入點"""
    rclpy.init(args=args)
    node = VoiceTriggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_recorder()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
