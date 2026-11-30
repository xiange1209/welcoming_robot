"""近距離說話判斷：比背景人聲大一截才算對著麥克風說話（★ 2026-11-30 展場）。

使用者：「明天現場很吵雜 我該如何正確的辨識到前方的用戶說話」「語音閥值 現在還是太靈敏」。
VAD 只分「人聲／不是人聲」，分不出是前面這位還是旁邊的人；雷射閘門在攤位也幾乎永遠開著（桌子、人群都在
1 公尺內）。能分的只有音量：嘴巴離平板 20～30 公分，會比 1.5 公尺外的人聲大 10 dB 以上。

做法：持續估計背景（最近 floor_sec 秒、不在收句中的音量中位數，包含旁人的聊天聲），
  開始收：VAD 有聲，而且音量 ≥ 背景 + margin_db，也不低於 min_dbfs；
  收句中：音量比「這位說話者自己」低 drop_db 以上就當成安靜 —— 不然旁人一直講，這一句永遠不會結束。
用相對值而不是固定音量：平板的自動增益會把整體放大縮小，但它調得慢，開口那一下的落差還在；
收句中改跟說話者自己比，是因為開口後自動增益會把整體壓低，跟背景比會把句尾切掉（離線模擬切掉 1～3 秒）。

margin_db = 0 就是關閉（行為跟以前完全一樣）。

★ 限制：安靜的房間裡背景很低，遠處只有一個人講話一樣會超過 margin；那種情況要靠 min_dbfs 或按麥克風鈕關掉收音。
"""

import math
from collections import deque

import numpy as np

# 平板「系統開關」上的三段。★ 2026-11-30 下午：三段的音量判斷都關掉（margin_db 0），「吵雜／很吵」改成看內容
# （service_gate.py）。原因是真的平板量出來的：
#   - 相對背景 +9 dB 在實驗室觸發 13 次/分（「一般」1.8 次）：平板降噪讓安靜時背景只有 -65 dBFS，任何人聲都算「大一截」；
#   - 改用絕對音量也不行：20 公分 -1～-12 dBFS、1.5 公尺 -6～-16 dBFS 重疊（自動增益會放大遠的聲音）。
# 中午的離線模擬（9 dB 17/42 句）沒有模擬到平板的降噪，不能當依據。判斷的程式留著：換成沒有自動增益的麥克風時用得到。
PRESETS = {
    "normal": {"label": "一般", "vad_threshold": 0.5, "margin_db": 0.0},
    "noisy": {"label": "吵雜", "vad_threshold": 0.5, "margin_db": 0.0},
    "very_noisy": {"label": "很吵", "vad_threshold": 0.5, "margin_db": 0.0},
}


class NearVoiceGate:
    def __init__(self, margin_db: float = 0.0, drop_db: float = 9.0, min_dbfs: float = -55.0, floor_sec: float = 8.0,
                 chunk_sec: float = 0.032, on_frames: int = 3, keep_frames: int = 9):
        self.margin_db, self.drop_db, self.min_dbfs = float(margin_db), float(drop_db), float(min_dbfs)
        self._levels = deque(maxlen=max(8, int(floor_sec / chunk_sec)))     # 背景：不在收句中的每一塊
        self._talk = deque(maxlen=int(2.5 / chunk_sec))                     # 說話者：收句中、算近的每一塊
        self._recent = deque(maxlen=max(on_frames, keep_frames))
        self._on, self._keep = int(on_frames), int(keep_frames)
        self.level = self.floor = -100.0

    @staticmethod
    def dbfs(audio: np.ndarray) -> float:
        rms = float(np.sqrt(np.mean(np.square(audio, dtype=np.float64)))) if audio.size else 0.0
        return 20.0 * math.log10(max(rms, 1e-5))

    @property
    def enabled(self) -> bool:
        return self.margin_db > 0.0

    def update(self, audio: np.ndarray, in_command: bool) -> bool:
        """每一塊都要呼叫（背景才估得準）。回傳這一塊算不算「近距離說話」；關閉時永遠回 True"""
        return self.update_level(self.dbfs(audio), in_command) if self.enabled else True

    def update_level(self, db: float, in_command: bool) -> bool:
        self._recent.append(db)
        recent = list(self._recent)
        if in_command:
            # 收句中跟「說話者自己」比：開口後平板的自動增益會把整體壓低，跟開口前的背景比會把句尾切掉。
            # 看最近 0.3 秒的最大值，字與字之間的空隙不算掉下來。
            self.level = max(recent[-self._keep:])
            talker = float(np.median(self._talk)) if self._talk else self.level
            near = self.level >= talker - self.drop_db
            if near:
                self._talk.append(self.level)
            return near
        self._talk.clear()
        self.level = float(np.mean(recent[-self._on:]))     # 開口看 3 塊平均，擋掉一下子的敲擊聲
        self.floor = float(np.median(self._levels)) if len(self._levels) >= 8 else self.level
        near = self.level >= self.floor + self.margin_db and self.level >= self.min_dbfs
        if not near:                                        # 夠近的聲音不拿來墊高背景
            self._levels.append(db)
        return near
