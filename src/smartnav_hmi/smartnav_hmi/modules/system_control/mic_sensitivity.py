"""收音靈敏度（★ 2026-11-30）：平板快捷鈕選一般／吵雜／很吵。

存在 ~/.smartnav/voice_sensitivity.json（語音節點啟動時直接讀檔），並用 latched 話題 voice_sensitivity
廣播（語音已經開著時即時生效）。規則在 smartnav_audio/service_gate.py（看句子內容），這裡只管選哪一段。
"""

import json
from pathlib import Path

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

LEVELS = {
    "normal": ("一般", "安靜的地方用：聽到什麼都會回答"),
    "noisy": ("吵雜", "會場用：只回答跟服務有關的句子（開戶、掛失、帶位、幾點、你好…），旁人聊天不理會"),
    "very_noisy": ("很吵", "人很多時用：跟「吵雜」一樣，但連單純的「你好」也不理會"),
}


class MicSensitivity:
    def __init__(self, node, path: Path = None):
        self._node = node
        self.path = path or Path.home() / ".smartnav" / "voice_sensitivity.json"
        self._pub = node.create_publisher(String, "voice_sensitivity", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self._pub.publish(String(data=self.level()))

    def level(self) -> str:
        try:
            value = json.loads(self.path.read_text(encoding="utf-8")).get("level")
        except (OSError, ValueError, AttributeError):
            value = None
        return value if value in LEVELS else "normal"

    def select(self, level: str) -> str:
        if level not in LEVELS:
            raise ValueError(f"沒有這個靈敏度：{level!r}")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps({"level": level}), encoding="utf-8")
        tmp.replace(self.path)
        self._pub.publish(String(data=level))
        text = f"收音靈敏度改成「{LEVELS[level][0]}」：{LEVELS[level][1]}"
        self._node.get_logger().info(f"🎤 {text}")
        return text
