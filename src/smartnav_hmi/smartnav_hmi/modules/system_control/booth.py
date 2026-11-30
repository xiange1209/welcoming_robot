"""展場設定（★ 2026-11-30）：「示範模式（不行駛）」按下時寫入，「全部開啟」按下時還原成按之前的內容。

寫入的東西（全部在 ~/.smartnav）：
  access_policy.json    vip_grace_sec 0、no_drive true（其他鍵照留）。nav_arbiter 每次要求都重讀，寫了就生效
  bank_reception.json   迎賓秒數。迎賓單元啟動時才讀，所以內容有變、單元又開著時要重開它
  voice_settings.json   語音輸入、輸出都用平板（經過 HMI 的 VoiceSettings，才會同時廣播給收音與朗讀）

★ 順序決定失敗時停在哪一邊：寫入時先寫 no_drive（寫不進去就整個不做），還原時 no_drive 最後才解除 ——
  中途任何一步失敗，結果都是「車不會動」，不會變成以為不行駛、其實會走。
★ 按之前的內容存在 booth_backup.json（存在＝目前是展場設定）。連按兩次示範模式不會把備份蓋成展場設定。
"""

import base64
import json
import os
import time
from pathlib import Path
from typing import Callable, Dict, Optional

POLICY = "access_policy.json"
RECEPTION = "bank_reception.json"
VOICE = "voice_settings.json"

MODE_NO_DRIVE, MODE_NORMAL = "示範模式（不行駛）", "一般模式（會行駛）"
BOOTH_POLICY = {"vip_grace_sec": 0, "no_drive": True}
BOOTH_RECEPTION = {"cooldown_sec": 30, "regreet_absent_sec": 30, "vip_shadow_sec": 12, "quiet_after_talk_sec": 5}
BOOTH_VOICE = {"output": "browser", "input": "browser"}


class BoothSettings:
    def __init__(self, home: Optional[Path] = None, get_voice: Optional[Callable[[], Dict]] = None,
                 set_voice: Optional[Callable[[str, str], None]] = None):
        self.home = Path(home) if home else Path.home() / ".smartnav"
        self._get_voice = get_voice
        self._set_voice = set_voice

    # ── 檔案 ──────────────────────────────────────────────
    @property
    def backup_path(self) -> Path:
        return self.home / "booth_backup.json"

    def _read(self, name: str) -> Optional[bytes]:
        try:
            return (self.home / name).read_bytes()
        except FileNotFoundError:
            return None

    def _write(self, path: Path, data: bytes) -> None:
        """原子替換、落到磁碟：展場直接拔電也不會留下半個檔（讀不懂的規則檔會被當成預設＝可以行駛）"""
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(path.name + ".booth_tmp")
        with open(tmp, "wb") as fh:
            fh.write(data)
            fh.flush()
            os.fsync(fh.fileno())
        if path.exists():
            os.chmod(tmp, path.stat().st_mode & 0o777)
        os.replace(tmp, path)

    def _json(self, name: str) -> dict:
        raw = self._read(name)
        try:
            data = json.loads((raw or b"{}").decode("utf-8-sig"))
        except (ValueError, UnicodeDecodeError):
            return {}
        return data if isinstance(data, dict) else {}

    # ── 狀態 ──────────────────────────────────────────────
    def active(self) -> bool:
        """目前是不是展場設定（有備份可以還原）"""
        return self.backup_path.is_file()

    def no_drive(self) -> bool:
        """nav_arbiter 現在會不會擋行駛（畫面顯示用）。

        不看有沒有備份，看它真正在讀的那個鍵；讀法也跟 smartnav_brain.access_policy.load_policy 一樣
        （讀不懂＝當作會行駛），畫面才不會寫「不行駛」而車其實會走。
        """
        try:
            return bool(json.loads((self.home / POLICY).read_text(encoding="utf-8")).get("no_drive"))
        except (OSError, ValueError, AttributeError):
            return False

    def _backup(self) -> dict:
        data = json.loads(self.backup_path.read_text(encoding="utf-8"))
        if not isinstance(data, dict) or not isinstance(data.get("files"), dict):
            raise ValueError(f"{self.backup_path.name} 的內容不對")
        return data

    def reception_changes_on_apply(self) -> bool:
        return self._json(RECEPTION) != BOOTH_RECEPTION

    def reception_changes_on_restore(self) -> bool:
        if not self.active():
            return False
        try:
            old = self._backup()["files"].get(RECEPTION)
        except (OSError, ValueError):
            return True
        return (None if old is None else base64.b64decode(old)) != self._read(RECEPTION)

    # ── 寫入／還原 ────────────────────────────────────────
    def apply(self) -> str:
        """寫入展場設定。任何一步失敗就丟例外（呼叫端不可以繼續把功能開起來）"""
        if not self.active():
            files = {n: self._read(n) for n in (POLICY, RECEPTION, VOICE)}
            backup = {
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "files": {n: None if b is None else base64.b64encode(b).decode("ascii") for n, b in files.items()},
                "voice": dict(self._get_voice()) if self._get_voice else {},
            }
            self._write(self.backup_path, json.dumps(backup, ensure_ascii=False, indent=1).encode("utf-8"))
        policy = {**self._json(POLICY), **BOOTH_POLICY}
        self._write(self.home / POLICY, json.dumps(policy, ensure_ascii=False, indent=2).encode("utf-8"))
        if self._json(POLICY).get("no_drive") is not True:
            raise OSError("access_policy.json 寫完讀回來不是「不行駛」")
        self._write(self.home / RECEPTION, json.dumps(BOOTH_RECEPTION, ensure_ascii=False, indent=2).encode("utf-8"))
        if self._set_voice:
            self._set_voice(BOOTH_VOICE["output"], BOOTH_VOICE["input"])
        return "展場設定已寫入：不行駛、貴賓寬限 0、迎賓秒數、語音輸入輸出都用平板"

    def restore(self) -> str:
        """還原成按示範模式之前的內容（原本沒有的檔就刪掉）。沒有備份＝本來就不是展場設定，什麼都不做"""
        if not self.active():
            return "不是展場設定，沒有東西要還原"
        backup = self._backup()
        voice = backup.get("voice") or {}
        if self._set_voice and voice.get("output") and voice.get("input"):
            self._set_voice(voice["output"], voice["input"])      # 會寫檔並廣播；下面再把檔案內容還原成原樣
        for name in (VOICE, RECEPTION, POLICY):                   # no_drive 最後才解除
            old = backup["files"].get(name)
            path = self.home / name
            if old is not None:
                self._write(path, base64.b64decode(old))
            elif path.exists():
                path.unlink()
        self.backup_path.unlink()
        return f"已還原成 {backup.get('saved_at', '按示範模式之前')} 的設定"
