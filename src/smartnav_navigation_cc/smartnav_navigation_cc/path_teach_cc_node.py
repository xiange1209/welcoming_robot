#!/usr/bin/env python3
"""教導-重現（Teach & Repeat）：錄下人開過的路徑，之後照著重播。

## 為什麼要這個

自動規劃在這台車上有幾個難以繞開的問題：

- 阿克曼底盤最小轉彎半徑 0.8 m，測試環境走廊只有 0.99 m 寬，掉頭需要 1.6 m
- MPPI 的預測視野 = time_steps(20) x model_dt(0.1) = 2.0 秒，
  以 vx_max 0.25 m/s 計算只能看到 0.5 公尺 —— **比完成一次轉彎所需的
  1.26 公尺還短**，控制器看不到「轉完之後會如何」
- 規劃器 tolerance 0.5 m 與 goal_checker 的 xy 0.25 m 是串接疊加的，
  最壞情況終點誤差 0.75 公尺
- Pi 4 的 CPU 吃緊，MPPI 每週期要算 400 條軌跡 x 20 步

而人開過的路徑有一個很強的性質：**它物理上保證可行**。不會出現
「理論上算得出來、實際開不過去」的路徑，也不需要即時最佳化。
對固定場地的展示（大廳 -> 接待點 -> 洗手間）這是更可靠的做法。

## 錄的是位姿不是指令 —— 這個差別很關鍵

「錄下 cmd_vel 再重播」是**開迴路**：輪胎打滑、地板材質、電池電壓下降
都會讓實際軌跡偏離，而且沒有任何機制發現偏了。走 10 公尺累積 1 度的
朝向誤差就是 17 公分側向偏移，在 0.99 m 走廊裡足以撞牆。

這裡錄的是 `map -> base_footprint` 的**位姿序列**，重播時用 AMCL 的當前
位置算橫向偏差，用純追蹤持續修回去。誤差被綁定在 AMCL 的定位精度上
（走廊裡約 5~10 公分），**不會累積**。

## 純追蹤（pure pursuit）與阿克曼

在路徑上取一個前視點，車體座標系下該點為 (x, y)，前視距離 L_d，則

    曲率 k = 2y / L_d^2          角速度 w = v * k

k 會被夾在 1/0.8 = 1.25（最小轉彎半徑的物理極限）以內。

前視距離採「隨速度調整」：L_d = clamp(k_v * |v| + L_min, L_min, L_max)。
太短會蛇行、太長會切彎（轉彎時內切撞牆），窄走廊寧可短一點。

## 折返點（cusp）

錄製時記錄每個點的行進方向（+1 前進 / -1 後退）。方向改變的地方就是
折返點。重播到折返點時**先停穩再換方向** —— 直接反向會讓底盤的
速度指令瞬間變號，實機上會頓一下，而且純追蹤的幾何在換向瞬間不成立。

這也是這套方案能做多段掉頭（K-turn）的原因：你開的時候怎麼折返，
重播就怎麼折返，不需要控制器自己想出來。

## 障礙處理

    前方 slow_distance 內有障礙 -> 減速
    前方 stop_distance 內有障礙 -> 嘗試橫向繞開，繞不過去就停下等待
    等待超過 wait_timeout       -> 放棄，回報失敗

繞開的可行性是**用即時掃描算出來的**，不是寫死的。0.99 m 走廊裡
人站著（約 0.4 m 寬）+ 車身 0.37 m = 0.77 m，只剩 0.22 m 餘裕，
物理上不該硬繞；大廳寬敞處才繞得過去。
"""
import json
import math
import os
import threading
import time
import uuid
from typing import List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap

# ★ 用來知道「collision_monitor 現在有沒有在煞車」。匯入失敗不讓節點掛掉，
#   但會在啟動時大聲說出來 —— 沒有這個訊號，卡住判定會把「被煞停」誤判成「卡住」。
try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:                                  # pragma: no cover
    CollisionMonitorState = None
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool, Trigger
from smartnav_navigation_cc.lazy_tf import LazyTf, spin_resilient

from smartnav_msgs.action import FollowTaughtPath
from smartnav_msgs.msg import TaughtPathInfo
from smartnav_msgs.srv import (
    DeleteTaughtPath,
    ListTaughtPaths,
    PlanTaughtPath,
    RecordPath,
)

# 重播被「地圖上沒有的障礙」擋住而交回導航層時，失敗訊息的開頭。
# ★ navigation_action_cc_node.py 用同一個字串辨認（改這裡要一起改那邊）
NEW_OBSTACLE_TAG = "[新障礙]"


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def norm_angle(a: float) -> float:
    """把角度收斂到 (-pi, pi]。差角運算沒有這個一定會在 ±180 度附近出錯"""
    return math.atan2(math.sin(a), math.cos(a))


class PathPoint:
    """路徑上的一個點。direction 是錄製當下的行進方向，重播時要照做"""

    __slots__ = ("x", "y", "yaw", "direction")

    def __init__(self, x: float, y: float, yaw: float, direction: int = 1):
        self.x = x
        self.y = y
        self.yaw = yaw
        self.direction = direction      # +1 前進 / -1 後退

    def as_dict(self) -> dict:
        return {"x": self.x, "y": self.y, "yaw": self.yaw, "d": self.direction}

    @staticmethod
    def from_dict(d: dict) -> "PathPoint":
        return PathPoint(float(d["x"]), float(d["y"]), float(d["yaw"]),
                         int(d.get("d", 1)))


class PathTeachNode(Node):

    # ★ 2026-10-22：雷射左右偏移的預設（見 laser_y_offset_m）。放在類別上，是讓不經 __init__ 的替身物件
    #   （測試用 object.__new__）也讀得到 0.0 ＝ 舊行為。
    laser_y = 0.0
    __recording = False  # _recording property 的預設值（替身物件不經 __init__ 也讀得到）

    # ★ 2026-10-23：錄製取樣計時器（50 Hz）只在錄製時跑。沒在錄的時候 _record_tick 雖然一進去就 return，
    #   但 rclpy 每秒 50 次喚醒 executor 本身就要錢——tf_bench/node_idle_cpu.py 量到 TF 改成按需掛之後，
    #   本節點閒置仍有約 20%（單核），大宗就是這個計時器。設 _recording 就順手開關計時器，
    #   原本四個設定 _recording 的地方一行都不用改。
    @property
    def _recording(self) -> bool:
        return self.__recording

    @_recording.setter
    def _recording(self, on: bool) -> None:
        self.__recording = bool(on)
        timer = getattr(self, "_record_timer", None)
        if timer is not None:
            if on:
                timer.reset()
            else:
                timer.cancel()

    def __init__(self):
        super().__init__("path_teach_cc_node")
        cb = ReentrantCallbackGroup()

        # ── 參數 ──────────────────────────────────────────────
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("robot_frame", "base_footprint")
        self.declare_parameter("cmd_topic", "cmd_vel_smoothed")

        # ── 脫困的防撞旁路（2026-08-06）★ 唯一會繞過 collision_monitor 的路徑 ──
        #
        # 實測：車子楔住時掃描點落進車身輪廓，collision_monitor 判定碰撞而
        # **停止輸出**。指令到 cmd_vel_trimmed 還是 −0.05，到 cmd_vel 就沒有了。
        #     cmd_vel_smoothed (送的)       −0.05  ✓
        #     cmd_vel_trimmed  (補償後)      −0.05  ✓
        #     cmd_vel          (防撞後→底盤)  沒有訊息  ← 擋在這裡
        # 後果：_do_escape 發了 89 筆指令、車子位移 0.00 m，七段脫困全部無效。
        # ★ 這也是 8/03「車子楔死」那個結論的真正原因 —— 不是判準錯，
        #   是最後一關把指令吃掉了。
        #
        # 已經楔住的時候「不准動」不是安全，是死鎖。所以開一條**窄通道**：
        #   - 只在 _do_escape 期間生效（_escape_bypass 旗標，try/finally 保證關閉）
        #   - 速度硬上限 escape_bypass_speed（★ 2026-08-27 更正：**預設 0.10**，
        #     不是這行原本寫的 0.05 —— 8/17 就改掉了，見下面 declare 處的註解。
        #     0.05 低於底盤死區 0.085，等於脫困時馬達根本不轉。）
        #   ⚠ 這個「硬上限」只箝制旁路那一份 Twist；脫困期間正常鏈**同時也在發**
        #     /cmd_vel，所以底盤實際收到的可能比這個值高（見 follow_speed）。
        #   - 距離上限沿用 escape_distance_m
        #   - 繞過 collision_monitor 之後**自己**做 _side_clearance 與
        #     _arc_clearance 檢查（那兩個檢查本來就在 _do_escape 裡）
        #
        # ★ 不是關掉 collision_monitor —— 正常循跡、繞障、等待全部照舊走它。
        self.declare_parameter("escape_bypass_enabled", True)
        self.declare_parameter("escape_bypass_topic", "cmd_vel")
        # ★ 2026-08-17：0.05 -> 0.10。實測底盤死區在 0.085 m/s，
        #   舊值等於「脫困時下一個馬達不會轉的速度」——脫困因此形同無效。
        #   詳細量測見 min_move_speed 的說明。
        self.declare_parameter("escape_bypass_speed", 0.10)
        self.declare_parameter("scan_topic", "scan")
        # 掃描超過幾秒沒更新就當作「沒有掃描」（→ 障礙檢查一律保守側 → 煞停）。
        # 見 _get_scan()。設 0 可停用這道守衛（不建議，只留給除錯）。
        self.declare_parameter("scan_stale_sec", 2.0)
        # ★★ 2026-09-30：自身回波過濾 ★★
        #
        # 9/23 起光達兩側有架高攝影機的鋁擠條。scan_filter_cc 只把它們從 /scan_slam 遮掉，
        # 本節點吃原始 /scan（要看得到跟在車後的人，見 2026-08-20 那段），於是鋁擠條約 0.165 m 的
        # 回波落在車身矩形裡（半寬 0.185）：側面「0 cm」、外緣負值硬停 → 車沒動 → 卡住偵測 →
        # 脫困又被負淨空中止。9/29 實車四條重播全在 5 秒內進脫困（nav_20260929_160257.log:675-681）；
        # 模擬在同位置加薄板可重現（外緣 −31 cm 硬停 161 次、車子完全沒動）。
        #
        # 只丟「自身扇區內、近於 self_mask_max_range_m」的點：這麼近只可能是車體本身
        # （真的障礙不可能進到車殼裡而不碰到車），扇區外、更遠的點照樣保留。
        # ★ 不改成訂 Python 中繼的遮罩話題：建圖時 CPU 吃緊，scan_filter 的輸出斷訊過 1~5 秒
        #   （9/29 log 41 次），本節點的 stale 守衛 2 秒一到就煞停 —— 等於把一個問題換成另一個。
        # 扇區由 nav_bringup_cc.launch.py 的 SELF_MASK_SECTORS_DEG 統一傳入（與 scan_filter 同一份）；
        # self_mask_max_range_m 設 0 = 停用過濾（除錯用）。
        self.declare_parameter("self_mask_sectors_deg", [84.0, 118.0, 249.0, 275.0])
        self.declare_parameter("self_mask_max_range_m", 0.25)
        # 錄製時要「聽」哪個話題判斷行進方向。
        # 這跟 cmd_topic 是**不同的東西**：cmd_topic 是重播時本節點自己
        # 發布的位置（cmd_vel_smoothed，之後還會經過 steering_trim 與
        # collision_monitor）；錄製時要聽的是**真正驅動底盤的那一個**，
        # 也就是遙控直接發布的 /cmd_vel。
        # 2026-08-03 踩過：訂成 cmd_topic 的話收不到遙控指令，方向偵測全失效。
        self.declare_parameter("record_cmd_topic", "cmd_vel")

        # 錄製：距離或角度變化達到門檻才記一個點。
        # 用「走了多遠」而不是「過了多久」當觸發條件，車停著時才不會
        # 在原地堆出幾百個重複的點。
        self.declare_parameter("record_spacing_m", 0.05)
        self.declare_parameter("record_angle_rad", 0.10)
        # 兩個取樣點之間的位移上限。50 Hz tick、車速最高 0.25 m/s -> 正常 5 mm，
        # 留到 0.30 m 是給漏拍的餘裕；超過就是 AMCL 跳了。
        self.declare_parameter("jump_dist_limit_m", 0.30)
        self.declare_parameter("max_points", 20000)
        # 存檔前把過短的方向段併掉（假折返點）的門檻。
        #
        # ★ 2026-08-03 參數化：原本是 _merge_short_segments 的預設引數、
        # 硬編碼 0.35 且無法在啟動時調整。這會擋掉「在窄轉角錄製三點轉向」
        # 這個計畫——淨寬 0.967 m 的走廊裡，單次前進／後退的位移很可能
        # 不到 0.35 m（對照：脫困 v1 沿路徑退也只退了 0.38 m），
        # 人示範的修正動作會被整段當成雜訊併掉，跟修好方向偵測之前一樣白做。
        #
        # 要錄三點轉向時把它降到 0.12~0.15：
        #   ros2 param set /path_teach_cc_node merge_min_segment_m 0.15
        # 一般錄製維持 0.35（理由見 _merge_short_segments 的 docstring）。
        #
        # ★ 2026-08-04：這個值**不快取**，_merge_short_segments 每次存檔時
        # 現讀。原本跟其他參數一樣在 __init__ 讀進 self.merge_min_seg，
        # 於是上面那行 `ros2 param set` 只改到參數伺服器、不會改變行為——
        # 而它正是本參數存在的唯一理由。實測代價：錄了一趟含三點轉向的
        # 路徑，後退段 0.28 m 仍被 0.35 的舊值併掉，兩個折返點全沒了。
        # `ros2 param get` 讀回 0.15 只證明伺服器存了值，不證明節點會用它。
        self.declare_parameter("merge_min_segment_m", 0.35)

        # 重播
        # ★★ 2026-11-03：follow_speed 0.15 -> 0.40（使用者要求「越快越好」）★★
        #   原廠導航設定上限 0.5，取 0.40 給 0.99 m 走廊與行人留餘裕。倒車 reverse_speed 維持 0.10（車尾半盲）。
        #   ⚠ 8/10~10/27 的實測（到點誤差 11~12 cm、A/B 4/4 等）都是在 0.15 下量的，**提速後要重新驗收**。
        #   前視距離 L_d = lookahead_k × v + lookahead_min 會自動跟著拉長（0.40 -> 0.78 m，上限 0.80）。
        #   0.15 時一路滿速開到折返點／終點再停沒有問題；0.40 時光煞車就 8 cm 以上，
        #   所以同時加了 approach_slow_m（接近折返點／終點減速）。
        #   退路：-p follow_speed:=0.15（approach_slow_m 在 0.15 下只影響最後 0.2 m，可不動）。
        # ★★ 2026-11-04：改回 0.15（使用者：「還是原本的速度就好…這樣又安全」）★★
        #   11/04 實測 0.40：快到櫃台時擦到椅腳（側向只警告不煞停，見 8/20 那段），
        #   轉彎時定位跳約 15° 偏離 63 cm 停車重規劃。0.15 是 8/10~10/27 驗收時的速度。
        #   approach_slow_m 留著（0.15 下只影響最後一小段）；要再提速改這裡。
        self.declare_parameter("follow_speed", 0.15)
        self.declare_parameter("reverse_speed", 0.10)
        # ★ 2026-11-03：距離「下一個折返點或終點」(沿路徑弧長) 小於這個值時線性減速，
        #   到點時降到 min_move_speed（0.10，底盤死區之上）。0 = 關閉（舊行為：滿速開到點才停）。
        #   0.60：從 0.40 降到 0.10 有 0.6 m 可用，平均減速度約 0.13 m/s²，遠低於底盤的 1.0。
        #   每趟重播開始時重讀（ros2 param set 下一趟生效）。
        self.declare_parameter("approach_slow_m", 0.60)
        # ★ 2026-11-03：脫困／解卡（/unwedge）／橫移置中這些「貼著障礙、或開固定秒數」的動作
        #   原本直接用 follow_speed。follow_speed 提到 0.40 後若跟著變快，貼牆時衝擊變大、
        #   定時動作走的距離也變成 2.7 倍，所以拆出來固定在提速前的 0.15 —— 這些動作的行為完全不變。
        self.declare_parameter("maneuver_speed", 0.15)
        # ★★ 2026-08-17：底盤有低速死區，實測值 ★★
        #
        # 逐段掃描（tools_0817/odom_feedback_check.py，電池 23.7 V、車子平放走廊）：
        #     指令 0.05 m/s -> 位置變化 0.000 m   馬達不轉
        #     指令 0.07 m/s -> 位置變化 0.000 m   馬達不轉
        #     指令 0.08 m/s -> 位置變化 0.000 m   馬達不轉
        #     指令 0.09 m/s -> 走了 0.152 m       ✓
        # 也就是**臨界值在 0.085 附近**。低於它下指令等於下 0
        #   —— 但 stuck_detector_cc 記的是「最後一筆指令值」，
        #      所以它會報「指令 0.050 但實測 0.000」，看起來像車子被東西卡住。
        #
        # 這正是 8/17 導航到大廳失敗的整條因果鏈：
        #     障礙減速 0.15 x 0.30 = 0.045 -> 車不動 -> 判定卡住 ->
        #     脫困（escape_bypass_speed 也是 0.05，一樣不動）-> 越弄越歪 ->
        #     偏離路徑 60 cm 中止 -> AMCL 跟丟 -> 重新規劃以為自己在牆裡 -> 失敗
        #
        # 取 0.10 留 15% 餘裕：電量低時死區會往上跑（這次量的時候是 23.7 V），
        # 而且 0.10 正好等於 reverse_speed，那個值長期實測是動得了的。
        #
        # ★ 它不是「最低速度」而是「死區地板」：真正要停車時仍然送 0，
        #   只有**非零但低於死區**的指令才會被抬上來。
        self.declare_parameter("min_move_speed", 0.10)
        # ★★ 2026-08-19：死區地板要分「想慢慢走」與「想停下來」★★
        #
        # 只有地板的第一版有副作用，8/19 實測抓到：一條 15 個折返點的路徑上，
        # 折返前的煞停指令是 -0.030 m/s，被抬到 -0.100 —— **快了 3.3 倍**，
        # 於是每個折返點都衝過頭。log 的時序很清楚：
        #     397.2 折返點：前進 -> 後退
        #     397~403 連續倒車（0.10 m/s × 5 秒 = 0.5 m，而計畫段可能只有 0.2 m）
        #     403.7 偏離路徑 61 cm 超過上限 60 cm，中止
        #
        # 指令值本身就帶著意圖：
        #     0.045（障礙減速）  = 想慢慢走 -> 抬到 0.10 只是小失真，可接受
        #     0.030（折返煞停）  = 想停下來 -> 抬到 0.10 是反向操作，必須送 0
        #
        # 低於 min_move_speed × 這個比例就判定為「想停」，直接送 0。
        # 0.5 的意思是：要求速度不到地板的一半，那它的意圖比較接近停車。
        # ★ 送 0 不會誤觸發卡住偵測 —— 那個判定要求指令 > 0.05。
        # ★ 2026-08-19 實測調整：0.5 -> 0.3
        #   0.5（低於 0.05 就停）在一條 14 折返的路上判定煞停 137 次，
        #   車子大半時間停著、300 秒逾時。0.3（低於 0.03 才停）讓
        #   障礙減速的 0.045 仍然被抬起來走，只有真正的「爬到停」才送 0。
        self.declare_parameter("deadband_stop_ratio", 0.3)
        self.declare_parameter("lookahead_min_m", 0.30)
        self.declare_parameter("lookahead_max_m", 0.80)
        self.declare_parameter("lookahead_k", 1.2)      # L_d = k*|v| + min
        # ★★ 2026-08-19：倒車時把前視距離放大 ★★
        #
        # 使用者實機觀察：「**倒退的部分 超級不準 一直亂撞**」——那是振盪的描述，
        # 而它有明確的物理原因：**前輪轉向的車子倒車時，等效於用後輪轉向前進**，
        # 那是非最小相位系統，用跟前進一樣的增益必然振盪。
        # 純追蹤的阻尼直接由前視距離 L_d 決定（曲率 k = 2y/L_d^2），
        # L_d 太短 = 增益太高 = 振盪。
        #
        # 而現況的數字正好是**反的**：
        #     前進 L_d = 1.2 x 0.15 + 0.30 = 0.48 m
        #     倒車 L_d = 1.2 x 0.10 + 0.30 = 0.42 m   <- 倒車更需要長前視，卻更短
        # 因為 L_d 只跟速度有關，而 reverse_speed(0.10) < follow_speed(0.15)。
        #
        # 1.8 讓倒車的 L_d 變成 0.42 x 1.8 = 0.76 m（仍在 lookahead_max 0.80 之內）。
        # ⚠ 代價：前視越長越「抄近路」，折返點附近的貼合度會變差。
        #   設 1.0 就回到 2026-08-19 之前的行為。
        # ★★ 2026-08-19（筆電端）：倒車改以「前軸」為追蹤參考點 ★★
        #
        # 使用者需求：**倒退要依照軌跡來導航**。
        #
        # 純追蹤在倒車時之所以會飄，不是視距不夠，是**參考點選錯**：
        # 這台車的 `base_footprint` 就是**後軸**（HMI 車輛圖示那份報告已確認）。
        # 前進時後軸是「非轉向軸」，純追蹤在數學上穩定；
        # 倒車時運動學等價於一台「以前軸為非轉向軸」的車，
        # 繼續拿後軸當參考點就是純追蹤的**不穩定組態** —— 會左右擺。
        #
        # 先前用 `lookahead_reverse_scale = 1.8`（視距拉長 1.8 倍）壓住擺動，
        # 但那是拿**軌跡精度**去換穩定：視距愈長，轉彎切得愈內、離錄製軌跡愈遠。
        # 正好跟「倒退要依照軌跡」相反。
        #
        # 改成倒車時把追蹤參考點沿車頭方向平移一個軸距（0.322 m，廠商值），
        # 短視距就穩定了，於是 scale 可以收回 1.0 → 貼著軌跡走。
        # ⚠ 兩者要一起調：把 `reverse_track_front_axle` 關掉時，
        #   `lookahead_reverse_scale` 要自己調回 1.8，否則倒車會開始擺。
        # ★★ 2026-08-24：True -> False（退回 8/03 驗證過的組態）★★
        #
        # 前軸追蹤是 8/19 加的，理論正確（倒車時運動學等價於「以前軸為
        # 非轉向軸」的車，拿後軸當參考點是純追蹤的不穩定組態），
        # 但**它從來沒有在路上成功過**：
        #     8/19 加入 -> 沒上機
        #     8/20 筆電端又改（補軸距）-> 沒上機
        #     8/24 實機三趟：倒車 12 秒就偏 36 度、26 秒偏 44 度，
        #          使用者回報「完全偏離、沒有照著路線跑」
        # 而專案唯一量到循跡精度 3.42 cm 的那次（8/03，624 筆、最大 8.60 cm）
        # 用的是**後軸追蹤**——那時這個參數還不存在。
        #
        # ★ 這不是說前軸追蹤的理論錯了，是說它需要一次乾淨的 A/B 才能上線，
        #   而不該在發表前用沒驗過的組態。要重新試就帶
        #   `-p reverse_track_front_axle:=true -p lookahead_reverse_ahead_m:=0.24`
        #   並且**兩趟都存 nav_trace CSV** 才有對照價值。
        self.declare_parameter("reverse_track_front_axle", False)
        self.declare_parameter("axle_spacing_m", 0.322)
        # ★ 2026-08-24：配合退回後軸追蹤，這個要一起回到 1.8。
        #   清單 3-3 寫得很清楚：「這兩個要一起改。只關前軸追蹤而 scale 留在
        #   1.0，倒車會開始擺——等於回到『不穩定組態 + 短視距』這個最糟的組合。」
        self.declare_parameter("lookahead_reverse_scale", 1.8)
        # ★★ 2026-08-24：倒車要「瞄多遠」，獨立於前進 ★★
        #
        # 補軸距（`ld += axle_spacing`）讓**目標點**的幾何正確了，但它同時
        # 把純追蹤公式裡的 L_d 拉長，而增益是 2/L_d² —— 目標點對了，
        # 反應卻變鈍了：
        #     前進  L_d = 1.2x0.13 + 0.30 = 0.42   -> 增益 2/0.42² = 11.3
        #     倒車  L_d = 0.42 + 0.322     = 0.742 -> 增益 2/0.742² =  3.6
        # **倒車的轉向增益只有前進的三分之一**，使用者的回報是
        # 「後面都撞到牆了才轉舵，太慢了」——正是這個。
        #
        # 所以把兩件事拆開：這個參數是「沿路徑往前瞄多少公尺」（純粹的意圖），
        # 軸距補償另外加（純粹的幾何修正）。
        #     ld = lookahead_reverse_ahead_m + axle_spacing
        # 0.24 -> L_d = 0.562 -> 增益 6.3，約為原本的 1.7 倍。
        #
        # ★ 不要再調小：8/19 曾經因為有效前視只剩 0.098 m 而嚴重擺盪
        #   （增益放大 17 倍），那次的補救就是把 scale 拉到 1.8。
        #   這個參數的安全區間大約是 0.20 ~ 0.35。
        self.declare_parameter("lookahead_reverse_ahead_m", 0.24)
        # 偏離檢查的搜尋視窗（點數）。0 = 整條路徑（2026-08-19 早上的行為）。
        # 60 點 ≈ 9 m 路徑（每段約 3 點 0.45 m），已遠超任何合理的定位漂移。
        self.declare_parameter("xte_window_pts", 60)
        # ★★ 2026-10-24：循跡的「即時修正」三件事（車上 agent；依據 ~/maprun/verify_out/path_planning_progress_20261024.md）★★
        #
        # 10/21 實車重播 4 趟（~/maprun/logs/replay_*_live_20261021_*.csv）：顯示的偏離中位 6~11 cm、最大 17~58 cm。
        # 離線循跡模擬（~/maprun/tools_1020/track_sim/；車子模型照 8/29 實測：左 1.030／右 1.183 m、
        # 底盤偏移 +0.235 rad/m、trim 殘差、舵機延遲、AMCL 誤差。現行設定模擬出來的顯示偏離中位 7.2 cm，與實車同級）
        # 找到三個控制端補得到的地方（規劃端的見 yaml 的 minimum_turning_radius 與下面的 plan_candidates）：
        #
        # (1) lookahead_interpolate：前視點沿路徑**內插**到剛好 L_d。
        #     舊做法取「第一個距離 >= L_d 的路徑點」。規劃路徑的點距 15~19 cm（一個運動基元），
        #     實際前視在 L_d ~ L_d+0.19 m 之間跳，純追蹤增益 2/L_d² 跟著跳（0.48 -> 0.67 m 等於增益掉一半）。
        # (2) xte_segment：偏離量改算到**線段**的距離（舊：到最近的路徑點）。
        #     點距 15~19 cm 時車子正好在線上、走到兩點中間也會顯示偏 ~4 cm（最多 9 cm）。
        #     0.60 m 中止門檻與 feedback 的 cross_track_error_m 都吃這個值。
        # (3) xte_integral：橫向誤差**積分**修正（以「走過的距離」積分；前進、倒車各一個積分器——
        #     同一個底盤偏移在倒車的行進座標裡正負相反）。純追蹤等效於「位置＋朝向」比例控制，
        #     遇到持續的轉向偏差（trim 殘差、左右不對稱、欠轉）會留一個固定偏離；積分把它吃掉。
        #     抗飽和：誤差大於 xte_integral_gate_m（交給純追蹤）、曲率已經箝到上限、
        #     或正在繞障／貼牆推開（目標是故意偏的）時都不積分。
        #     增益 = 純追蹤的等效位置增益 2/L_d² ÷ xte_integral_dist_m（距離常數）；1.5 m 時
        #     前進約是穩定上限（Routh：k_i < 2/L_d × 2/L_d²）的 1/6、倒車約 1/4。
        #     修正量上限 xte_integral_max_curv（0.15 /m，約 trim 原始偏移的六成）。
        # 模擬（R1.40 的規劃路徑 30 條 × 6 種干擾 × 2 次；中止判定兩組都用舊的頂點距離）：
        #     (1)(3) 開 vs 全關：成功 298 -> 310／360、標準干擾的偏離 p95 11.5 -> 8.0 cm，6 種干擾沒有一種變差。
        # ★ 實車還沒跑過。三個都能單獨關（每趟重播開始時重讀，ros2 param set 不必重啟）；全設 false＝舊行為。
        # ★★ 2026-10-27：早上一度退回 false；傍晚實車 A/B 新（四項開＋規劃 1.40）4/4、舊 0/4 → 預設改回 true。
        self.declare_parameter("lookahead_interpolate", True)
        self.declare_parameter("xte_segment", True)
        self.declare_parameter("xte_integral", True)
        self.declare_parameter("xte_integral_dist_m", 1.5)
        self.declare_parameter("xte_integral_max_curv", 0.15)
        self.declare_parameter("xte_integral_gate_m", 0.25)
        # ★★ 2026-08-19：姿態判別（行進中的朝向誤差）★★
        #
        # 使用者原話：「需要姿態判別跟位置判別與猜測，不然它會一直亂撞、
        # 不會停止，然後就卡住了」。這個缺口是真的：
        # **朝向誤差在此之前只在終點檢查**（final_yaw_error_deg），
        # 行進中完全沒有人看。位置對、車頭歪 40 度也照跑。
        #
        # 為什麼位置檢查擋不住：純追蹤是拿「目標點在車體座標的側向分量」算曲率。
        # 車頭一歪，正前方的目標會被算成「在側邊」，於是它打舵去修；
        # 但阿克曼有最小迴轉半徑 0.95 m，而走廊只有 0.99 m 寬
        # —— **修不回來，只會愈修愈歪，直到貼牆**。位置偏移是這個過程的
        # **結果**，等它超過 0.60 m 時車子早就在刮牆了。
        #
        # 門檻怎麼來的：本檔開頭那句「朝向誤差就是 17 公分側向偏移」，
        # 以視距 0.5 m 反推 asin(0.17/0.5) ≈ 20 度。所以 25 度警告、40 度中止。
        #
        # ★ 折返、脫困之後車頭本來就會歪，所以沿用 escape_grace 的寬限期，
        #   而且要**連續** N 個週期都超標才中止（單一週期的定位跳動不算）。
        self.declare_parameter("max_yaw_error_deg", 40.0)
        self.declare_parameter("warn_yaw_error_deg", 25.0)
        # ★★ 2026-08-20：8 -> 40 ★★
        #   這是**控制週期數**不是秒數。8 次只有 0.4 秒 ——
        #   比 AMCL 一次位姿跳動還短，等於沒有濾波。
        #   ★ 2026-08-24 起這個參數**已經不是判準**（實測迴圈是 15.4 Hz 不是
        #     設定的 20，週期數這個單位本身就會隨負載漂移）。真正在用的是
        #     `yaw_error_sec`，這個只留著相容舊腳本。
        self.declare_parameter("yaw_error_strikes", 40)
        # ★ 2026-08-24：真正在用的是這個（秒）。yaw_error_strikes 留著只為相容，
        #   實際判準見 yaw_error_secs 的長註解。
        self.declare_parameter("yaw_error_sec", 2.0)
        # 折返（三點轉向）之後的姿態判別寬限。三點轉向就是「刻意與路徑成大角度」，
        # 不給寬限的話 14 個折返的路徑會在每一個轉角被中止。
        # 8.0 秒 = 停穩(cusp_pause) + 轉出來的時間，實測三點轉向約 5~7 秒。
        self.declare_parameter("cusp_yaw_grace_sec", 8.0)
        # ★★ 2026-08-10：最小轉彎半徑分左右，不是一個數字 ★★
        #
        # 這台車左右轉的能力差 26%，而且是**設計必然、不是故障**。
        # 8/06 直接量（不是反推）：
        #     R_right = 0.751 m   右打滿舵 23.21 度   <- 正好撞韌體硬限
        #     R_left  = 0.944 m   左打滿舵 18.83 度
        #
        # 韌體原始碼給的三個成因（`廠商原始碼分析_阿克曼控制鏈.md`）：
        #   1. 阿克曼幾何：AngleR 是**右前輪**。右轉時它是內輪（0.50 rad），
        #      左轉時是外輪（0.34 rad）——同一個舵機，兩種行程。
        #   2. PWM 映射不對稱：右滿舵 1052 / 左滿舵 824 PWM/rad，左轉弱 22%。
        #   3. 右滿舵 −0.50 rad 算出 1014.10，撞上 Servo_min=1020 被截斷，
        #      實際只到 0.7584（損失 1.1%）。左邊反而有 88 counts 空頭。
        #
        # ★ 韌體的箝制是**對稱**的（usartx.c:622，R < 0.750 就拉大到 0.750），
        #   它不知道左右不一樣。所以下一個左轉 0.76 的指令，韌體會照單全收、
        #   算出舵機到不了的角度、**然後什麼都不回報**。車子就是欠轉。
        #
        # 這很可能就是「走廊持續貼右牆 32.8 cm」的機制：
        # 左轉指令被物理欠轉 -> 車子往右漂。方向完全吻合。
        #   （仍是假說——那行 側/排斥/繞障/合計/曲率 診斷還沒撈到。）
        #
        # nav2 的 minimum_turning_radius 只吃單一對稱值，描述不了這台車；
        # 但**控制器可以**，所以在這裡分開。
        # ★ 為什麼右邊用 0.80 而不是 0.76（2026-08-10 決定）★
        #
        # 8/10 車上把 nav2 的 minimum_turning_radius 調到 0.76，理由是
        # 「0.80 時大廳→起點一律 2 折返，0.76 規劃得出 0 折返」。方向是對的
        # （十趟實測 0 折返 6 勝、多折返 5 敗），但 0.76 的餘裕太薄：
        #     韌體硬限                 0.750
        #     右滿舵被 Servo_min 截斷   0.7584   <- 廠商韌體實際做得到的
        #     8/06 直接量               0.751
        #   -> 設 0.76 只剩 0.2%~1.2% 餘裕，而那筆 0.751 是在「零位偏移
        #      still 有爭議」的當下量的（反推說偏右 2.19 度、直接量卻是
        #      偏左 17.75 度，方向相反）。拿它當唯一依據不夠穩。
        #
        # 所以先用**有大量運行時數背書的 0.80**，並在明天用
        # `~/maprun/steer_asym_check_cc.py` 把左右極限量準，再依數據調。
        # ★ 這條路線本來就跑不通（多折返 5 敗），所以退回 0.80 沒有失去
        #   任何「原本會動的能力」——真正要修的是折返做不好，見 _do_escape。
        # ★★ 2026-08-29 依當天實測更新：左 1.030 / 右 1.183 ★★
        #
        # steer_asym_check_cc.py 在大廳空曠處、起跑前定位 90.8%、電量 24.2 V：
        #     8/17 基線   左 0.944 / 右 0.751（右比左緊 27%）
        #     8/29 實測   左 1.030 / 右 1.183（**方向反過來**，差 13%）
        # 兩件事跟著確立：
        #   1. 這個不對稱**會漂**（電壓、舵機磨耗），不是量一次就能寫死的常數
        #      —— 引用前要重量（steer_asym_check_cc.py，兩分鐘）。
        #   2. 舊箝制值（左 0.95/右 0.80）比現實樂觀：右轉指令會超出舵機能力
        #      48%，韌體不報錯、照算 AngleR，**靜默欠轉** ——「指令看起來對、
        #      車子卻一路往漂」。倒車增益本來只有前進的 1/3，再疊上欠轉，
        #      就是「撞到牆才轉舵」的完整成因鏈。
        # 取實測值加 1.5~2% 餘裕：左 1.05、右 1.20。
        self.declare_parameter("min_turning_radius", 0.80)          # 相容用的舊參數
        self.declare_parameter("min_turning_radius_right", 1.20)    # 8/29 實測 1.183
        self.declare_parameter("min_turning_radius_left", 1.05)     # 8/29 實測 1.030
        # 關掉就退回舊行為（左右都用 min_turning_radius）——出事時的退路
        self.declare_parameter("asymmetric_turning", True)
        # ★ 2026-08-30 新增（T-7）：地圖歸屬檢查要不要 fail-closed。
        #   True＝路徑或目前地圖任一沒有名稱就拒絕重播（安全側）。
        #   ★ 這個值在守門處**即時讀取**，不快取 —— 所以 ros2 param set
        #     真的會生效（本檔沒有 on_set_parameters callback，
        #     快取的話就會踩到專案鐵則 2）。
        self.declare_parameter("strict_map_check", True)
        # ── 路徑可行性檢查（2026-08-06）★ 門檻是 0.76 不是 0.80 ──
        #
        # 2026-08-06 實測：教導路徑 path_2702ea459c8b 的索引 44~49
        #   長 0.2664 m、轉 22.19 度  ->  需要半徑 0.688 m
        # 而車子的 min_turning_radius 是 0.80、韌體硬限 0.75。
        # **人工遙控時前輪可以刮地，硬轉過比極限更緊的彎；控制器照 0.80
        # 箝制，不會這樣做。** 所以示範裡有一個它無法重現的動作 ——
        # 重播到那一段必定卡住，再多的脫困也沒用（那天七段脫困全滅）。
        #
        # ★ 門檻用 0.76（= 0.80 × 0.95），不要用 0.80：
        #   SmacPlannerHybrid 就是**貼著** 0.80 規劃的，它的運動基元是
        #   11.25 度一格，離散化讓實測落在 0.79872（差 0.2%）。
        #   用 0.80 會對**每一條**規劃路徑誤報。實測對照：
        #       規劃路徑  R = 0.79872   比值 0.998   <- 可行
        #       教導壞段  R = 0.68795   比值 0.860   <- 真的做不到
        #   韌體硬限是 0.75，所以 0.76 同時擋掉低於硬限的路徑。
        self.declare_parameter("feasibility_min_radius", 0.76)
        # 檢查用的滑動視窗最小弧長。
        # 不逐點檢查：教導路徑點距 5 cm，單點對的朝向差被 AMCL 的 yaw 抖動
        # 主導，會把雜訊誤判成緊彎。也不整段檢查：整段平均可能沒事，
        # 而壞的是其中一小截（8/06 那個壞段只有 0.27 m，整段有 2 m 以上）。
        self.declare_parameter("feasibility_window_m", 0.15)
        # 檢查不過時是否拒絕重播。預設只警告 —— 一條路徑可能只有最後
        # 一小段做不到，而走完前面 90% 仍有價值（例如錄影、或人工接手）。
        self.declare_parameter("refuse_infeasible_path", False)
        # ★★ 2026-08-24：0.12 -> 0.20 ★★
        # 0.12 太緊，車子會為了那幾公分在終點反覆脫困。8/24 實測：
        # 起點->大廳 在最後一點做了 7 次脫困、累計轉 280 度以上，
        # 最後停在 11 cm（剛好進 12 cm）而**朝向差 86 度**。
        # 那 86 度直接害下一趟倒車從錯的姿態開始、10 次脫困全滅。
        # 0.20 m 在 0.99 m 走廊裡仍然足夠精準（循跡精度實測 3.42 cm），
        # 而且換掉的是「為了 9 公分把朝向轉爛」這個很糟的交易。
        self.declare_parameter("goal_tolerance_m", 0.20)
        # ★ 2026-08-24：實測是 15.4 Hz（102.8 秒 1583 筆），不是 20。
        #   姿態判別的 yaw_error_strikes 40 次因此是 2.6 秒而不是 2 秒。
        self.declare_parameter("control_rate", 20.0)
        # 偏離路徑超過這個距離就中止：代表定位跑掉或被推走了，
        # 硬追回去反而危險（純追蹤在大偏差下會畫出很大的弧）
        self.declare_parameter("max_cross_track_m", 0.60)
        # ★★ 2026-08-19：脫困之後的偏離寬限期 ★★
        #
        # 偏離檢查的用途是抓「定位跳掉」或「有人把車推走」。但**脫困動作的本質
        # 就是刻意離開路徑** —— 8/19 實測一次連續脫困「累計轉了 68 度、每段移動
        # 0.35 m」，結束時離路徑 78 cm，於是自己觸發了自己的中止條件，
        # 訊息還寫「可能是定位跑掉」（那時掃描吻合度是 100%）。
        # 今天三份 log 統計：偏離事件前 60 行內有脫困的是 4/4、4/4、1/4
        # —— **脫困是主要成因但不是唯一成因**，所以是給寬限期而不是拿掉檢查。
        #
        # 寬限期內不做偏離檢查，讓純追蹤有機會把路追回來；
        # 真的追不回來時，「有下指令但沒推進」那條判定會接手（它不受這裡影響）。
        # ★ 2026-08-19 實測調整：15.0 -> 25.0。一次三段脫困（累計轉 65 度）之後，
        #   偏離在**第 15.08 秒**觸發 —— 寬限期有生效，只是差 0.08 秒。
        #   車子花了 15 秒想追回路徑沒追到，給它更多時間是最小的介入。
        self.declare_parameter("escape_grace_sec", 25.0)
        self.declare_parameter("cusp_pause_sec", 0.6)

        # 障礙
        self.declare_parameter("obstacle_slow_m", 1.20)
        # 0.55 -> 0.45（2026-08-03 實機）。這個距離是從**雷達**量的，
        # 而車頭在雷達前方 0.311 m（base_footprint 在後輪軸心、車頭 0.40、
        # 雷達 0.089），所以 0.55 實際代表「車頭離障礙 0.24 m 就停」——
        # 在門口這種夾道太保守。0.45 對應車頭餘裕 0.14 m，仍然安全。
        self.declare_parameter("obstacle_stop_m", 0.45)
        # 倒車的停止距離要另外給。這兩個都是從**雷達**量的，
        # 而車頭與車尾離雷達的距離差很多（base_footprint 在後輪軸心）：
        #     車頭 0.40 - 雷達 0.089 = 比雷達再前面 0.311 m
        #     車尾 0.09 + 雷達 0.089 = 比雷達再後面 0.179 m
        # 用同一個 0.45 的話：前進時保險桿餘裕 0.14 m、倒車時 0.27 m
        # —— 倒車保守了一倍，實測在走廊裡會卡住不動。
        # 0.33 讓倒車的保險桿餘裕也是 0.15 m，跟前進一致。
        self.declare_parameter("obstacle_stop_reverse_m", 0.33)
        # 0.26 -> 0.22（2026-08-03 實機）。車半寬 0.185，0.26 等於左右各留
        # 7.5 cm。實測重播卡在門口：門框邊緣落在側向 -0.26 m，**正好壓在
        # 帶寬邊界上**，量到前方淨空 0.54 m 對上停止門檻 0.55——差 1 公分
        # 被判定阻擋，等 20 秒後放棄。
        #
        # 收到 0.22（左右各 3.5 cm 餘裕）後同一幀量到 0.56 m，通過。
        #
        # 更根本的理由：**教導路徑是人開過的，物理上保證通得過**。
        # 這裡的檢查只該攔「錄製時不存在的東西」（人、臨時障礙），
        # 不該比實際車身寬那麼多而把門框當障礙。
        self.declare_parameter("obstacle_half_width_m", 0.22)
        # ★ 車身外緣硬停距離（不做弧線預測，見 _body_margin）。
        #   0.12 m 的理由：N10 光達 std dev 約 1.3 mm，但車身矩形本身
        #   （前 0.40 / 後 0.09）是標稱值，加上定位與舵機延遲，留 12 cm。
        #   ⚠ 不要調到比 0.08 小 —— 那會小於單次控制週期的移動量
        #   （0.15 m/s ÷ 10 Hz = 1.5 cm，但脫困速度 0.10 m/s 加上反應延遲會更多）。
        # ★★ 2026-08-24：0.12 -> 0.06 ★★
        #
        # 0.12 對這條走廊在幾何上就太大了：
        #     門口最窄處 0.967 m，車身寬 2 x 0.185 = 0.37 m
        #     -> 完美置中時每側只有 (0.967 - 0.37) / 2 = 0.30 m
        # 而阿克曼在窄走廊裡本來就會左右修正，偏個 0.18 m 就掉到門檻以下。
        #
        # 本專案自己記錄的實測側向空隙是 **右 0.03 / 右 0.07 / 左 0.20 m**
        # —— 三筆有兩筆低於 0.12。也就是說這個門檻在正常通過門口時
        # 就會觸發，而觸發的後果是硬停 -> 判定卡住 -> 脫困 -> 姿態轉歪，
        # 使用者看到的就是「一進門口就亂撞」。
        # `wall_keepout_m = 0.25` 的存在本身也宣告了「設計上預期在
        # 0~0.25 m 側向空隙下運行」。
        #
        # 0.06 仍然守得住：0.10 m/s、控制迴圈實測 15.4 Hz ->
        # 一個週期只走 6.5 mm，6 cm 有將近 10 個週期可以煞停。
        # ★ 這是「能不能通過門口」與「留多少餘裕」的取捨，不是安全被拿掉：
        #   FootprintApproach、collision_monitor、弧線預測三層都還在。
        self.declare_parameter("body_margin_stop_m", 0.06)
        # ★★ 2026-10-20：硬停逾時要撐得過「硬停／放行逐拍交錯」（遲滯 + 推進才算恢復）★★
        #
        # 10/20 門口→起點（nav_20261020_144647.log 14:50:17~14:52:58）：161 秒內硬停 1040 次
        # （累計 41 -> 1081，迴圈 9~14 Hz），約一半以上的週期在硬停，車子只從索引約 9 爬到 14。
        # 原本只要有**一拍** margin > 6 cm 就把 margin_stop_t 歸零，於是「連續硬停 10 秒」
        # 永遠湊不滿 —— 設計好的「分類 -> 交回導航層重新規劃」一次都沒跑到
        # （當天 log 裡「車身外緣持續不足」0 次）。
        # 改成「硬停事件」：第一次硬停起算；要**連續** margin_resume_sec 秒都大於
        # 「門檻 + margin_resume_m」，或沿路徑推進 >= stall_progress_m，才算恢復。
        # 逾時（事件中沒硬停的那幾拍也算）照舊先分類、再交回導航層。
        # margin_resume_m 與 margin_resume_sec 都設 0 = 回到舊行為（一拍就歸零）。
        # 下面四個參數每趟重播開始時重讀（_refresh_margin_params），ros2 param set 不必重啟就能 A/B。
        self.declare_parameter("margin_resume_m", 0.03)
        self.declare_parameter("margin_resume_sec", 1.0)
        # 硬停事件多久沒恢復就交回導航層。0 = 沿用舊值 no_progress_sec x 2（預設 10 秒）。
        self.declare_parameter("margin_stop_timeout_sec", 0.0)
        # 硬停事件期間，三個卡住判準都不叫脫困（理由見 _follow_loop 卡住判定的說明）。
        # false = 回到舊行為（只有判準三受 margin_stop_t 守門）。
        self.declare_parameter("margin_block_suppress_stuck", True)
        # ★ 2026-10-20：每一趟重播逐拍存 CSV（專案規定逐筆保存）。log 的硬停警告每 20 次才印一次，
        #   看不到逐拍的 margin —— 10/20 的交錯只能從累計次數反推。每趟開始時才讀（不快取），
        #   可以用 ros2 param set 臨時改；"" = 不存。檔名含日期，collect_data.sh 會一起收。
        self.declare_parameter("trace_csv_dir", "~/maprun/logs")
        # ★ 2026-08-20：重播時是否關閉車尾遮罩。預設 false（**不要關**）。
        #   理由見 _execute_follow 裡的長註解 —— 本節點避障本來就吃原始
        #   /scan，關遮罩對避障零幫助，卻會讓 AMCL 看到跟在車後的人。
        self.declare_parameter("disable_mask_on_replay", False)
        self.declare_parameter("avoid_max_offset_m", 0.25)
        self.declare_parameter("avoid_step_m", 0.05)
        self.declare_parameter("avoid_clearance_m", 0.10)
        self.declare_parameter("wait_timeout_sec", 20.0)
        # ── 新障礙（地圖上沒有的東西：人、剛放的箱子）2026-10-01 ──────────
        #
        # 下面的「等 escape_after 秒就脫困」是為**牆**設計的：牆不會走開，
        # 三點轉向繞過去是對的。但擋路的若是人或剛放下的東西，倒車打轉
        # （而且繞過防撞）是錯的招式。模擬 DYN_BASE：人站在車前，車子倒車
        # 打轉 72 度、偏離 71 cm 才停，接著重新規劃又從那個人身上穿過去。
        #
        # 判斷：把擋路的掃描點換到地圖座標，看**靜態地圖**那一格（含周圍 tol）
        # 是不是佔據／未知。多數點落在地圖的空地上 = 地圖上沒有的新東西。
        #   新東西 -> 不脫困，停車等它走開（請借過）；等滿 new_obstacle_wait_sec
        #             還在，就用「[新障礙]」開頭的訊息結束，交回導航層 ——
        #             由它重新規劃繞過去，繞不過就原地等通道淨空。
        #   判斷不了（沒地圖、沒定位、擋路的點太少）-> 走原本的流程，一行都不變。
        # tol 0.15 m = AMCL 誤差（收斂後數公分）＋牆厚＋格子量化；
        # 寧可把靠牆的人當成牆（走原流程），不要把牆當成人（傻等）。
        self.declare_parameter("new_obstacle_enabled", True)
        # ★ 2026-11-03：8.0 -> 5.0。這是「最多等」：人一讓開就照原路線繼續，不受這個值影響；
        #   只有對方不讓時才縮短（停車到開始繞路：8+4=12 秒 -> 5+1=6 秒，見 navigation_action
        #   的 new_obstacle_speech_wait_sec）。10/28「重新規劃又穿過人」的根因是規劃前清了障礙層，
        #   已由 keep_new_obstacles_on_replan 修掉，跟等多久無關。不要再壓到 2~3 秒以下：
        #   阿克曼繞過一個人常要多幾次折返，人只是慢慢走開時太早繞路反而更慢。
        self.declare_parameter("new_obstacle_wait_sec", 5.0)
        self.declare_parameter("new_obstacle_map_tol_m", 0.15)
        self.declare_parameter("new_obstacle_min_ratio", 0.6)
        self.declare_parameter("new_obstacle_map_topic", "/map")
        self.declare_parameter("new_obstacle_speech", "不好意思，請借過")
        # 規劃前清空成本地圖之後，等這麼久才規劃（2026-10-01）。
        # 清空是為了掃掉**殘影**（操作者跟車留下的標記，8/04），但它同時也把
        # **現在就站在路上的人**一起擦掉了 —— 規劃器看到一張乾淨的地圖，
        # 重新規劃永遠從那個人身上穿過去（模擬 DYN_BASE 實測）。
        # global_costmap 的 update_frequency 是 1.0 Hz：等 2 秒，下一次更新就會把
        # 雷達「現在看得到」的東西重新標回去，看不到的殘影則不會回來。
        self.declare_parameter("plan_clear_settle_sec", 2.0)
        # ★ 2026-10-29：剛被「地圖上沒有的障礙」擋住（[新障礙]）的這段時間內，規劃前**不清**全域成本地圖。
        #   10/28 晚上貴賓室那趟：被擋住 → 重試前清掉障礙層 → 新路線照樣穿過擋路的東西 → 又被擋，3 次全失敗。
        #   清掉再等 plan_clear_settle 秒本來是要讓「現在看得到」的東西標回去，但貼在保險桿前幾公分的東西
        #   不一定標得回去。保留＝規劃器看得到它、路線會繞開；殘影會被雷射的穿透清除自己清掉。0＝舊行為（每次都清）。
        self.declare_parameter("keep_new_obstacles_sec", 30.0)
        # ★★ 2026-10-24：規劃「多候選擇優」（車上 agent；依據 ~/maprun/verify_out/path_planning_progress_20261024.md）★★
        #
        # SmacPlannerHybrid 給的路徑有兩種毛病，都會讓車子離開「原先規劃的路徑」：
        #   ① 朝向折角的折返點：折返前後車頭朝向不連續（離線實測 櫃台->門口 266° -> 236°），車子轉不過去只能甩出去
        #   ② 微折返：兩次折返之間不到 0.30 m 的原地鋸齒轉向（10 月保留下來的規劃路徑，81 個折返裡 43 段是這種）
        # 根源是 Hybrid-A* 的離散化（關掉 smooth_path 也一樣）：終點差幾公分、差幾度，搜出來的路徑就不同。
        # 所以同一個目標多規劃幾條——終點原樣，加上沿車頭 ±shift、橫向 ±shift、朝向 ±dyaw——用 _path_score 挑最好的
        # （車子轉不過去的弧長、折角折返、微折返、折返數、倒車長、路徑長）。
        # 候選終點離真正終點超過 plan_candidate_max_goal_err_m 的不收（離線測「門口->貴賓室」時，擾動後的終點落進
        # 起點的容許範圍，規劃器回一條長度 0 的路徑）。選中的路徑最後一點朝向設回真正終點的朝向（終點對齊用）。
        # 離線（6 地點兩兩 30 條、規劃半徑 1.40）：折返 62 -> 44、折角折返 11 -> 4、微折返 21 -> 9，每對多花約 0.2 秒。
        # shift 0.06 m 遠小於到點容許 goal_tolerance_m 0.20；dyaw 2.8° 小於終點對齊容許 5°（不會多一次三點對齊）。
        # plan_candidates:=false＝舊行為（只規劃一次）。每次規劃都重讀，ros2 param set 立即生效。
        self.declare_parameter("plan_candidates", True)   # ★ 10/27 傍晚 A/B 新 4/4、舊 0/4 → 維持開（見 lookahead_interpolate）
        self.declare_parameter("plan_candidate_shift_m", 0.06)
        self.declare_parameter("plan_candidate_dyaw_deg", 2.8)
        self.declare_parameter("plan_candidate_max_goal_err_m", 0.10)
        # ★ 2026-10-24：yaml 的規劃半徑放大到 1.40 之後，窄處可能規劃不出來。原樣與所有候選都失敗時，依序把
        #   planner_server 的 GridBased.minimum_turning_radius 暫時降到這些值再試一次（只試原樣終點；每改一次 Smac
        #   都要重建查找表，實測阻塞約 5 秒），成功與否最後都非同步設回原值。<= 0 的值略過；[0.0]＝不降級（舊行為）。
        #   降級得到的路徑可能有車子轉不過去的地方——可行性檢查會照實警告。
        # ★ 10/27 傍晚：規劃半徑改回 1.40（A/B 新 4/4），窄處規劃不出來時照原設計降到 1.20、0.95 再試。
        self.declare_parameter("plan_fallback_radii", [1.20, 0.95])
        # ── 防撞煞住太久 = 前方被擋住（2026-10-08）──────────────────────────
        # collision_monitor（Jazzy）只在「換狀態」時發訊息，持續 APPROACH 時最後一則一直是 APPROACH。
        # 10/01 把 `_safety_braking` 的 1 秒過期拿掉後，煞車被永久當成「被煞停、不算卡住」：
        # 防撞在離障礙 10~15 cm 就把車煞住，path_teach 自己的停車門檻（車頭前 5 cm）又永遠輪不到，
        # 於是車子靜止到導航總逾時（模擬 NAV_1008 的 G1：277 秒沒動、沒有任何事件）。
        # 解法：煞車持續超過 cm_brake_wait_sec 而且車沒動 → 視為「前方被擋住」，改走
        # 「停車等待／分類新障礙／脫困」那條有逾時的流程，並鎖定；淨空回來
        # （> 停車門檻 + cm_brake_release_m）才解除，避免放開又衝。
        self.declare_parameter("cm_brake_wait_sec", 4.0)
        self.declare_parameter("cm_brake_release_m", 0.15)
        # ★ 2026-10-08 獨立審查補洞：防撞在煞、本節點卻量到前方是空的（兩邊看到的世界不一樣，
        #   例如防撞吃到本節點已濾掉的自身鋁擠條回波，或旁邊有東西在防撞範圍內卻不在行進帶裡）。
        #   上面的鎖定會因「淨空夠大」在同一圈解除，而 _cm_braking 仍為真 -> 三個卡住判準全被壓住
        #   -> 沒有任何出口，只剩導航 300 秒總逾時。這種「各說各話」要有自己的有限出口：
        #   煞車持續超過這麼久、車子沒動、本節點又不覺得被擋 -> 直接中止並講清楚原因。
        #   ★ 不走脫困：脫困會繞過防撞，而防撞下一拍照樣會煞，脫困救不了「兩邊看到不同東西」。
        self.declare_parameter("cm_brake_abort_sec", 15.0)
        # ── 脫困（2026-08-03 加）─────────────────────────────
        #
        # 原本擋住就只會等，等滿 wait_timeout 才放棄。**障礙是牆的時候，
        # 等待永遠不會成功。** 實測倒車過轉角時右後輪頂到牆，車子等了
        # 20 秒然後放棄——而它需要的只是「往前退開一點、換個角度再進」，
        # 那正是人開車過窄轉角的標準做法（三點轉向）。
        #
        # 動態障礙（人擋路）該等、靜態障礙（牆）該脫困，兩者外觀一樣，
        # 沒辦法從單幀掃描分辨。所以策略是「先等一下下，還在就試著脫困」：
        # 人通常幾秒內會讓開，牆不會。
        self.declare_parameter("escape_after_sec", 4.0)     # 等這麼久還沒通就試脫困
        self.declare_parameter("escape_distance_m", 0.35)   # 沿路徑往回退多遠
        # 3 -> 10（2026-08-03 實測）。使用者回報「修正動作是對的，
        # 但三次前後退太少」。窄轉角的三點轉向本來就要來回好幾趟才轉得夠，
        # 每次只轉 20 度，要轉過 60~90 度的彎需要 4~6 次。
        self.declare_parameter("max_escapes", 10)
        # ★★ 2026-10-15（T2：G5 回程逾時）：同一處反覆「判定卡住→脫困→又回到原處」就交回導航層 ★★
        #
        # 模擬獨立試驗矩陣（evidence/matrix/）：G5 在走廊盡頭掉頭，脫困成功（轉 35 度、移 0.6 m）
        # 但路徑追蹤又在**同一個路徑索引**（6~12）卡住，每輪約 28 秒，一輪接一輪直到 240 秒逾時
        # （HEAD／R120／R105 共 9 趟中 7 趟卡了 3 輪以上；6 趟成功的裡有 4 趟是靠「第一次重播失敗 -> 重新規劃出另一條路」才通。
        #   詳見 docs/cloud/reports/T2_g5_regression.md；N 很小，這是假設不是定論）。
        # `_escape_stalled` 管的是「脫困本身零進展」，這裡管的是「脫困有進展、路徑沒進展」，兩者不同。
        # 同一處（索引相差 <= stall_site_idx_tol）累計第 N 次判定卡住時不再脫困，放棄這條路徑，
        # 由導航層清成本地圖後重新規劃（照一般失敗計一次重試）。0 = 關閉（回到只受 max_escapes 限制）。
        # ★ 只改「卡住之後要不要再試同一招」，不碰任何煞車／停車／硬停判定。
        self.declare_parameter("stall_site_replan_after", 4)
        self.declare_parameter("stall_site_idx_tol", 2)
        # ★★ 2026-08-29：同一個地方零進展的脫困，最多容忍幾次 ★★
        #
        # 8/29 三趟 CSV（replay_path_75c58190328b_*.csv）量到的病：
        #   同一個路徑索引脫困 9 次，其中 3 次 log 自己印
        #   「弧線被擋，只轉了 +0 度」—— 零進展仍原地重試同一招，
        #   而**每一次脫困都在破壞定位**（同日三次獨立確認：
        #   掃描吻合度 94.2%→60.8%、100.0%→62.6%，AMCL 把 50~60 度
        #   的實轉記成 140 度）。無效脫困不是「沒用」，是**負作用**。
        #
        # 規則：連續兩次脫困（中間沒有沿路徑實質推進）都「幾乎沒轉（<8 度）
        # 也幾乎沒移（<0.10 m）」：
        #   第 1 次 -> 升級：下一次脫困強制先直線拉開（_escape_force_straight）
        #   第 2 次 -> 止損：直接放棄並講清楚，不再把 AMCL 愈轉愈爛
        self.declare_parameter("escape_stall_max", 2)
        # 終點段推不動時，容差放寬幾倍才收下（見 _follow_loop 的「終點附近不要脫困」）。
        # 2.0 表示 goal_tolerance_m 0.20 -> 最多收到 0.40 m。
        self.declare_parameter("goal_tol_relax", 2.0)
        # ★★ 2026-08-24：終點朝向對齊（三點調頭）★★
        #
        # 使用者要求「位置誤差 3 cm、朝向誤差 5 度以內」。單靠純追蹤做不到，
        # 因為阿克曼車**不能原地轉**：純追蹤把車開到位置上時，朝向是路徑幾何
        # 決定的副產品，沒有任何一段程式在管它。
        #
        # 對稱三點調頭可以：前進打左舵、後退打右舵，**兩段都把車頭往同一個
        # 方向轉**。驗算（自行車模型 dθ/dt = v·tanδ/L）：
        #     前進 v>0、δ>0(左)  ->  dθ > 0
        #     後退 v<0、δ<0(右)  ->  dθ = (-v)(-tanδ)/L > 0   ← 同向再加一次
        # 所以一個來回給 2s/R 的朝向，而位置的前後位移大部分互相抵銷。
        #
        # 空間需求比直覺小很多：修 19 度 = 0.33 rad，總弧長 0.95 x 0.33 = 0.31 m，
        # 拆成一個來回就是**前後各 0.16 m** —— 走廊裡做得到。
        self.declare_parameter("goal_align_enable", True)
        self.declare_parameter("goal_align_yaw_tol_deg", 5.0)
        self.declare_parameter("goal_align_max_cycles", 4)
        self.declare_parameter("goal_align_leg_max_m", 0.25)
        # 對齊時的速度。要**明顯高於死區 0.085**，否則整段動作等於沒下指令。
        # ★ 死區會隨電壓上升（0.085 是 23.7 V 量的），所以留了餘裕。
        self.declare_parameter("goal_align_speed", 0.13)
        # 一段最少要有這麼多淨空才敢動
        self.declare_parameter("goal_align_min_clear_m", 0.32)
        # ── 連續三點轉向（2026-08-10，依使用者現場示範）──────────────
        # 「方向打滿 -> 前後反向打 -> 多次 -> 需要開啟避障」。
        # 一次 _do_escape 裡連做幾段（而不是做一段就把控制權還給純追蹤，
        # 讓它在段與段之間把車推回夾點、而且那幾秒沒有防撞旁路）。
        # 3 段的理由：一段目標 35 度，三段約 105 度，足夠應付 90 度轉角；
        # 再多會把車推出可用空間，而走廊淨寬只有 0.99 m。
        self.declare_parameter("escape_legs_max", 3)
        # 累計轉夠這麼多就收手，不必做滿段數
        self.declare_parameter("escape_total_dyaw_deg", 80.0)
        # 進度檢查：索引這麼久沒前進就當卡住。
        #
        # 2026-08-03 實測：脫困原本只掛在 waiting 狀態，但車子頂到牆時
        # 淨空還沒低到 stop 門檻，狀態是 **slowing**——它用 30% 速度一直
        # 頂著牆，輪子打滑、位姿慢慢漂，直到偏離超過 60 cm 才被攔下。
        # 從頭到尾索引都停在 65/149。
        #
        # 「有沒有在前進」比「看到什麼」可靠得多：不管是頂到牆、輪子打滑、
        # 還是控制器算不出可行解，索引不動就是卡住。
        self.declare_parameter("no_progress_sec", 5.0)
        # no_progress_sec 內至少要沿路徑推進這麼多才算「有在前進」。
        # 取 8 cm：slowing 時速度 30% ≈ 0.03 m/s，5 秒能走 15 cm，
        # 留一半餘裕。用弧長而不是索引數，才不會被點距影響
        # （教導路徑 5 cm、nav2 規劃路徑 15 cm，差三倍）。
        self.declare_parameter("stuck_min_advance_m", 0.08)
        # 「有下指令卻沒動」的比例門檻：實際速率低於指令速率的這個比例，
        # 且持續 no_progress_sec，才算卡住。0.3 = 只跑到指令的三成。
        # ★ 不要用「沿路徑前進多快」當判準——慢慢開不是卡住（見 _follow_loop）。
        self.declare_parameter("stuck_speed_ratio", 0.30)
        # 第二個卡住判準：no_progress_sec 內沿路徑推進不到這麼多公尺就算卡住，
        # 即使車子有在動。0 = 停用。用弧長不用索引（索引會被點距背叛）。
        # 0.10 m 的來源：正常最慢也有 0.03 m/s × 5 s = 0.15 m。
        self.declare_parameter("stall_progress_m", 0.10)
        # 脫困時側向淨空低於這個值就否決「往那一邊轉」的決定（0 = 停用）。
        # 車身半寬 0.185，0.15 表示已經非常貼牆了才介入，不干擾正常朝向修正。
        self.declare_parameter("wall_veto_m", 0.15)
        # 橫移置中（使用者配方：前進打一邊走多、再回打另一邊走少）。
        # 只在側向淨空低於 centre_trigger_m 時才做——它會佔用前方空間。
        self.declare_parameter("centre_enable", True)
        self.declare_parameter("centre_trigger_m", 0.12)
        self.declare_parameter("centre_leg_sec", 1.6)
        self.declare_parameter("centre_back_ratio", 0.65)
        # 脫困方向改由「哪一端空間大」決定，而不是路徑行進方向。
        # margin 是推翻預設所需的最小差距，避免兩端差不多時反覆橫跳。
        self.declare_parameter("escape_dir_by_space", True)
        self.declare_parameter("escape_dir_margin_m", 0.15)
        # 打滑偵測：no_progress_sec 內掃描簽章的**中位數**變化低於這個值（公尺）
        # 而且一直在下指令，就判定輪子在空轉。0 = 停用。
        #
        # 0.02 的來源：2026-08-10 實測車子靜止時中位數雜訊是 0.10~0.75 cm，
        # 取 2 cm 留約三倍餘裕。
        # ⚠️ **門檻的另一半還沒驗**：「車子真的在動時中位數會是多少」需要
        #    實機移動量測，使用者不在場時不做。走廊裡沿長軸移動時，打到側牆
        #    的光束其垂直距離幾乎不變，中位數可能比預期小 —— 這是這個判準
        #    最可能失效的地方，上機第一件事就是量它。
        self.declare_parameter("scan_still_m", 0.02)
        # base_footprint -> laser 的 x 偏移（查 TF：0.089）。
        # ★ 不要跟 0.311 搞混 —— 那是「雷達到車頭保險桿」的距離。
        #   用錯會讓每個雷射點多推 0.222 m；在走廊裡沿長軸看不出來
        #   （平行牆的縱向歧義），進到房間才會冒出來。
        self.declare_parameter("laser_x_offset_m", 0.089)
        # ★★ 2026-10-22：雷射的「左右」偏移（base_footprint 座標，單位 m，正 = 雷射在車身中線的左邊）★★
        #
        # 廠商 robot_model.yaml 寫雷射在 [0.08874, 0.00067, 0.11102]，左右只偏 0.67 mm＝正中間；
        # 本檔所有車身矩形（_body_margin、_side_clearance、_end_gaps、_arc_clearance、_forward_clearance、
        # _blocking_points）也都假設車身中線＝雷射 y=0、左右各 0.185 m。
        # 但 10/20 三次自身回波量測（10/05、10/20 兩個朝向）顯示兩側鋁擠條造成的死角**不對稱**：
        # 左 85.3°～114.4°（29.1°）、右 251.7°～272.5°（20.8°），中心鏡像誤差只有 2°（雷射沒轉歪）。
        # 同一根鋁擠條越近擋住的角度越大 → 右邊比左邊遠約 1.4 倍 → 推算雷射偏左約 2.2～2.8 cm
        # （推算，前提是兩根一樣、對稱；使用者 10/22 說「好像的確光達不是正中間」）。
        # 偏 2.5 cm 的後果：左側淨空被低估 2.5 cm（保守）、**右側被高估 2.5 cm**（6 cm 的硬停門檻實際只剩約 3.5 cm）。
        # 預設 0.0＝舊行為。量到實際值後：ros2 param set /path_teach_cc_node laser_y_offset_m 0.025
        # （每趟重播開始時重讀，不必重啟；±0.10 以外視為輸入錯誤，夾到 ±0.10）。
        self.declare_parameter("laser_y_offset_m", 0.0)
        # 單側空隙低於這個值就啟動貼牆排斥，把追蹤目標往外推。
        # 做成「靠太近才推開」而不是「隨時往中間拉」：後者會跟路徑追蹤打架，
        # 有些路徑本來就該貼一邊走。
        # ★ 2026-08-10 從 0.15 拉到 0.25 ★
        #
        # 實測診斷行：「側 左0.20/右0.39  排斥+0.00  曲率（未飽和）」——
        # 車子已經明顯偏左，但 0.20 > 0.15 所以排斥完全不作用；
        # 等它漂到 0.05 才開始推，那時需要的修正量已經超過曲率上限
        # （最小轉彎半徑 0.80 m -> 曲率上限 1.25/m），推了也做不到。
        # 使用者的描述是「太貼近左邊門框了」。
        #
        # 走廊 0.99 m、車寬 0.37 m -> 置中時兩側各約 0.31 m。
        # 0.25 的選法：置中時仍然不推（不跟循跡打架，維持原設計意圖），
        # 但一偏到 0.25 就開始溫和修正 —— 在曲率還夠用的時候。
        self.declare_parameter("wall_keepout_m", 0.25)
        self.declare_parameter("wall_push_max_m", 0.12)

        p = self.get_parameter
        self.map_frame = p("map_frame").value
        self.robot_frame = p("robot_frame").value
        self.record_spacing = float(p("record_spacing_m").value)
        self.record_angle = float(p("record_angle_rad").value)
        self.max_points = int(p("max_points").value)
        self.follow_speed = float(p("follow_speed").value)
        self.maneuver_speed = float(p("maneuver_speed").value)
        self.reverse_speed = float(p("reverse_speed").value)
        self.min_move_speed = abs(float(p("min_move_speed").value))
        self.deadband_stop_ratio = abs(float(p("deadband_stop_ratio").value))
        self._deadband_stops = 0
        self._deadband_hits = 0
        self.la_min = float(p("lookahead_min_m").value)
        self.la_max = float(p("lookahead_max_m").value)
        self.la_k = float(p("lookahead_k").value)
        self.la_rev_scale = float(p("lookahead_reverse_scale").value)
        self.la_rev_ahead = abs(float(p("lookahead_reverse_ahead_m").value))
        self.rev_front_axle = bool(p("reverse_track_front_axle").value)
        self.axle_spacing = abs(float(p("axle_spacing_m").value))
        self.xte_window = int(p("xte_window_pts").value)
        self.max_yaw_err = math.radians(abs(float(p("max_yaw_error_deg").value)))
        self.warn_yaw_err = math.radians(abs(float(p("warn_yaw_error_deg").value)))
        self.yaw_strikes_max = max(1, int(p("yaw_error_strikes").value))
        # ★★ 2026-08-24：改用「秒」而不是「週期數」★★
        #
        # 8/20 把 strikes 從 8 改成 40，理由是「40 次 = 2 秒 @ 20 Hz」。
        # 但 8/24 實測**實際迴圈頻率是 15.4 Hz**（102.8 秒 1583 筆），
        # 所以 40 次其實是 **2.6 秒**，而不是說好的 2 秒。
        #
        # 週期數這個單位本身就是錯的：它把「要歪多久才算真的歪了」這個
        # **物理問題**綁在「這台機器現在跑多快」這個**負載問題**上。
        # 相機一開、CPU 一忙，同一個 40 就變成 4 秒。
        # 改成秒之後，頻率是多少都不影響判準。
        self.yaw_error_secs = abs(float(p("yaw_error_sec").value))
        self.cusp_yaw_grace = abs(float(p("cusp_yaw_grace_sec").value))
        self.min_radius = float(p("min_turning_radius").value)
        # 左右分開的最小轉彎半徑（見宣告處的長註解）。
        # 韌體是原廠的、不動它——不對稱在 ROS 2 端補償。
        self.asym_turn = bool(p("asymmetric_turning").value)
        self.min_radius_right = float(p("min_turning_radius_right").value)
        self.min_radius_left = float(p("min_turning_radius_left").value)
        if not self.asym_turn:
            self.min_radius_right = self.min_radius
            self.min_radius_left = self.min_radius
        self.jump_dist_limit = float(p("jump_dist_limit_m").value)
        # merge_min_segment_m 刻意**不**在這裡快取（見宣告處）：它要能在
        # 錄製前用 `ros2 param set` 臨時調整，快取了就永遠讀不到新值。
        self.goal_tol = float(p("goal_tolerance_m").value)
        self.goal_relax = abs(float(p("goal_tol_relax").value))
        self.align_enable = bool(p("goal_align_enable").value)
        self.align_yaw_tol = math.radians(abs(float(p("goal_align_yaw_tol_deg").value)))
        self.align_max_cycles = int(p("goal_align_max_cycles").value)
        self.align_leg_max = abs(float(p("goal_align_leg_max_m").value))
        self.align_speed = abs(float(p("goal_align_speed").value))
        self.align_min_clear = abs(float(p("goal_align_min_clear_m").value))
        self.control_dt = 1.0 / max(1.0, float(p("control_rate").value))
        self.max_xte = float(p("max_cross_track_m").value)
        self.escape_grace = float(p("escape_grace_sec").value)
        self.cusp_pause = float(p("cusp_pause_sec").value)
        self.obs_slow = float(p("obstacle_slow_m").value)
        self.obs_stop = float(p("obstacle_stop_m").value)
        self.obs_stop_rev = float(p("obstacle_stop_reverse_m").value)
        self.obs_half_w = float(p("obstacle_half_width_m").value)
        self.body_margin_stop = float(p("body_margin_stop_m").value)
        self.disable_mask_on_replay = bool(p("disable_mask_on_replay").value)
        self._margin_stops = 0
        self._side_warns = 0      # 側向警告節流用（★ 不要共用 _margin_stops）
        self.avoid_max = float(p("avoid_max_offset_m").value)
        self.avoid_step = float(p("avoid_step_m").value)
        self.avoid_clear = float(p("avoid_clearance_m").value)
        self.wait_timeout = float(p("wait_timeout_sec").value)
        self.new_obstacle_enabled = bool(p("new_obstacle_enabled").value)
        self.new_obstacle_wait = float(p("new_obstacle_wait_sec").value)
        self.new_obstacle_map_tol = float(p("new_obstacle_map_tol_m").value)
        self.new_obstacle_min_ratio = float(p("new_obstacle_min_ratio").value)
        self.new_obstacle_speech = str(p("new_obstacle_speech").value)
        self.plan_clear_settle = float(p("plan_clear_settle_sec").value)
        self.keep_new_obstacles_sec = max(0.0, float(p("keep_new_obstacles_sec").value))
        self._new_obstacle_mono = -1e9      # 最近一次以 [新障礙] 結束的時間（見 keep_new_obstacles_sec）
        self.cm_brake_wait = float(p("cm_brake_wait_sec").value)
        self.cm_brake_release = float(p("cm_brake_release_m").value)
        self.cm_brake_abort = float(p("cm_brake_abort_sec").value)
        self._occ = None              # 靜態地圖（只給新障礙判斷用）
        self._last_speech_t = 0.0
        self.escape_after = float(p("escape_after_sec").value)
        self.escape_dist = float(p("escape_distance_m").value)
        self.max_escapes = int(p("max_escapes").value)
        self.stall_site_limit = int(p("stall_site_replan_after").value)
        self.stall_site_idx_tol = int(p("stall_site_idx_tol").value)
        self.escape_stall_max = int(p("escape_stall_max").value)
        self.escape_legs_max = int(p("escape_legs_max").value)
        self.escape_total_dyaw = math.radians(float(p("escape_total_dyaw_deg").value))
        self._escape_leg_yaw = None
        self.no_progress = float(p("no_progress_sec").value)
        self.stuck_min_advance = float(p("stuck_min_advance_m").value)
        self.stuck_speed_ratio = float(p("stuck_speed_ratio").value)
        self.stall_progress = float(p("stall_progress_m").value)
        # ★ 2026-10-20：硬停事件的遲滯與逾時（見 margin_resume_m 的宣告說明）
        self._refresh_margin_params()
        # ★ 2026-10-24：循跡即時修正三件事（見 lookahead_interpolate 的宣告說明）
        self._refresh_tracking_params()
        self._trace_fh = None         # 逐拍紀錄（見 trace_csv_dir）
        self._trace_t0 = 0.0
        self.wall_veto_m = float(p("wall_veto_m").value)
        self.centre_enable = bool(p("centre_enable").value)
        self.centre_trigger_m = float(p("centre_trigger_m").value)
        self.centre_leg_sec = float(p("centre_leg_sec").value)
        self.centre_back_ratio = float(p("centre_back_ratio").value)
        self.escape_dir_by_space = bool(p("escape_dir_by_space").value)
        self.escape_dir_margin = float(p("escape_dir_margin_m").value)
        self.scan_still_m = float(p("scan_still_m").value)
        self.laser_x = float(p("laser_x_offset_m").value)
        self.laser_y = max(-0.10, min(0.10, float(p("laser_y_offset_m").value)))   # ★ 2026-10-22，見宣告處
        self.scan_stale_sec = float(p("scan_stale_sec").value)
        _flat = [float(v) for v in p("self_mask_sectors_deg").value]
        self.self_sectors = [(_flat[i], _flat[i + 1]) for i in range(0, len(_flat) - 1, 2)]
        self.self_mask_max_range = float(p("self_mask_max_range_m").value)
        self._self_idx_key = None     # (angle_min, angle_increment, 點數) —— 變了才重算哪些索引在扇區內
        self._self_idx: List[int] = []
        if self.self_sectors and self.self_mask_max_range > 0.0:
            self.get_logger().info(
                f"自身回波過濾：{', '.join(f'{a:.0f}~{b:.0f}' for a, b in self.self_sectors)} 度內、"
                f"近於 {self.self_mask_max_range:.2f} m 的點不算障礙（鋁擠條，見 self_mask_sectors_deg）")
        self.wall_keepout = float(p("wall_keepout_m").value)
        self.wall_push_max = float(p("wall_push_max_m").value)

        # ── 狀態 ──────────────────────────────────────────────
        # ★ 2026-10-23：TF 監聽改成需要時才掛（lazy_tf.py）。所有位姿都經過 _robot_pose()：
        #   錄製（50 Hz）與重播／脫困時一直在查 → 監聽一直接著，行為跟以前一樣；
        #   閒置（沒有錄製也沒有重播）30 秒就拆掉——10/20 全功能同開時本節點閒置也吃 25~38%，
        #   tf_bench 量到光掛著 TransformListener 就 0.8% → 17.1%（單核）。
        #   tf_idle_sec <= 0 會一直掛著（等同舊行為），出問題時可以一行參數退回。
        self.declare_parameter("tf_idle_sec", 30.0)
        self._tf = LazyTf(self, idle_sec=float(self.get_parameter("tf_idle_sec").value), qos=20)   # 靜態 TF 用 LazyTf 的標準 QoS（★ 10/24）

        self._db_lock = threading.Lock()
        self._paths: dict = {}          # path_id -> {"meta": {...}, "points": [PathPoint]}
        self._db_dir = os.path.join(os.path.expanduser("~"), ".smartnav", "path_database")
        os.makedirs(self._db_dir, exist_ok=True)
        self._db_file = os.path.join(self._db_dir, "paths.json")
        self._load_db()

        self._recording = False
        self._rec_points: List[PathPoint] = []
        self._rec_lock = threading.Lock()

        self._scan: Optional[LaserScan] = None
        self._scan_lock = threading.Lock()
        # ★★ 2026-09-06：掃描新鮮度。原本只有 self._scan，而它一旦被設過就
        #   **永遠不會變回 None** —— 雷達停掉後，下面五個讀取點會繼續拿著
        #   最後那一張快照當現況，而其中四個是安全檢查（車身外緣硬停、貼牆
        #   否決、脫困弧線淨空）。
        #
        #   實機證據：`.ros/log` 裡 global_costmap 曾連續警告
        #   `/scan_slam observation buffer has not been updated`，
        #   從 1.58 秒一路數到 **10.58 秒**（2026-08-27 那次），
        #   接著才是 TF 外推失敗。也就是說「掃描停了但節點都還活著」
        #   在這台車上是**發生過的實況**，不是假想。
        #
        #   ★ 這與今天在 stuck_detector_cc 修的是同一個型態：
        #     「沒有觀測」被當成「觀測到安全值」。
        #   ★ 好消息是四個幾何檢查點對 None 本來就寫成保守側
        #     （回 0.0 = 當作貼牆），所以只要讓過期的掃描「等於沒有」，
        #     那四處**不必改任何邏輯**就自動繼承正確行為。
        self._scan_time = 0.0
        self._scan_stale_warned = False

        self.current_map = ""
        self._following = False
        self._active_path_id = ""
        self._rec_jumps = 0
        self._rec_abort_reason = ""

        # ── 介面 ──────────────────────────────────────────────
        cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        self.cmd_pub = self.create_publisher(Twist, p("cmd_topic").value, cmd_qos)

        # 脫困旁路：直接發到底盤訂閱的話題，繞過 collision_monitor。
        # 平時不發任何東西 —— 只有 _escape_bypass 為 True 時才會有輸出。
        self._live_start = None      # _plan_cb 標記用，見 _plan_leg
        self._escape_bypass = False
        self.escape_bypass_speed = abs(float(p("escape_bypass_speed").value))
        self.bypass_pub = None
        if bool(p("escape_bypass_enabled").value):
            bypass_topic = p("escape_bypass_topic").value
            if bypass_topic == p("cmd_topic").value:
                # 兩者相同就沒有旁路可言，而且會變成對同一話題重複發布
                self.get_logger().warn(
                    f"escape_bypass_topic 與 cmd_topic 都是 {bypass_topic}，旁路停用")
            else:
                self.bypass_pub = self.create_publisher(Twist, bypass_topic, cmd_qos)
                self.get_logger().info(
                    f"脫困防撞旁路已啟用：{bypass_topic}，"
                    f"速度上限 {self.escape_bypass_speed:.2f} m/s")

        # ★ 把三層轉彎半徑一次印出來（2026-08-10）★
        #
        # 這三個數字**必須滿足 韌體 ≤ 控制器 ≤ 規劃器**，否則會出現
        # 「規劃器產生控制器做不到的路徑」或「控制器發舵機到不了的指令」。
        # 8/10 就同時踩到兩個：規劃器被調到 0.76 而控制器還是 0.80，
        # 且左右都用同一個值而實車左轉只到 0.944。
        # 這種不一致在 log 裡看不見、跑起來也不報錯，只會表現成「循跡變差」，
        # 所以每次啟動都印一次，讓它變成看得見的東西。
        if self.asym_turn:
            self.get_logger().info(
                f"轉彎半徑（左右分開）：左 {self.min_radius_left:.2f} m / "
                f"右 {self.min_radius_right:.2f} m　"
                f"| 實測極限 左 0.944 / 右 0.751　| 韌體硬限 0.750（對稱）")
            self.get_logger().info(
                f"　→ 曲率上限：左 {1.0/self.min_radius_left:.3f} / "
                f"右 {1.0/self.min_radius_right:.3f} /m　"
                f"（可行性門檻 左 {self.min_radius_left*0.95:.2f} / "
                f"右 {self.min_radius_right*0.95:.2f}）")
            self.get_logger().warn(
                "　★ nav2 的 minimum_turning_radius 是單一對稱值，請確認它 ≥ "
                f"{self.min_radius_right:.2f}；規劃器比控制器緊會產生跟不上的路徑")
        else:
            self.get_logger().warn(
                f"轉彎半徑用對稱舊行為：{self.min_radius:.2f} m（asymmetric_turning=false）"
                "　★ 實車左轉極限是 0.944，這個設定會在左轉時發出舵機到不了的指令")
        # 讓 RViz / HMI 看得到目前在追哪條路徑
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.path_pub = self.create_publisher(Path, "taught_path", latched)

        # ★ 2026-12-01：局部追蹤狀態給 HMI 畫（前視點、含繞障／貼牆偏移的實際目標點、預測弧線）。
        #   taught_path 只有整條路徑，車子繞障時藍線不動，畫面上看不出它正在往哪裡開。
        #   JSON 字串（不另開 msg，免得 smartnav_msgs 重編牽動全部套件），欄位見 _publish_local_track。
        #   純顯示用：不影響控制。沒有人訂閱時連算都不算；local_track_hz <= 0 完全關掉。
        #   BEST_EFFORT：掉一筆下一筆就補上，不可以讓控制迴圈等網路。
        self.declare_parameter("local_track_hz", 5.0)
        self.declare_parameter("local_track_horizon_sec", 2.0)
        self._local_track_t = 0.0
        self.local_track_pub = self.create_publisher(
            String, "local_track", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                              history=HistoryPolicy.KEEP_LAST))

        scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST)
        # 錄製時的行進方向：直接看送給底盤的速度指令，不要用位置反推。
        #
        # 原本從「位移向量與車頭的夾角」推方向。慢速來回修正（門口掉頭）時
        # **AMCL 的位置抖動跟真實位移同一個量級**，夾角落進模糊帶，
        # 程式就沿用上一點的方向 —— 整段 K-turn 被記成單向行駛。
        # 重播時純追蹤把「前後修正」當成一條連續弧線去追，
        # 而那條弧線的曲率遠超物理極限（實測有 25 rad/m，半徑 4 cm），
        # 車子打滿舵也走不出去。
        #
        # 速度指令的正負號是**確定的**：使用者按前進鍵就是正、後退鍵就是負。
        # 拿最不可靠的資料（AMCL 位置）去解一個已知的問題，是本末倒置。
        self._cmd_dir = 1
        # 最後一次收到有效速度指令的時刻。**目前只寫不讀**——本來想做
        # 「指令過期就不信任方向」的 timeout，但沒有實測依據可以決定
        # 多久算過期：設太短，正常的減速停頓會被誤判成方向失效；
        # 設太長就沒有意義。留著時間戳是為了之後要補判斷時不用再動 callback。
        # 在補上之前，_cmd_dir 會無限期沿用最後一次的方向——錄製時操作者
        # 一直在遙控，所以實務上不會遇到，但換控制來源時要記得這件事。
        self._cmd_dir_t = 0.0
        # 一串脫困共用的轉向（見 _do_escape）。每次真的往前推進就清掉，
        # 讓下一次卡住重新判斷。
        self._escape_steer: Optional[float] = None
        # 零進展脫困追蹤（★ 2026-08-29，_follow_loop 起跑時會再重設一次）
        self._last_escape_dyaw = float("inf")
        self._last_escape_move = float("inf")
        self._escape_stall_count = 0
        self._escape_force_straight = False
        self._cmd_v_last = 0.0        # 最後一次下的線速度指令（卡住判定用）
        from rclpy.qos import ReliabilityPolicy as _RP
        self.create_subscription(
            Twist, p("record_cmd_topic").value, self._cmd_cb,
            QoSProfile(depth=1, reliability=_RP.RELIABLE, history=HistoryPolicy.KEEP_LAST))
        self.create_subscription(LaserScan, p("scan_topic").value,
                                 self._scan_cb, scan_qos, callback_group=cb)
        self.create_subscription(String, "current_map", self._map_cb, latched,
                                 callback_group=cb)
        # 靜態地圖：判斷擋路的是不是「地圖上沒有的新東西」（見 new_obstacle_* 參數）
        self.create_subscription(OccupancyGrid, p("new_obstacle_map_topic").value,
                                 self._occ_cb, latched, callback_group=cb)
        # 請借過：走平板 HMI 的瀏覽器語音（車上沒有喇叭）
        self.speech_pub = self.create_publisher(String, "speech_text", 10)

        # ★★★ 2026-08-25：防撞煞車 ≠ 卡住 ★★★
        #
        # `_publish_cmd` 把 `_cmd_v_last` 記在**鏈路縮放之前**（本檔 :2100），
        # 而卡住判定拿它跟里程計比。所以 collision_monitor 一煞車就會變成：
        #
        #     防撞判定要撞了 -> 把速度壓到馬達不轉（死區 0.085）
        #       -> path_teach 記的是自己送出的 0.10
        #       -> 「有下指令但車子沒動」-> 判定卡住
        #       -> _do_escape -> _escape_bypass = True -> 直接發 /cmd_vel
        #       -> ★ 繞過 collision_monitor，朝著它剛判定會撞的方向硬推
        #
        # **安全機制的動作，變成了推翻它自己的理由。**
        #
        # 既有的 `margin_stop_t` 只擋 path_teach **自己**的車身外緣硬停，
        # 擋不到 collision_monitor 的煞車 —— 那是另一個節點做的決定，
        # 本節點看不到，除非訂閱它的狀態。
        self._cm_action = None
        self._cm_action_t = 0.0
        self._cm_polygon = ""
        self._cm_warned = False
        if CollisionMonitorState is not None:
            self.create_subscription(
                CollisionMonitorState, "collision_monitor_state", self._cm_cb,
                QoSProfile(depth=1, reliability=_RP.RELIABLE,
                           history=HistoryPolicy.KEEP_LAST),
                callback_group=cb)
        else:
            self.get_logger().error(
                "✗ 匯入 nav2_msgs/CollisionMonitorState 失敗 —— 無法分辨"
                "「被防撞煞停」與「真的卡住」。防撞一煞車就會誤判卡住並脫困，"
                "而脫困會繞過防撞。先修這個匯入。")

        # ★★ 2026-10-08 獨立審查：緊急停止停不住 /unwedge ★★
        #
        # /unwedge 是同步服務：_unwedge_cb 設 _escape_bypass 後直接發 cmd_vel（繞過
        # collision_monitor），_unwedge_leg 只看逾時、位移、6 cm 車身外緣，**沒有任何取消或急停
        # 檢查**。HMI 的 /api/estop 做的是「遙控送零速＋取消所有 action goal＋取消作業」——
        # 服務不在這三項之內，零速又被旁路蓋掉。最久約 40 秒車子照樣在動。
        # 話題 unwedge_abort（Empty）由三處發布：HMI 緊急停止、導航動作在取消時、
        # 地圖服務在取消時。回呼只設旗標（要在別的執行緒跑 —— 服務回呼正占著一條），
        # 脫困迴圈每 50 ms 檢查，_publish_cmd 也會把指令歸零，漏掉任何出口都不會再發非零指令。
        # 只在脫困進行中才收（_unwedge_running）：否則一次沒有脫困時的急停會留下舊旗標，
        # 之後的 _do_escape（也走旁路）一發指令就被歸零。
        self._unwedge_abort = threading.Event()
        self._unwedge_running = False
        self.create_subscription(
            Empty, "unwedge_abort", self._unwedge_abort_cb,
            QoSProfile(depth=10, reliability=_RP.RELIABLE, history=HistoryPolicy.KEEP_LAST),
            callback_group=cb)

        self.create_service(RecordPath, "record_path", self._record_cb, callback_group=cb)
        self.create_service(ListTaughtPaths, "list_taught_paths", self._list_cb,
                            callback_group=cb)
        self.create_service(DeleteTaughtPath, "delete_taught_path", self._delete_cb,
                            callback_group=cb)
        self.create_service(PlanTaughtPath, "plan_taught_path", self._plan_cb,
                            callback_group=cb)
        # ★★ 2026-08-17：把車子從「規劃器不肯出手」的位置推開 ★★
        # 見 _unwedge_cb 的長註解。這是當天實測發現的系統性死結的唯一解。
        self.create_service(Trigger, "unwedge", self._unwedge_cb, callback_group=cb)
        # ★ 2026-08-19：自主重播期間把車尾遮蔽關掉，換回全 360 度偵測。
        #   遮蔽只有「操作者跟在車後」時才需要（建圖／錄製）。
        self.scan_mask_client = self.create_client(SetBool, "/set_scan_mask",
                                                   callback_group=cb)

        # 地圖點選模式借用 nav2 的規劃器。規劃器（SmacPlannerHybrid + REEDS_SHEPP）
        # 本來就會產生符合最小轉彎半徑、含折返點的阿克曼可行路徑 —— 出問題的是
        # MPPI 控制器，不是規劃器。所以「用 nav2 規劃、用純追蹤執行」。
        self._planner_client = ActionClient(
            self, ComputePathToPose, "compute_path_to_pose", callback_group=cb)
        # ★ 2026-10-24：規劃降級（plan_fallback_radii）用——暫時改 planner_server 的規劃半徑、事後設回
        self._planner_get_params = self.create_client(
            GetParameters, "/planner_server/get_parameters", callback_group=cb)
        self._planner_set_params = self.create_client(
            SetParameters, "/planner_server/set_parameters", callback_group=cb)
        # 兩個規劃請求同時降級時，後一個會把「已經降過的值」當原值設回去——同一時間只准一個降級
        self._plan_fallback_lock = threading.Lock()

        # 規劃前先清一次全域成本地圖的 obstacle 層（2026-08-05）。
        #
        # 8/04 實測：清空前 13 個取樣點中 11 個 = 254（走廊全段不可通行），
        # 清空後只剩 2 個 —— 同一個規劃請求從失敗變成產出 51 點含 2 折返點
        # 的可行路徑。污染源已在 config 修掉（obstacle_layer 改吃 /scan_slam），
        # 這裡是第二道保險：靜態層有完整地圖，obstacle 層在一次任務開始時
        # 沒有任何值得保留的東西，清掉不會遺失資訊。
        self._clear_costmap_client = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap",
            callback_group=cb)

        self._action = ActionServer(
            self, FollowTaughtPath, "follow_taught_path",
            execute_callback=self._execute_follow,
            goal_callback=lambda _: (GoalResponse.REJECT if self._following
                                     else GoalResponse.ACCEPT),
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cb,
        )

        # 錄製取樣。50 Hz 只是查 TF，成本很低；真正決定點密度的是距離門檻。
        self._record_timer = self.create_timer(0.02, self._record_tick, callback_group=cb)
        if not self._recording:
            self._record_timer.cancel()  # 平常不跑，開始錄製時（_recording = True）才 reset

        self.get_logger().info(
            f"教導路徑節點啟動：資料庫 {self._db_file}，已載入 {len(self._paths)} 條路徑"
        )

    # ==================================================================
    # 資料庫
    # ==================================================================
    def _load_db(self) -> None:
        if not os.path.exists(self._db_file):
            return
        try:
            with open(self._db_file, "r", encoding="utf-8") as fp:
                raw = json.load(fp).get("paths", {})
            for pid, entry in raw.items():
                self._paths[pid] = {
                    "meta": entry.get("meta", {}),
                    "points": [PathPoint.from_dict(d) for d in entry.get("points", [])],
                }
        except (OSError, ValueError, KeyError) as exc:
            self.get_logger().error(f"讀取教導路徑資料庫失敗：{exc}")

    def _save_db(self) -> bool:
        try:
            payload = {
                "paths": {
                    pid: {"meta": e["meta"], "points": [pt.as_dict() for pt in e["points"]]}
                    for pid, e in self._paths.items()
                }
            }
            tmp = self._db_file + ".tmp"
            with open(tmp, "w", encoding="utf-8") as fp:
                json.dump(payload, fp, ensure_ascii=False, indent=1)
            # 先寫暫存再 rename：中途斷電不會留下半個 JSON 檔把整個資料庫毀掉
            os.replace(tmp, self._db_file)
            return True
        except OSError as exc:
            self.get_logger().error(f"寫入教導路徑資料庫失敗：{exc}")
            return False

    # ==================================================================
    # 訂閱
    # ==================================================================
    def _cmd_cb(self, msg: Twist) -> None:
        """記住最後一次「有意義」的速度指令方向

        門檻 0.02 m/s：低於這個值是停車或雜訊，維持原方向不要翻轉，
        否則減速到零的那一瞬間會被記成折返點。
        """
        if abs(msg.linear.x) > 0.02:
            self._cmd_dir = 1 if msg.linear.x > 0 else -1
            self._cmd_dir_t = time.monotonic()

    def _drop_self_echo(self, msg: LaserScan) -> None:
        """自身扇區內、近於 self_mask_max_range 的回波改成 inf（理由見 self_mask_sectors_deg 的註解）。

        在回呼裡就地改，所以 _body_margin／_side_clearance／_forward_clearance／_arc_clearance
        與打滑偵測的掃描簽章全部吃到同一份過濾後的資料。
        """
        if not self.self_sectors or self.self_mask_max_range <= 0.0:
            return
        n = len(msg.ranges)
        key = (msg.angle_min, msg.angle_increment, n)
        if key != self._self_idx_key:
            self._self_idx = [
                i for i in range(n)
                if any(lo <= math.degrees(msg.angle_min + i * msg.angle_increment) % 360.0 <= hi
                       for lo, hi in self.self_sectors)
            ]
            self._self_idx_key = key
        lim = self.self_mask_max_range
        ranges = None
        for i in self._self_idx:
            if msg.ranges[i] < lim:              # nan 的比較恆為 False，inf 也不會進來
                if ranges is None:
                    ranges = list(msg.ranges)
                ranges[i] = float("inf")
        if ranges is not None:
            msg.ranges = ranges

    def _scan_cb(self, msg: LaserScan) -> None:
        self._drop_self_echo(msg)
        with self._scan_lock:
            self._scan = msg
            self._scan_time = time.monotonic()
            if self._scan_stale_warned:
                self._scan_stale_warned = False
                self.get_logger().info("✅ 掃描恢復")

    def _get_scan(self) -> Optional[LaserScan]:
        """取當前掃描；**超過 scan_stale_sec 沒更新就當作沒有**。

        所有讀取 self._scan 的地方一律走這支，不要直接讀欄位——
        直接讀等於把「雷達停了」看成「雷達回報一切安全」。

        門檻選 2.0 秒而不是更緊：N10 是 10 Hz，2 秒 = 漏掉 20 幀，
        這是明確的失效而不是抖動。**不能設太緊**，因為回 None 會讓
        幾何檢查回 0.0（當作貼牆）進而硬停 —— 而 log 裡已經有 57 次
        「控制迴圈只跑到 N Hz，CPU 吃緊」，門檻太緊會在 CPU 尖峰時誤停。
        """
        if self.scan_stale_sec <= 0.0:          # 明確停用（除錯用）
            with self._scan_lock:
                return self._scan
        with self._scan_lock:
            scan = self._scan
            age = time.monotonic() - self._scan_time if self._scan_time else None
            stale = age is None or age > self.scan_stale_sec
            if stale and scan is not None and not self._scan_stale_warned:
                self._scan_stale_warned = True
                warn = age
            else:
                warn = None
        if warn is not None:
            self.get_logger().error(
                f"⛔ 掃描已 {warn:.1f} 秒沒更新（門檻 {self.scan_stale_sec:.1f}）——"
                "從現在起所有障礙檢查一律當作『貼牆』（會煞停）。"
                "先查雷達節點與 scan_filter_cc 還在不在")
        return None if stale else scan

    def _scan_signature(self, bins: int = 60) -> Optional[List[float]]:
        """把當前掃描壓成 bins 個數字，用來判斷「車子到底有沒有真的移動」。

        ★ 為什麼需要這個（2026-08-10 實測）★

        既有的兩個卡住判準都建立在**位姿**上（map->base_footprint 的位移、
        沿路徑的弧長推進）。但在走廊裡這條鏈是會說謊的：

            車子右側頂住牆 -> 輪子空轉打滑 -> 里程計謊報「有在前進」
            -> EKF 照收 -> AMCL 想修正，但走廊沿長軸沒有分辨力
            （掃描匹配對縱向位置給不出反對意見）-> AMCL 跟著里程計一路跑掉

        於是位姿一直在變、索引一直在推進，**兩個判準都被同一個謊言騙過去**。
        2026-08-10 大廳->起點 實測：偏離單調長到 282 cm、吻合度掉到 59.9%、
        AMCL 報出地圖邊界外的座標，而脫困**一次都沒被觸發**。

        雷射掃描不經過這條鏈。車子真的移動 10 cm，走廊裡的掃描剖面會明顯改變；
        頂著牆空轉時它幾乎不動。這是打滑偽造不了的證據。

        取每個扇區的**最小值**而不是平均：對單點雜訊穩健，
        而牆面距離正是我們要看的量。
        """
        scan = self._get_scan()
        if scan is None or not scan.ranges:
            return None
        n = len(scan.ranges)
        if n < bins:
            return None
        step = n / float(bins)
        out: List[float] = []
        rmax = scan.range_max
        for i in range(bins):
            lo, hi = int(i * step), max(int(i * step) + 1, int((i + 1) * step))
            best = rmax
            for r in scan.ranges[lo:hi]:
                if r == r and scan.range_min < r < rmax and r < best:
                    best = r
            out.append(best)
        return out

    @staticmethod
    def _sig_diff(a: Optional[List[float]], b: Optional[List[float]]) -> Optional[float]:
        """兩份掃描簽章的**中位數**絕對差（公尺）。任一為 None 就回 None。

        ★ 為什麼是中位數不是平均（2026-08-10 實測）★
        車子完全靜止、連量四次、每次間隔 5 秒：

            平均   0.98 / 0.93 / 5.26 / 5.89 cm     <- 雜訊上限 5.89 cm
            中位數 0.10 / 0.10 / 0.10 / 0.75 cm     <- 雜訊上限 0.75 cm

        平均被少數亂跳的扇區主導（掃到門框邊緣、或某些角度時有時無回波），
        雜訊比我們要偵測的訊號還大——用平均的話門檻根本訂不出來。
        中位數對這種離群值免疫，靜止時穩定在 1 cm 以內。
        """
        if not a or not b or len(a) != len(b):
            return None
        d = sorted(abs(x - y) for x, y in zip(a, b))
        n = len(d)
        return d[n // 2] if n % 2 else (d[n // 2 - 1] + d[n // 2]) / 2.0

    def _map_cb(self, msg: String) -> None:
        self.current_map = msg.data

    def _occ_cb(self, msg: OccupancyGrid) -> None:
        self._occ = msg

    def _say(self, text: str, min_gap_sec: float = 15.0) -> None:
        """講一句話（平板 HMI 會唸出來）。同一段時間內不重複唸。"""
        now = time.monotonic()
        if not text or now - self._last_speech_t < min_gap_sec:
            return
        self._last_speech_t = now
        self.speech_pub.publish(String(data=text))

    def _blocking_points(self, direction: int, curvature: float,
                         upto: float) -> List[Tuple[float, float]]:
        """沿弧線走到 `upto` 公尺為止，會落進車身矩形的掃描點（雷達座標系）。

        跟 `_arc_clearance` 同一套運動學，差別是它找到第一個點就回傳距離，
        這支把「擋路的那些點」整批收集起來 —— 給 `_classify_blocker` 判斷是什麼。
        只在停車等待的那一刻算一次，不在每個控制週期跑（Pi 的 CPU）。
        """
        scan = self._get_scan()
        if scan is None:
            return []
        pts = []
        ang = scan.angle_min
        for r in scan.ranges:
            a = ang
            ang += scan.angle_increment
            if not (scan.range_min <= r <= scan.range_max) or r != r:
                continue
            if r > upto + 1.0:
                continue
            pts.append((r * math.cos(a), r * math.sin(a)))
        if not pts:
            return []
        half_w = self.obs_half_w
        laser_dx = 0.089                 # 與 _arc_clearance 相同（判斷「擋到」的是同一個模型）
        front = 0.40 - laser_dx
        rear = -(0.09 + laser_dx)
        hit = set()
        step = 0.05
        for k in range(1, max(1, int(upto / step)) + 1):
            arc = k * step
            th = curvature * arc
            if abs(curvature) < 1e-6:
                cx, cy = arc * (1.0 if direction >= 0 else -1.0), 0.0
            else:
                R = 1.0 / curvature
                sgn = 1.0 if direction >= 0 else -1.0
                cx = sgn * R * math.sin(arc * curvature)
                cy = sgn * R * (1.0 - math.cos(arc * curvature))
            c, sn = math.cos(-th), math.sin(-th)
            for i, (px, py) in enumerate(pts):
                if i in hit:
                    continue
                # ★ 2026-10-22：先把點換成「車身中線座標」（py + laser_y）再做弧線的相對位移與旋轉，
                #   和 _arc_clearance 完全同一種做法（兩者判斷的是同一個「擋到」模型）；
                #   pts 本身仍是雷射座標，下面 _classify_blocker 還要用它換算到地圖。
                dx, dy = px - cx, (py + self.laser_y) - cy
                bx = dx * c - dy * sn
                by = dx * sn + dy * c
                if rear <= bx <= front and abs(by) <= half_w:
                    hit.add(i)
        return [pts[i] for i in sorted(hit)]

    def _classify_blocker(self, direction: int, curvature: float,
                          clearance: float) -> Tuple[Optional[bool], str]:
        """擋路的是「地圖上沒有的新東西」（人、剛放的箱子）嗎？

        回傳 (True, 說明)  = 新障礙：不要脫困，等它走開或交回上層繞過去
             (False, 說明) = 地圖上本來就有（牆、家具；或定位偏了看起來像）
             (None, 原因)  = 判斷不了 —— 呼叫端照原本的流程走

        ★ 未知格（-1）也算「地圖上有」：沒探索過的地方不能說它是新的。
        ★ 地圖外的點同理。兩者都讓判斷偏向「走原流程」—— 寧可多脫困一次，
          不要對著一面牆傻等。
        """
        if not self.new_obstacle_enabled:
            return None, ""
        occ = self._occ
        if occ is None:
            return None, "沒有靜態地圖"
        pose = self._robot_pose()
        if pose is None:
            return None, "取不到定位"
        pts = self._blocking_points(direction, curvature, max(clearance, 0.0) + 0.15)
        if len(pts) < 3:
            return None, f"擋路的掃描點只有 {len(pts)} 個"
        info = occ.info
        res = info.resolution
        if res <= 0.0:
            return None, "地圖解析度異常"
        ox, oy = info.origin.position.x, info.origin.position.y
        w, h = info.width, info.height
        data = occ.data
        tol = max(1, int(math.ceil(self.new_obstacle_map_tol / res)))
        x0, y0, yaw = pose
        cy_, sy_ = math.cos(yaw), math.sin(yaw)
        new = known = 0
        for lx, ly in pts:
            bx, by = lx + self.laser_x, ly + self.laser_y   # 雷達 -> base_footprint（★ 2026-10-22：y 也要加偏移）
            mx = x0 + bx * cy_ - by * sy_
            my = y0 + bx * sy_ + by * cy_
            ci = int(math.floor((mx - ox) / res))
            ri = int(math.floor((my - oy) / res))
            if not (0 <= ci < w and 0 <= ri < h):
                known += 1
                continue
            on_map = False
            for rr in range(max(0, ri - tol), min(h, ri + tol + 1)):
                base = rr * w
                for cc in range(max(0, ci - tol), min(w, ci + tol + 1)):
                    v = data[base + cc]
                    if v >= 50 or v < 0:
                        on_map = True
                        break
                if on_map:
                    break
            if on_map:
                known += 1
            else:
                new += 1
        total = new + known
        ratio = new / total
        why = f"擋路 {total} 點中 {new} 點落在地圖的空地上（{ratio * 100:.0f}%）"
        return ratio >= self.new_obstacle_min_ratio, why

    def _robot_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            # 剛接上監聽（閒置後第一次要位姿）時最多等 1 秒讓 /tf 進來；之後不會再等
            buf = self._tf.buffer(wait_for=(self.map_frame, self.robot_frame))
            tf = buf.lookup_transform(self.map_frame, self.robot_frame, Time())
        except Exception:
            return None
        t = tf.transform.translation
        return t.x, t.y, yaw_from_quat(tf.transform.rotation)

    # ==================================================================
    # 錄製
    # ==================================================================
    def _record_tick(self) -> None:
        """以固定頻率查位姿，但只有「走了夠遠」才真的記點"""
        if not self._recording:
            return
        pose = self._robot_pose()
        if pose is None:
            return
        x, y, yaw = pose

        with self._rec_lock:
            if not self._rec_points:
                self._rec_points.append(PathPoint(x, y, yaw, 1))
                return

            last = self._rec_points[-1]
            dx, dy = x - last.x, y - last.y
            dist = math.hypot(dx, dy)
            dyaw = abs(norm_angle(yaw - last.yaw))

            if dist < self.record_spacing and dyaw < self.record_angle:
                return
            # 角度觸發也要有最小位移。
            #
            # record_angle_rad 是 0.10 rad = 5.7 度，而 AMCL 的 yaw 抖動本來
            # 就有這個量級。車子幾乎靜止時，光靠抖動就會不斷觸發記點，
            # 錄出「位移 4 公釐、轉 5.9 度」這種點——換算曲率 25 rad/m、
            # 轉彎半徑 4 公分，純追蹤根本追不動（實測門口就是卡在這裡）。
            #
            # 1 公分是「真的有在動」的下限：0.06 m/s 下 0.17 秒的行程，
            # 遠大於 AMCL 的位置雜訊。
            if dist < 0.01:
                return
            if len(self._rec_points) >= self.max_points:
                return

            # ── 定位跳位偵測（2026-08-03 加）──────────────────────
            #
            # 錄製的是 AMCL 位姿，而 AMCL 在走廊裡會跳。實測一條 18 m 的路徑
            # 在第 88 點出現 **3.85 公尺**的瞬移（相鄰點本該只差 5 公分），
            # 等於前後半段落在兩個相差近 4 公尺的座標系裡。重播時純追蹤會
            # 朝著跳位後的點直線開過去——穿越一段從沒走過的空間。
            #
            # 這個 tick 是 50 Hz，車子最快 0.25 m/s，兩次之間最多走 5 mm；
            # 就算漏跑幾拍也不該超過 0.3 m。超過就是定位跳了，不是車子動了。
            #
            # 同理，轉角也有物理上限：最小轉彎半徑 0.80 m 之下，
            # 走 dist 公尺最多轉 dist/0.80 弧度。超過就是位姿跳動。
            #
            # 丟掉這種點而不是照收：路徑寧可少幾個點（純追蹤本來就會內插），
            # 也不能有斷點。同時記下來，存檔時一併回報。
            # ★ 跳位必須「中止錄製」而不是「丟棄這一點」★
            #
            # 第一版寫成丟棄，測試才發現那是錯的：跳位之後車子的真實位姿
            # 距離「最後保留的點」永遠是 3.85 m，於是後續每一點都被拒收 ——
            # 錄製在跳位當下實質死掉，而操作者毫無所覺，繼續開完 18 公尺
            # 才發現只錄到 5 公尺。默默失敗比大聲失敗糟得多。
            #
            # 而且定位一旦跳過，跳位前後的點就落在兩個不同的座標系裡，
            # 這條路徑本質上已經廢了，補救沒有意義。直接中止、講清楚原因、
            # 請操作者重錄，才是對的。
            if dist > self.jump_dist_limit:
                self._rec_jumps += 1
                self._rec_abort_reason = (
                    f"定位跳位 {dist:.2f} m（相鄰取樣點正常只差 {self.record_spacing:.2f} m）。"
                    f"跳位前後的點在不同座標系，路徑已無法使用"
                )
                self._recording = False
                self.get_logger().error(f"錄製中止：{self._rec_abort_reason}")
                return
            # ── 轉角檢查已移除（2026-08-03 實機驗證後） ──────────
            #
            # 原本這裡拒收「轉角超過 dist/min_radius」的點，理由是物理上
            # 做不到。**那個檢查在實機上是災難性的**，實測一趟錄製拒收
            # 570 次後中止：
            #
            #   1. 連鎖拒收。點被拒收後「最後保留的點」不動，車子繼續走，
            #      距離累積 0.05 -> 0.10 -> ... -> 0.30，最後觸發距離上限
            #      而中止。那個「0.30 m 跳位」根本不是真的跳位。
            #      這正是我在跳位那條識破的連鎖模式，卻在這裡重犯，
            #      還在註解裡寫「不會連鎖拒收」。
            #
            #   2. 門檻在 5 cm 的粒度上無法執行：上限只有 3.6 度 + 3 度容忍，
            #      而 **AMCL 的 yaw 抖動本身就有好幾度**，正常行駛也會違反。
            #
            # 小幅 yaw 雜訊不會破壞路徑，純追蹤會平滑掉它。真正會毀掉路徑的
            # 是「位置整個跳掉」，由上面的距離檢查負責且是中止而非丟棄。
            # 一道防線就夠，兩道會互相干擾。

            # 行進方向：直接取自速度指令（見 _cmd_cb），不從位置反推。
            #
            # 演進過程（兩次都錯，記下來免得再犯）：
            #   v1  投影量 > 0.01 m -> 轉彎時側向位移大、投影趨近零，
            #       AMCL 抖動就翻轉正負號，18 m 錄出 29 個假折返點。
            #   v2  改看夾角（cos > 0.5 / < -0.5）-> 直線段沒問題，
            #       但門口慢速來回修正時位置抖動與真實位移同量級，
            #       夾角落進模糊帶而沿用舊值，**整段 K-turn 被記成單向**。
            #       重播時純追蹤要追一條 25 rad/m 的弧線（半徑 4 cm），
            #       車子打滿舵也走不出去。
            #   v3  用 cmd_vel 的正負號。使用者按前進鍵就是正、後退就是負，
            #       確定、無雜訊、而且本來就有。
            #
            # 教訓：能直接量到的量，不要從別的量反推。
            direction = self._cmd_dir
            self._rec_points.append(PathPoint(x, y, yaw, direction))

    def _smooth_path(self, pts, window=2):
        """【已停用，實測無效】對 x,y 做移動平均

        2026-08-03 實測結果：超限點數 35->15 有改善，但**最大曲率
        37.50 -> 158.00 反而變成 4 倍**，路徑長度縮了 36 公分（切彎）。
        原因是移動平均會把「車子幾乎沒動」那幾段的點擠得更近，
        外接圓公式 4A/(d1*d2*d3) 的分母趨近零，曲率就爆掉。

        真正該做的是在**錄製時**就不要記那些點（已用 dist < 0.01 擋掉一部分），
        或改用保長度的平滑（例如樣條擬合），不是事後做移動平均。

        原始說明：

        相鄰取樣點只隔 5 公分，而 AMCL 的位置雜訊約 1 公分。三點外接圓
        算出來的曲率是 8*jitter/spacing^2 = 8*0.01/0.0025 ≈ 32 rad/m ——
        看起來像半徑 3 公分的急彎，實際上只是抖動。實測一條 7.45 m 的路徑
        有 35/139 個點的幾何曲率超過物理極限 1.25 rad/m。

        純追蹤的前視距離是 0.30~0.80 m（往前 6~16 個點），本身就會平滑掉
        大部分雜訊，所以未濾波也能跑（實測循跡誤差 3.4 cm）。但濾掉之後
        曲率更接近真實、前視點的選擇也更穩定。

        **只平滑 x,y，不動 yaw 與 direction**：
          - yaw 純追蹤根本不用（轉向是從前視點的位置算的）
          - direction 是折返點的依據，平滑會把它糊掉

        端點不動，避免起終點位置被拉偏。
        """
        if len(pts) < 2 * window + 1:
            return pts
        out = list(pts)
        for i in range(window, len(pts) - window):
            xs = sum(pts[j].x for j in range(i - window, i + window + 1))
            ys = sum(pts[j].y for j in range(i - window, i + window + 1))
            k = 2 * window + 1
            out[i] = PathPoint(xs / k, ys / k, pts[i].yaw, pts[i].direction)
        return out

    def _check_feasibility(self, pts: List[PathPoint], geometric: bool = False) -> Tuple[bool, str, list]:
        """檢查路徑上每一小截所需的轉彎半徑，抓出車子做不到的地方。

        回傳 `(可行, 一句話摘要, 最糟的幾段)`。

        ★ 2026-10-24：geometric=True（規劃路徑用）改用 xy 幾何算，不用點上存的 yaw——
          Smac 在終點與折返點的 yaw 會跳，10/21 每條規劃路徑都被報「有 9~21 處車子做不到」，
          其中「需要半徑 0.387 m」那種其實是 yaw 欄位的假象（見 _geometric_tight_spots）。
          錄製的教導路徑照舊用 yaw（點距 5 cm，xy 被 AMCL 抖動主導）。

        === 為什麼需要（2026-08-06 實測）===

        教導路徑 `path_2702ea459c8b` 索引 44~49：長 0.2664 m、轉 22.19 度
        -> 需要半徑 **0.688 m**，而車子的極限是 0.80、韌體硬限 0.75。

        **人工遙控時前輪可以刮地，硬轉過比極限更緊的彎；控制器照
        `min_turning_radius` 箝制，不會這樣做。** 所以示範裡有一個它
        無法重現的動作 —— 重播到那裡必定卡住，脫困再多次也沒用
        （那天七段脫困全滅、最後人工救車）。

        對照同一個轉角的規劃路徑：`R = 0.79872 m`。
        `SmacPlannerHybrid` 的 `minimum_turning_radius` 是**建構性保證**，
        不會產生這種段落 —— 這也是「用 nav2 規劃、用純追蹤執行」
        比「重播遙控結果」可靠的原因之一。

        === 為什麼用滑動視窗 ===

        **不逐點檢查**：教導路徑點距 5 cm，單點對的朝向差被 AMCL 的
        yaw 抖動主導，會把雜訊誤判成緊彎。
        **也不整段檢查**：整段的平均半徑可能完全正常，而壞的是其中
        一小截 —— 8/06 那個壞段只有 0.27 m，它所在的方向段超過 2 m。
        取一個約 0.15 m 的視窗滑過去，既平滑掉雜訊又抓得到局部。

        折返點兩側不跨段檢查：車子在那裡會停下來換向，兩側的朝向差
        不代表任何一次連續轉彎。
        """
        # ★ 門檻由「控制器實際做得到的半徑」推導，不是寫死（2026-08-10）★
        #
        # 舊版寫死 0.76（＝當時的 min_turning_radius 0.80 × 0.95）。今天規劃器
        # 改成 0.76 之後，那個常數就同時是「規劃器的目標值」和「檢查門檻」——
        # 規劃器貼著 0.76 規劃、離散化後落在 0.7585，**每一條規劃路徑都會誤報**。
        #
        # 改成跟著控制器的能力走，兩者永遠同步，不會再各自漂走：
        #     門檻 = 該方向的最小半徑 × 0.95
        # 那 5% 是留給離散化的：SmacPlannerHybrid 的運動基元是 11.25 度一格，
        # 實測輸出落在標稱值的 0.998 倍；再加上 AMCL 的 yaw 抖動，5% 才夠。
        margin = 0.95
        min_r_right = self.min_radius_right * margin
        min_r_left = self.min_radius_left * margin
        # 相容：舊參數若被明確設過（非預設 0.76），仍以它為準覆寫兩邊
        _explicit = float(self.get_parameter("feasibility_min_radius").value)
        if abs(_explicit - 0.76) > 1e-6:
            min_r_right = min_r_left = _explicit
        min_r = min_r_right      # 預設值；下面每段會依轉向覆寫
        win = float(self.get_parameter("feasibility_window_m").value)
        if len(pts) < 3:
            return True, "點數太少，略過檢查", []

        segs = []
        start = 0
        for i in range(1, len(pts)):
            if pts[i].direction != pts[i - 1].direction:
                segs.append((start, i))
                start = i
        segs.append((start, len(pts)))

        bad = []
        worst_r = float("inf")
        if geometric:
            bad, worst_r = self._geometric_tight_spots(pts, min_r_left, min_r_right)
            segs = []           # 下面的 yaw 視窗迴圈不跑
        for a, b in segs:
            for i in range(a, b - 1):
                arc = 0.0
                j = i + 1
                while j < b and arc < win:
                    arc += math.hypot(pts[j].x - pts[j - 1].x, pts[j].y - pts[j - 1].y)
                    j += 1
                if arc < win * 0.5:
                    break        # 這一段剩下的長度湊不出視窗了，換下一段
                # ★ 帶號：正 = 往左轉，負 = 往右轉（2026-08-10）★
                # 舊版取 abs() 把方向資訊丟掉了，於是只能用單一門檻。
                # 但這台車左右能力差 26%（左 0.944 / 右 0.751），
                # 一個門檻必然在一邊太鬆、另一邊太緊。
                dyaw_signed = norm_angle(pts[j - 1].yaw - pts[i].yaw)
                dyaw = abs(dyaw_signed)
                if dyaw < math.radians(1.0):
                    continue     # 幾乎直行，需要的半徑趨近無限大
                r = arc / dyaw
                worst_r = min(worst_r, r)
                # 該轉向做不做得到，用該轉向的門檻判
                # ★ 實際打哪邊 = sign(轉向 x 行進方向)（見 _clamp_curv 的推導）
                _left = (dyaw_signed > 0) if pts[i].direction >= 0 else (dyaw_signed < 0)
                min_r = min_r_left if _left else min_r_right
                if r < min_r:
                    bad.append({
                        "from": i,
                        "to": j - 1,
                        "arc_m": round(arc, 4),
                        "dyaw_deg": round(math.degrees(dyaw), 2),
                        "radius_m": round(r, 4),
                        # 哪一邊轉不過去——左右門檻不同，沒有這欄看不出原因
                        #
                        # ★ 2026-08-14 修：原本是 `dyaw_signed > 0`，
                        #   **沒有跟著上面的 `_left` 一起做倒車翻轉**，
                        #   於是門檻判對了、印出來的方向卻是錯的。實際 log：
                        #     「索引 0~1，0.155 m 內往右轉 11.2 度 → 需要半徑
                        #       0.790 m（門檻 左0.90／右0.76）」
                        #   讀的人會算「0.790 > 0.76，為什麼判不可行？」——
                        #   因為那是**倒車段**，用的是左門檻 0.90，0.790 < 0.90 才被抓。
                        #   顯示與門檻用同一個 `_left`，這個矛盾就不會再出現。
                        #   （純顯示修正，不影響任何控制行為與判定結果。）
                        "turn": "左" if _left else "右",
                        "limit_m": round(min_r, 4),
                    })

        thr_txt = (f"門檻 左{min_r_left:.2f}／右{min_r_right:.2f}"
                   if abs(min_r_left - min_r_right) > 1e-6 else f"門檻 {min_r_right:.2f}")
        if not bad:
            note = (f"可行性檢查通過：最緊處需要半徑 {worst_r:.3f} m（{thr_txt}）"
                    if worst_r < float("inf") else "可行性檢查通過：全程近似直線")
            return True, note, []

        bad.sort(key=lambda d: d["radius_m"])
        w = bad[0]
        side = w.get("turn", "?")
        note = (f"★ 有 {len(bad)} 處車子做不到：最緊的在索引 {w['from']}~{w['to']}，"
                f"{w['arc_m']:.3f} m 內往{side}轉 {w['dyaw_deg']:.1f} 度 → 需要半徑 "
                f"{w['radius_m']:.3f} m（{thr_txt}）"
                f"。控制器箝制：左 {self.min_radius_left:.2f}／右 "
                f"{self.min_radius_right:.2f} m，韌體硬限 0.75 m")
        return False, note, bad[:5]

    def _merge_short_segments(self, pts, min_seg_m=None):
        """把長度不足的方向段併進前一段，消掉假折返點。

        方向現在讀 cmd_vel 的正負號（比舊的位移投影可靠得多），但操作者
        減速、微調時仍可能產生一兩點的極短方向段。真正的折返一定要停車、
        打方向、再走一段，所以「太短的方向段」多半是雜訊。

        預設門檻 0.35 m 的來由：這台車最小轉彎半徑 0.80 m，做一次有意義的
        折返修正至少要走過該圓弧的一小段（0.8 x 0.4 rad 約 0.32 m）。
        取 0.35 m 略高於它，寧可漏掉極短的真折返，也不要留下假的——
        假折返會讓重播時無謂地停車換向。

        ★ 但這個取捨在**窄轉角錄製三點轉向**時會反過來：那裡人做的每一次
        前進／後退本來就短（走廊淨寬 0.967 m），0.35 m 會把真正要保留的
        修正動作整段吃掉。所以門檻已參數化為 `merge_min_segment_m`，
        錄三點轉向前先降到 0.12~0.15。
        """
        if min_seg_m is None:
            # 現讀，不用 __init__ 的快取——否則 `ros2 param set` 無效（見宣告處）。
            min_seg_m = float(self.get_parameter("merge_min_segment_m").value)
        if len(pts) < 3:
            return pts, 0
        # 切成同方向的段
        segs = []
        start = 0
        for i in range(1, len(pts)):
            if pts[i].direction != pts[i - 1].direction:
                segs.append((start, i))
                start = i
        segs.append((start, len(pts)))

        def seg_len(a, b):
            return sum(math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y)
                       for i in range(a + 1, b))

        merged = 0
        for idx, (a, b) in enumerate(segs):
            if idx == 0:
                # 第一段沒有「前一段」可併，但它同樣可能是假的：_cmd_dir 的初值
                # 是 +1，所以「收到第一則 cmd_vel 之前」錄下的點一律被標成前進。
                # 倒車起步的路徑因此必定在索引 0 多出一個極短的前進段。
                # 實測（2026-08-04「大廳到起點」）：長度 0.00 m 的前進段，
                # 讓折返點從 2 個變成 3 個，重播時開頭會多一次無謂的停車換向。
                # 太短的第一段改採**下一段**的方向。
                if len(segs) > 1 and seg_len(a, b) < min_seg_m:
                    next_dir = pts[segs[1][0]].direction
                    for i in range(a, b):
                        pts[i] = PathPoint(pts[i].x, pts[i].y, pts[i].yaw, next_dir)
                    merged += 1
                continue
            if seg_len(a, b) < min_seg_m:
                prev_dir = pts[segs[idx - 1][0]].direction
                for i in range(a, b):
                    pts[i] = PathPoint(pts[i].x, pts[i].y, pts[i].yaw, prev_dir)
                merged += 1
        return pts, merged

    def _record_cb(self, req, resp):
        if req.action == RecordPath.Request.START:
            if self._following:
                resp.success = False
                resp.message = "重播進行中，不能同時錄製"
                return resp
            # ★ 錄製 = 操作者跟在車後遙控 -> 打開車尾遮蔽，
            #   否則那個人會被建進地圖／干擾 AMCL（2026-07-31 實測 map->odom 一步跳 22 m）。
            self._set_scan_mask(True)
            if self._robot_pose() is None:
                resp.success = False
                resp.message = f"取不到 {self.map_frame} -> {self.robot_frame} 的 TF，請先確認定位已就緒"
                return resp
            with self._rec_lock:
                self._rec_points = []
            self._rec_jumps = 0
            self._rec_abort_reason = ""
            self._recording = True
            self.get_logger().info("開始錄製教導路徑")
            resp.success = True
            resp.message = "開始錄製，請把車開一遍，完成後按結束"
            return resp

        if req.action == RecordPath.Request.CANCEL:
            self._recording = False
            with self._rec_lock:
                n = len(self._rec_points)
                self._rec_points = []
            resp.success = True
            resp.message = f"已取消錄製（丟棄 {n} 個點）"
            return resp

        if req.action != RecordPath.Request.STOP:
            resp.success = False
            resp.message = f"未知的動作代碼 {req.action}"
            return resp

        # ── STOP：存檔 ──
        if not self._recording:
            resp.success = False
            resp.message = (f"錄製已於中途中止：{self._rec_abort_reason}。請重新錄製"
                            if self._rec_abort_reason else "目前沒有在錄製")
            # 報過就清掉。否則之後任何一次「沒在錄製卻按了停止」都會重播
            # 這段舊訊息，操作者會以為剛剛那次也跳位了。
            self._rec_abort_reason = ""
            return resp
        self._recording = False
        with self._rec_lock:
            pts = list(self._rec_points)
            self._rec_points = []

        if len(pts) < 2:
            resp.success = False
            resp.message = f"只錄到 {len(pts)} 個點，路徑太短未存檔"
            return resp

        pts, merged = self._merge_short_segments(pts)
        if merged:
            self.get_logger().info(
                f"存檔前合併掉 {merged} 個短於 "
                f"{float(self.get_parameter('merge_min_segment_m').value):.2f} m "
                f"的方向段（視為假折返點）")

        # 存檔時就檢查可行性，不要等到重播才發現（2026-08-06）。
        # 教導路徑最容易出現車子做不到的段落 —— 人遙控時前輪可以刮地。
        # 這裡**只警告不阻擋**：路徑仍然存檔，因為你可能就是要留著看，
        # 或只想跑前面 90%。真正的攔截在重播開始時（見 _execute_follow）。
        feasible, feas_note, _ = self._check_feasibility(pts)
        if feasible:
            self.get_logger().info(feas_note)
        else:
            self.get_logger().warn(f"⚠ 這條路徑{feas_note}")
            self.get_logger().warn(
                "   重播到那一段會卡住。建議在該處分成兩次轉，或改用 "
                "/plan_taught_path 讓規劃器產生路徑（它對最小轉彎半徑是建構性保證）")

        name = (req.name or "").strip() or f"path_{len(self._paths) + 1}"
        pid = "path_" + uuid.uuid4().hex[:12]
        length = self._path_length(pts)
        cusps = self._count_cusps(pts)
        meta = {
            "name": name,
            "map_id": self.current_map,
            "source": "teach",
            "created_at": self._now_iso(),
            "length_m": length,
            "num_cusps": cusps,
        }
        with self._db_lock:
            self._paths[pid] = {"meta": meta, "points": pts}
            ok = self._save_db()
        if not ok:
            with self._db_lock:
                self._paths.pop(pid, None)
            resp.success = False
            resp.message = "寫入資料庫失敗"
            return resp

        self.get_logger().info(
            f"教導路徑已存檔「{name}」：{len(pts)} 點、{length:.2f} m、{cusps} 個折返點"
        )
        resp.success = True
        # （舊版這裡會附上「錄製中丟棄 N 個跳位點」。跳位改成**中止錄製**
        #   之後，能執行到這一行就代表全程沒跳過位，那段訊息恆為空字串，
        #   留著只會讓人以為還有「丟棄但繼續」的路徑。已移除。）
        resp.message = (f"已存檔「{name}」：{len(pts)} 點、{length:.2f} 公尺、"
                        f"{cusps} 個折返點")
        resp.path_id = pid
        resp.num_points = len(pts)
        resp.length_m = length
        return resp

    @staticmethod
    def _path_length(pts: List[PathPoint]) -> float:
        return sum(math.hypot(pts[i + 1].x - pts[i].x, pts[i + 1].y - pts[i].y)
                   for i in range(len(pts) - 1))

    @staticmethod
    def _count_cusps(pts: List[PathPoint]) -> int:
        return sum(1 for i in range(1, len(pts)) if pts[i].direction != pts[i - 1].direction)

    @staticmethod
    def _now_iso() -> str:
        return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime())

    # ==================================================================
    # 列表 / 刪除
    # ==================================================================
    def _list_cb(self, req, resp):
        with self._db_lock:
            items = list(self._paths.items())
        out = []
        for pid, entry in items:
            meta = entry["meta"]
            if req.current_map_only and self.current_map and meta.get("map_id") != self.current_map:
                continue
            info = TaughtPathInfo()
            info.path_id = pid
            info.name = meta.get("name", "")
            info.map_id = meta.get("map_id", "")
            info.num_points = len(entry["points"])
            info.length_m = float(meta.get("length_m", 0.0))
            info.num_cusps = int(meta.get("num_cusps", 0))
            info.source = meta.get("source", "teach")
            info.created_at = meta.get("created_at", "")
            out.append(info)
        out.sort(key=lambda i: i.created_at)
        resp.success = True
        resp.paths = out
        resp.message = f"共 {len(out)} 條路徑"
        return resp

    def _delete_cb(self, req, resp):
        if self._following and req.path_id == self._active_path_id:
            resp.success = False
            resp.message = "這條路徑正在重播中，不能刪除"
            return resp
        with self._db_lock:
            if req.path_id not in self._paths:
                resp.success = False
                resp.message = f"找不到路徑 {req.path_id}"
                return resp
            name = self._paths[req.path_id]["meta"].get("name", req.path_id)
            removed = self._paths.pop(req.path_id)
            if not self._save_db():
                self._paths[req.path_id] = removed      # 寫檔失敗就還原
                resp.success = False
                resp.message = "寫入資料庫失敗，未刪除"
                return resp
        resp.success = True
        resp.message = f"已刪除路徑「{name}」"
        return resp

    # ==================================================================
    # 障礙偵測
    # ==================================================================
    def _forward_clearance(self, direction: int, lateral_offset: float = 0.0) -> float:
        """車子沿目前朝向前進（或後退）時，多遠會撞到東西

        把雷射點轉到車體座標系，只看寬度在 ±(半車寬) 內、位於行進方向那一側
        的點，回傳最近的縱向距離。lateral_offset 是「假設車子往側邊平移這麼多」
        時的結果，用來評估繞開可不可行。

        回傳 inf 代表這個方向淨空。
        """
        scan = self._get_scan()
        if scan is None:
            # 沒有雷達資料時回 0 而不是 inf：寧可誤停也不要盲衝
            return 0.0

        best = float("inf")
        ang = scan.angle_min
        inc = scan.angle_increment
        half_w = self.obs_half_w
        for r in scan.ranges:
            a = ang
            ang += inc
            if not (scan.range_min <= r <= scan.range_max) or r != r:  # 含 NaN
                continue
            # 車體座標：x 向前、y 向左（雷達與 base_footprint 同向，只差高度）
            x = r * math.cos(a)
            y = r * math.sin(a) - lateral_offset + self.laser_y   # ★ 2026-10-22：換成車身中線座標
            if abs(y) > half_w:
                continue
            longitudinal = x if direction >= 0 else -x
            if longitudinal <= 0.0:
                continue                      # 在身後，不管
            if longitudinal < best:
                best = longitudinal
        return best

    def _set_scan_mask(self, enabled: bool) -> None:
        """開關車尾遮蔽。★ 失敗只警告不中斷 —— 遮蔽開著也只是視野小一點，
        不值得為它讓一趟導航失敗。"""
        if not self.scan_mask_client.service_is_ready():
            self.get_logger().warning(
                "/set_scan_mask 服務不在，車尾遮蔽維持原狀"
                "（自主運行時車後會有 80 度盲區，請確認 scan_filter_cc 有起來）")
            return
        try:
            req = SetBool.Request()
            req.data = enabled
            self.scan_mask_client.call_async(req)
            self.get_logger().info(
                f"車尾遮蔽 -> {'開（錄製／建圖）' if enabled else '關（自主運行，全 360 度）'}")
        except Exception as exc:
            self.get_logger().warning(f"切換車尾遮蔽失敗: {exc}")

    def _arc_clearance_robust(self, direction: int, curv_cmd: float,
                              curv_meas, max_dist: float,
                              lateral_offset: float = 0.0) -> float:
        """對「車子可能實際走出來」的一組曲率取**最保守**的淨空。

        ★★ 為什麼不能只用指令曲率 ★★

        `_arc_clearance` 的運動學是對的，但它是**理想模型**，隱含兩個假設，
        而本專案已經實測到兩個都不成立：

          1. **舵角瞬間到位** —— 實際上舵機有響應延遲。折返點打滿舵的瞬間
             車子已經開始動，但舵還沒到位，那一段實際走的接近**上一個曲率**
             （常常是直線）。
          2. **實際曲率 = 指令曲率** —— 實測是**欠轉**：
             `minimum_turning_radius` 設 0.80 時「指令看起來對、車子卻一路往右漂」，
             因為舵機根本轉不到那麼多（左極限 0.944 / 右極限 0.751）。

        ★ 兩種偏差**方向一致**：都讓車子比預測**更直**，也就是更貼外側的牆。
          所以取「指令 / 實測 / 直線」三者的最小淨空，剛好涵蓋這個誤差方向。

        ★ 只在真的在轉彎時才做（|κ| > 0.1，約 R < 10 m）。
          直線行駛時三個候選都一樣，白算三次會吃掉 Pi 的 CPU
          （這段每個控制週期都跑，而 ASR 的 RTF 餘裕只有 24%）。
        """
        base = self._arc_clearance(direction, curv_cmd, max_dist=max_dist,
                                   lateral_offset=lateral_offset)
        if abs(curv_cmd) <= 0.1:
            return base
        worst = base
        cands = [0.0]                       # 舵機還沒到位 = 直線
        if curv_meas is not None and abs(curv_meas - curv_cmd) > 0.05:
            cands.append(curv_meas)         # 車子實際在做的
        for c in cands:
            d = self._arc_clearance(direction, c, max_dist=max_dist,
                                    lateral_offset=lateral_offset)
            if d < worst:
                worst = d
        return worst

    def _body_margin(self, direction: int) -> Tuple[float, float]:
        """車身矩形到最近障礙的**真實距離**，回傳 (行進方向側, 全方位最小)。

        ★★ 為什麼要有這個，而 `_arc_clearance` 不夠 ★★

        `_arc_clearance` 是**預測**：假設車子會照 `preview_curv` 那條弧線走。
        預測有三個會失準的地方 —— 曲率是純追蹤算的（倒車時參考點還換過）、
        舵機有響應延遲、車子可能正被推動。預測一失準，
        掃過的區域就跟實際不同，於是**明明在刮牆卻回報還有空間**。

        這個方法完全不預測，只問「**現在**車身外緣離最近的障礙多遠」。

        ★★ 用「點到矩形距離」而不是「縱向帶」的理由（使用者指出的）：
        阿克曼打方向時**車頭會外甩** —— 前保險桿在 base_footprint 前方 0.40 m，
        轉彎時它掃過的半徑比車身中心大，會先碰到**側牆**。
        只量縱向（正前／正後）的檢查對這種刮擦完全看不見。
        點到矩形距離把前、後、左、右四個方向一次涵蓋。

        回傳兩個值：
          - `dir_margin`：行進方向那一側的餘裕（負 = 已經進到車身裡）
          - `any_margin`：**任何方向**的最小餘裕，用來抓轉彎外甩的側向刮擦
        """
        scan = self._get_scan()
        if scan is None:
            return 0.0, 0.0                 # 沒資料當作貼牆，寧可保守
        # 車身矩形（雷達座標系；雷達在 base_footprint 前方 laser_x）
        front = 0.40 - self.laser_x
        rear = -(0.09 + self.laser_x)
        half_w = 0.185
        dir_best = float("inf")
        any_best = float("inf")
        ang = scan.angle_min
        for r in scan.ranges:
            a = ang
            ang += scan.angle_increment
            if not (scan.range_min <= r <= scan.range_max) or r != r:
                continue
            if r > 2.0:
                continue                    # 遠處的牆現在刮不到
            x = r * math.cos(a)
            # ★ 2026-10-22：y 換成「車身中線座標」（雷射偏左 laser_y → 點的 y 要加 laser_y）。
            #   雷射偏左時，右側的牆比雷射看起來的更靠近車身、左側更遠；舊寫法等於假設 laser_y = 0。
            y = r * math.sin(a) + self.laser_y
            # 點到矩形的距離：各軸超出量的歐氏長度，都在裡面就是 0（已侵入）
            ox = max(rear - x, x - front, 0.0)
            oy = max(abs(y) - half_w, 0.0)
            d = math.hypot(ox, oy)
            if d < any_best:
                any_best = d
            # 行進方向那一側：只看落在車身寬度內、且在行進方向前方的點
            if abs(y) <= half_w:
                # ★★ 2026-08-20：補上「在身後就不管」的守衛 ★★
                #
                # 上面那行註解一直寫著「且在行進方向前方」，但**程式碼裡沒有
                # 這個檢查**（`_forward_clearance` 有：`if longitudinal <= 0.0:
                # continue  # 在身後，不管`，這裡漏了）。
                #
                # 少了它，行進方向**反側**的點也會進來取 min，而那些點的 dv
                # 必為負、絕對值還很大：
                #   前進中車後 0.8 m 有牆 -> dv = -0.8 - 0.311 = -1.11
                #   -> dir_margin = -1.11 -> 每個控制週期都硬停
                # 倒車段更慘：正前方所有點都變成負的，0.99 m 走廊裡
                # 前方兩公尺內必有牆，等於整段倒車從第一個週期起全程硬停。
                # 14 個折返點每一個折返後車子都剛從牆邊退出來，牆就在身後 0.3~1 m。
                #
                # ★ log 印出**負的公分數**就是這條 bug 的指紋。
                longitudinal = x if direction >= 0 else -x
                if longitudinal > 0.0:
                    dv = (x - front) if direction >= 0 else (rear - x)
                    if dv < dir_best:
                        dir_best = dv
        return dir_best, any_best

    def _side_clearance(self) -> Tuple[float, float]:
        """車身**兩側**的橫向空隙 (左,右)，單位公尺。沒看到牆就回 inf。

        跟 `_forward_clearance` 不同：那個量的是「某條縱向帶裡最近的前方障礙」，
        這裡量的是「車身旁邊還剩多少」。走廊裡要保持餘裕靠的是後者。

        只取與車身縱向重疊的掃描點（前後各放寬 5 cm），因為遠處的牆
        不影響現在會不會刮到。
        """
        scan = self._get_scan()
        if scan is None:
            return 0.0, 0.0                     # 沒資料時當作貼牆，寧可保守
        front, rear, half_w = 0.40, -0.09, 0.185    # 車身矩形（base_footprint 在後輪軸心）
        left = right = float("inf")
        ang = scan.angle_min
        for r in scan.ranges:
            a = ang
            ang += scan.angle_increment
            if not (scan.range_min <= r <= scan.range_max) or r != r:
                continue
            if r > 3.0:
                continue
            x = self.laser_x + r * math.cos(a)
            y = r * math.sin(a) + self.laser_y      # ★ 2026-10-22：車身中線座標
            if not (rear - 0.05 <= x <= front + 0.05):
                continue
            if y > 0:
                left = min(left, y - half_w)
            else:
                right = min(right, -y - half_w)
        return left, right

    def _end_gaps(self) -> Tuple[float, float]:
        """車頭、車尾到最近障礙的距離 (前, 後)，單位公尺。沒看到就回 inf。

        跟 `_side_clearance` 互補（2026-10-01 加）：那支只收與車身縱向重疊的點（左右），
        這支只收**車頭之前／車尾之後**、橫向在車寬 +10 cm 以內的點，
        用點到矩形的距離 —— 斜前方、斜後方的角落也算進來。
        """
        scan = self._get_scan()
        if scan is None:
            return 0.0, 0.0                     # 沒資料時當作貼牆，寧可保守
        front, rear, half_w = 0.40, -0.09, 0.185    # 車身矩形（base_footprint 在後輪軸心）
        f_gap = r_gap = float("inf")
        ang = scan.angle_min
        for r in scan.ranges:
            a = ang
            ang += scan.angle_increment
            if not (scan.range_min <= r <= scan.range_max) or r != r:
                continue
            if r > 2.0:
                continue
            x = self.laser_x + r * math.cos(a)
            y = r * math.sin(a) + self.laser_y      # ★ 2026-10-22：車身中線座標
            oy = max(abs(y) - half_w, 0.0)
            if oy > 0.10:
                continue                        # 側面的點交給 _side_clearance
            if x > front:
                f_gap = min(f_gap, math.hypot(x - front, oy))
            elif x < rear:
                r_gap = min(r_gap, math.hypot(rear - x, oy))
        return f_gap, r_gap

    def _arc_clearance(self, direction: int, curvature: float, max_dist: float = 1.2,
                       lateral_offset: float = 0.0) -> float:
        """沿著「打舵之後實際會走的弧線」檢查淨空，而不是正前方的直帶。

        `_forward_clearance` 檢查的是以車頭為軸的矩形帶。脫困時車子打滿舵、
        走的是半徑 0.80 m 的弧，兩者差很多：**左前方明明有空間，
        直帶檢查卻只看正前方，於是判定「淨空不足」而放棄**（2026-08-03 實測）。

        做法：沿弧線每 5 cm 取一個車體中心位置，檢查該位置的車身矩形
        有沒有掃描點落在裡面。回傳第一次碰到障礙的弧長；全程淨空回傳 max_dist。

        這比直帶保守得多也精確得多——它問的是「車子照這個方向盤角度開，
        會不會撞到」，正是真正要回答的問題。
        """
        scan = self._get_scan()
        if scan is None:
            return 0.0
        pts = []
        ang = scan.angle_min
        for r in scan.ranges:
            a = ang
            ang += scan.angle_increment
            if not (scan.range_min <= r <= scan.range_max) or r != r:
                continue
            if r > max_dist + 1.0:
                continue
            # lateral_offset 正 = 假設車子往左平移（與 _forward_clearance、
            # _do_escape 同一個慣例）。把掃描點反向平移即等效。
            # ★ 2026-10-22：再加 laser_y，換成車身中線座標（下面的車身矩形是以中線為軸）
            pts.append((r * math.cos(a), r * math.sin(a) - lateral_offset + self.laser_y))
        if not pts:
            return max_dist

        half_w = self.obs_half_w
        # 車身縱向範圍（相對 base_footprint，雷達在其前方 0.089 m）
        laser_dx = 0.089
        front = 0.40 - laser_dx      # 車頭在雷達前方
        rear = -(0.09 + laser_dx)    # 車尾在雷達後方

        step = 0.05
        n = int(max_dist / step)
        for k in range(1, n + 1):
            arc = k * step
            # 沿弧線走 arc 之後，車體在雷達座標系的位姿
            #
            # ★ 2026-08-03 修正：倒車的符號原本是錯的（未實機驗證，見下）。
            #
            # 本節點所有發布端都是 ω = |v|·curvature：
            #   _do_escape 的 self._publish_cmd(v, abs(v) * curv)
            #   純追蹤的  w = abs(v) * curvature
            # 也就是**不論前進或後退，車頭都往同一邊轉**——阿克曼倒車時
            # 方向盤要打反邊，韌體的 Vz_to_Akm_Angle 會自己從 R = Vx/Vz
            # 算出該打哪邊（見 廠商原始碼分析_阿克曼控制鏈.md）。
            #
            # 所以正確的運動學是：
            #     朝向變化  dθ = +curvature · arc    與 direction 無關
            #     位移方向  才隨 direction 翻號
            #
            # 原本寫成 th = curvature·arc·(±1)、s_ = ±arc，那是
            # 「ω = v·curvature（隨方向翻號）」的有號弧長公式，與發布端不符。
            # 後果：倒車時檢查的是繞**另一側**的鏡像弧線。
            # 以 curv=1.25(R=0.8)、arc=0.4 m 代入，模型算出 cy=+0.098 m
            # 而實際是 −0.098 m，差 0.196 m —— 已經超過 obs_half_w=0.22
            # 的整個帶寬，等於在檢查一塊車子根本不會經過的區域。
            th = curvature * arc
            if abs(curvature) < 1e-6:
                cx, cy = arc * (1.0 if direction >= 0 else -1.0), 0.0
            else:
                R = 1.0 / curvature
                sgn = 1.0 if direction >= 0 else -1.0
                cx = sgn * R * math.sin(arc * curvature)
                cy = sgn * R * (1.0 - math.cos(arc * curvature))
            c, sn = math.cos(-th), math.sin(-th)
            for px, py in pts:
                # 把掃描點轉到「車子開到那裡之後」的車體座標
                dx, dy = px - cx, py - cy
                bx = dx * c - dy * sn
                by = dx * sn + dy * c
                if rear <= bx <= front and abs(by) <= half_w:
                    return arc
        return max_dist

    def _pick_avoid_offset(self, direction: int, curvature: float = 0.0) -> Optional[float]:
        """找一個能繞過去的橫向偏移量；找不到回 None

        從小到大試，左右交替（同樣大小優先試左邊只是為了行為一致，
        沒有偏好的理由）。可行的定義是「該偏移下前方淨空距離 > 停止距離 + 餘裕」。
        """
        # ★ 2026-08-06：解決端必須跟觸發端量同一件事 ★
        #
        # 8/04 把主迴圈的觸發改成 `_arc_clearance`（沿實際會走的弧線）並換算了
        # 門檻，卻沒有動這裡。於是變成：
        #   觸發：arc_clearance <= obs_stop − bumper      （自由行程，已換算）
        #   解決：_forward_clearance > obs_stop + 餘裕     （含車身長度，未換算）
        # 兩個條件量的東西不同、門檻也不同單位，所以挑出來的偏移**不保證能
        # 解決觸發它的那個問題** —— 觸發持續成立、狀態一直卡在 avoiding。
        # 而且直帶忽略曲率，選邊也可能選錯。
        #
        # 實測（path_44ce57013a51，大廳->起點）：677 筆裡 avoiding 佔 69.1%，
        # 車子整段貼著右牆走（右側 0.03 m、左側 0.57 m），平均偏離 25.99 cm。
        n = int(self.avoid_max / max(0.01, self.avoid_step))
        bumper = 0.40 if direction > 0 else 0.09
        stop_d = (self.obs_stop if direction > 0 else self.obs_stop_rev) - bumper
        for i in range(1, n + 1):
            for sign in (1.0, -1.0):
                off = sign * i * self.avoid_step
                if self._arc_clearance(direction, curvature, max_dist=self.obs_slow,
                                       lateral_offset=off) > stop_d + self.avoid_clear:
                    return off
        return None

    # ==================================================================
    # 純追蹤
    # ==================================================================
    @staticmethod
    def _closest_index(pts: List[PathPoint], x: float, y: float, hint: int) -> int:
        """從 hint 附近往後找最近點

        只往前搜尋不回頭，避免路徑自我交叉（例如折返、繞圈）時
        跳回已經走過的那一段。

        ★ 2026-08-05：搜尋範圍**不可跨越折返點** —— 與 `_lookahead_point`
        同一條規則。

        折返路徑會折回自己：實測 `path_3d85e56c550d`（nav2 規劃的三點轉向）
        的 pts[12] 與 pts[14] 只相距 **3.0 cm**、pts[13] 與 pts[15] 也是 3.0 cm
        —— 車子把同一段 0.15 m 來回走了三趟。而循跡誤差本身就有 3~9 cm，
        純 argmin 會直接跳到折返**之後**那一段，車子於是以為自己已經做完
        折返動作，實際上根本還沒退。索引跳掉之後主迴圈也不會偵測到換向。

        邊界含折返點本身（`limit = i + 1`）：主迴圈靠
        `pts[idx].direction != cur_dir` 偵測折返並停車換向，索引必須
        **到得了**那個點，否則會永遠停在它前面一格。
        """
        limit = min(len(pts), hint + 120)      # 一次最多往前看 120 點（約 6 公尺）
        cur_dir = pts[hint].direction
        for i in range(hint, limit):
            if pts[i].direction != cur_dir:
                limit = i + 1                  # 含折返點，讓主迴圈偵測得到
                break

        best_i, best_d = hint, float("inf")
        for i in range(hint, limit):
            d = (pts[i].x - x) ** 2 + (pts[i].y - y) ** 2
            if d < best_d:
                best_d, best_i = d, i
        return best_i

    def _lookahead_point(self, pts: List[PathPoint], start: int,
                         x: float, y: float, ld: float) -> Tuple[int, PathPoint]:
        """從 start 往前找第一個距離超過 ld 的點；同時不可跨越折返點

        跨越折返點會讓車子直接朝著「換方向之後的那一段」開過去，
        等於把折返整個跳掉 —— 這在窄走廊裡就是撞牆。
        """
        d0 = pts[start].direction
        i = start
        while i < len(pts) - 1:
            if pts[i].direction != d0:
                return i, pts[i]                       # 停在折返點
            if math.hypot(pts[i].x - x, pts[i].y - y) >= ld:
                return i, pts[i]
            i += 1
        return len(pts) - 1, pts[-1]

    @staticmethod
    def _project_on_path(pts: List[PathPoint], idx: int, x: float, y: float) -> Tuple[float, int]:
        """(x, y) 投影到 idx 附近、**同一個行進方向**的路徑線段上（★ 2026-10-24）。

        回傳 (帶號橫向誤差, 投影所在線段的起點索引)。正 = 在行進方向的**左邊**——前進、倒車都一樣，
        因為線段 pts[i] -> pts[i+1] 本身就是行進方向，與 _pure_pursuit 鏡射後的曲率是同一個座標系。
        這一段的折線畫到折返點為止（折返點是下一個方向的第一點），跟 _lookahead_point 停在折返點同一個規則。
        """
        d0 = pts[idx].direction
        lo = idx
        while lo > 0 and lo > idx - 2 and pts[lo - 1].direction == d0:
            lo -= 1
        best_d2, best_e, best_i = float("inf"), 0.0, idx
        for i in range(lo, min(len(pts) - 1, idx + 3)):
            if pts[i].direction != d0:
                break
            x0, y0, x1, y1 = pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y
            dx, dy = x1 - x0, y1 - y0
            seg2 = dx * dx + dy * dy
            if seg2 < 1e-12:
                continue
            t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / seg2))
            px, py = x0 + t * dx, y0 + t * dy
            d2 = (x - px) ** 2 + (y - py) ** 2
            if d2 < best_d2:
                best_d2, best_i = d2, i
                best_e = (dx * (y - py) - dy * (x - px)) / math.sqrt(seg2)
        return best_e, best_i

    @staticmethod
    def _lookahead_point_interp(pts: List[PathPoint], seg_i: int,
                                x: float, y: float, ld: float) -> Tuple[int, PathPoint]:
        """沿路徑**內插**出距離 (x, y) 剛好 ld 的點（★ 2026-10-24，見 lookahead_interpolate）。

        從投影所在線段 seg_i 往前找第一段「終點已在 ld 外」的線段，解線段與半徑 ld 的圓的交點（取遠的那個）。
        走到折返點或路徑終點都還在 ld 內就回傳那一點——與 _lookahead_point 停在折返點同一個規則，
        所以折返前的收尾、終點前的收尾行為不變。回傳的索引是內插點所在線段的終點（給 preview 等呼叫端用）。
        """
        d0 = pts[seg_i].direction
        i = seg_i
        while i < len(pts) - 1 and pts[i].direction == d0:
            x0, y0, x1, y1 = pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y
            if math.hypot(x1 - x, y1 - y) >= ld:
                dx, dy = x1 - x0, y1 - y0
                fx, fy = x0 - x, y0 - y
                a = dx * dx + dy * dy
                b = 2.0 * (fx * dx + fy * dy)
                c = fx * fx + fy * fy - ld * ld
                disc = b * b - 4.0 * a * c
                if a > 1e-12 and disc >= 0.0:
                    t = max(0.0, min(1.0, (-b + math.sqrt(disc)) / (2.0 * a)))
                    return i + 1, PathPoint(x0 + t * dx, y0 + t * dy, pts[i].yaw, d0)
                return i + 1, pts[i + 1]
            i += 1
        return i, pts[i]

    def _pick_target(self, pts: List[PathPoint], idx: int, x: float, y: float,
                     ld: float) -> Tuple[int, PathPoint]:
        """純追蹤的目標點：lookahead_interpolate 開著用內插，關著用舊的「第一個 >= ld 的路徑點」。
        預覽（障礙檢查）與真正下指令**都走這裡**，兩邊的目標點才會一致（見 2026-08-24 預覽端漏補軸距那段）。"""
        if self._la_interp:
            _e, seg_i = self._project_on_path(pts, idx, x, y)
            return self._lookahead_point_interp(pts, seg_i, x, y, ld)
        return self._lookahead_point(pts, idx, x, y, ld)

    def _xi_step(self, xi: dict, prev_xy, pts: List[PathPoint], idx: int, rx: float, ry: float,
                 direction: int, lin: float, ang: float, state: str, total_off: float, ki: float):
        """橫向誤差積分的一拍（★ 2026-10-24，見 xte_integral）。更新 xi[direction]，回傳新的 prev_xy。

        抗飽和：曲率已經箝到上限（再積只會累積）、誤差大於 xte_integral_gate_m（交給純追蹤）、
        繞障或貼牆推開（目標是故意偏的）、一拍走超過 10 cm（脫困、定位跳）都不積。
        """
        e, _ = self._project_on_path(pts, idx, rx, ry)
        ds = 0.0 if prev_xy is None else math.hypot(rx - prev_xy[0], ry - prev_xy[1])
        lft = (ang * lin >= 0)
        cap = 1.0 / max(0.05, self.min_radius_left if lft else self.min_radius_right)
        sat = abs(lin) > 1e-6 and abs(ang) >= abs(lin) * cap * 0.98
        if (state != "avoiding" and abs(total_off) < 1e-3 and abs(e) < self._xi_gate
                and not sat and ds < 0.10):
            lim = self._xi_max / max(1e-6, ki)
            xi[direction] = max(-lim, min(lim, xi[direction] + e * ds))
        return (rx, ry)

    @staticmethod
    def _xte_to_segments(pts: List[PathPoint], lo: int, hi: int, x: float, y: float) -> float:
        """(x, y) 到 pts[lo:hi] 這段折線的最短距離（★ 2026-10-24，見 xte_segment）。
        跨折返的那一小段也算（折返點本身就在路徑上），所以不會比「到最近的點」大。"""
        best = float("inf")
        for i in range(lo, max(lo, hi - 1)):
            x0, y0, x1, y1 = pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y
            dx, dy = x1 - x0, y1 - y0
            seg2 = dx * dx + dy * dy
            t = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / seg2))
            best = min(best, (x - x0 - t * dx) ** 2 + (y - y0 - t * dy) ** 2)
        if best == float("inf"):
            best = min((p.x - x) ** 2 + (p.y - y) ** 2 for p in pts[lo:hi]) if hi > lo else 0.0
        return math.sqrt(best)

    def _track_ref(self, pose, direction: int) -> Tuple[float, float]:
        """回傳這個行進方向下的**追蹤參考點**（世界座標）。

        前進 -> 後軸（= base_footprint，原點本身）
        倒車 -> 前軸（沿車頭方向平移一個軸距）

        ★ 視距點搜尋與純追蹤**必須用同一個點**，否則 `lookahead_reverse_scale`
          就不等於它字面上的意思（差一個軸距 0.322 m），A/B 會量到假的結果。
        """
        x, y, yaw = pose
        if direction < 0 and self.rev_front_axle:
            return x + self.axle_spacing * math.cos(yaw), y + self.axle_spacing * math.sin(yaw)
        return x, y

    def _pure_pursuit(self, pose, target: PathPoint, direction: int,
                      speed: float, lateral_offset: float,
                      extra_curv: float = 0.0) -> Tuple[float, float]:
        """回傳 (linear, angular)

        extra_curv（★ 2026-10-24）：加在純追蹤曲率上、箝制之前的修正量（行進座標，正＝往左），
        目前只有橫向誤差積分（xte_integral）用。預設 0＝舊行為。
        """
        x, y, yaw = pose
        # ★ 倒車時把追蹤參考點從後軸移到前軸（見 __init__ 的長註解）。
        #   前進時不動 —— 前進的參考點本來就該是後軸。
        if direction < 0 and self.rev_front_axle:
            x += self.axle_spacing * math.cos(yaw)
            y += self.axle_spacing * math.sin(yaw)
        # 目標點轉到車體座標
        dx, dy = target.x - x, target.y - y
        c, s = math.cos(-yaw), math.sin(-yaw)
        bx = dx * c - dy * s
        by = dx * s + dy * c
        # ★ 2026-08-04 修正符號 ★
        # 車體座標 y 向左。`_forward_clearance(dir, +off)` 的檢查帶中心在
        # y = +off，也就是「假設車子往左移 off」；`_do_escape` 也照這個慣例
        # （left = _forward_clearance(d, +0.20)）。
        # 但這裡原本寫 `by -= lateral_offset`，正的偏移會讓目標看起來偏右、
        # 車子往右打 —— 跟量測端**符號相反**。於是 `_pick_avoid_offset`
        # 找到「往左有空間」，控制器卻往右轉，正好轉進障礙物。
        # 統一成「正 = 往左」。
        by += lateral_offset          # 繞障 / 貼牆排斥時把目標往側邊挪

        ld = math.hypot(bx, by)
        if ld < 1e-3:
            return 0.0, 0.0

        # 倒車時把目標鏡射到「車尾朝向」的座標系，公式才成立
        if direction < 0:
            bx, by = -bx, -by

        curvature = 2.0 * by / (ld * ld) + extra_curv
        # ★ 曲率上限分左右（2026-08-10）★
        #
        # 舊寫法 `max_curv = 1.0/min_radius` 對兩邊用同一個上限，於是左轉時
        # 會發出舵機根本到不了的曲率（左極限 0.944，右極限 0.751）。
        # 韌體不會報錯——它照算 AngleR，只是舵機轉不到那麼多，車子欠轉。
        # 結果就是「指令看起來對、車子卻一路往右漂」。
        #
        # 曲率為正 = 往左（CCW），所以正的用左半徑、負的用右半徑。
        curvature = self._clamp_curv(curvature, direction)

        v = speed if direction >= 0 else -speed
        w = abs(v) * curvature
        return v, w

    def _clamp_curv(self, curvature: float, direction: int = 1) -> float:
        """把曲率箝制在**該方向實際打哪邊**做得到的範圍內。

        ★★ 2026-08-10 修正：不能只看曲率符號，要看 `曲率 × 行進方向` ★★

        第一版寫成「正 = 往左」就結案，但那只在**前進**時成立。
        韌體 `Vz_to_Akm_Angle` 是從 **`R = Vx/Vz`** 算舵角的，而 `Vx` 帶號：

            前進 ω>0 → R=+0.800 → AngleR=+0.323 rad → **左打**
            倒車 ω>0 → R=−0.800 → AngleR=−0.467 rad → **右打**   ← 翻了

        （用廠商 `Axle_spacing=Wheel_spacing=0.322` 代入 `atan(0.322/(R+0.161))` 驗算過。）

        所以倒車時第一版會把「物理上的左打」（極限 0.944）用右邊的 0.80 去箝，
        發出舵機到不了的角度、韌體不報錯 → **靜默欠轉**；
        而「物理上的右打」（極限 0.751）被箝到 0.95，白白少用 21% 的能力。

        脫困的後退段、折返點之後的倒車段、HMI 的「反向重播」都會走到這裡。
        """
        left = (curvature >= 0.0) if direction >= 0 else (curvature <= 0.0)
        cap = 1.0 / max(0.05, self.min_radius_left if left else self.min_radius_right)
        return max(-cap, min(cap, curvature))

    def _lift_deadband(self, lin: float, ang: float) -> Tuple[float, float]:
        """把非零但低於底盤死區的線速度抬到 min_move_speed，角速度按同比例縮放。

        ★★ 2026-09-06：呼叫端請改用 `_slow()` 做減速，不要讓乘出來的值掉進死區。
           見 `_slow()` 的說明與實機 log 的證據。

        為什麼要縮 ω：阿克曼是 ω = v·κ。只把 v 抬高而讓 ω 不動，等於要求
        **更小的轉彎半徑**；韌體照 R = Vx/Vz 換算舵角，會打得比 min_turning_radius
        還緊，前輪刮地 —— 那正是教導路徑產生「車子做不到」那些段落的現象。
        按比例縮才能保住原本的曲率。（同樣的道理見 _publish_cmd 的脫困旁路。）

        ★ 送 0 仍然是送 0：要停車就該停，這裡只處理「想動卻動不了」的區間。
        """
        if lin == 0.0 or self.min_move_speed <= 0.0:
            return lin, ang
        if abs(lin) >= self.min_move_speed:
            return lin, ang
        # 要求速度低到「意圖是停車」-> 送 0，不要硬抬（見 deadband_stop_ratio 的說明）
        if abs(lin) < self.min_move_speed * self.deadband_stop_ratio:
            self._deadband_stops += 1
            if self._deadband_stops % 20 == 1:
                self.get_logger().info(
                    f"指令 {lin:+.3f} m/s 低於死區一半，判定為煞停，送 0"
                    f"（累計 {self._deadband_stops} 次）")
            return 0.0, 0.0
        scale = self.min_move_speed / abs(lin)
        self._deadband_hits += 1
        # 每 20 次報一次：頻繁觸發代表規劃出來的速度整段都在死區裡，
        # 那是規劃/減速策略的問題，不該只靠這裡硬抬。
        if self._deadband_hits % 20 == 1:
            self.get_logger().warn(
                f"指令 {lin:+.3f} m/s 低於底盤死區，抬到 "
                f"{math.copysign(self.min_move_speed, lin):+.3f}（累計 {self._deadband_hits} 次）"
            )
        return math.copysign(self.min_move_speed, lin), ang * scale

    def _slow(self, speed: float, factor: float) -> float:
        """減速，但**不要減到死區裡去**。

        ★★ 2026-09-06：這支是從實機 log 反推出來的（`.ros/log`，765 個 log）。

        `_lift_deadband` 的警告「指令 N m/s 低於底盤死區，抬到 N」
        在 log 裡出現 **1,918 則**，而那行是 `% 20 == 1` 才印一次
        —— 也就是實際抬升約 **38,000 次**。而且每一則的數值都一模一樣：
        `+0.090 -> +0.100`。

        追下去發現不是規劃器輸出在死區邊緣抖動，而是**三個寫死的減速倍率
        乘出來剛好落在死區裡**：

            follow_speed 0.15 × 0.6（貼牆減速）  = 0.090  < 0.10  -> 被抬回 0.100
            follow_speed 0.15 × 0.5（繞障減速）  = 0.075  < 0.10  -> 被抬回 0.100
            follow_speed 0.15 × 0.5（橫移置中）  = 0.075  < 0.10  -> 被抬回 0.100

        ★ 後果有兩層，第二層才是真正麻煩的：

        1. **三個「慢」在物理上是同一個速度**。可用速度區間只有
           [min_move_speed 0.10, follow_speed 0.15]，跨度 1.5 倍，
           任何小於 0.667 的倍率都會塌到同一個值。
           「繞障要比貼牆更慢」這個意圖表達不出來。

        2. **警告失去意義**。`_lift_deadband` 的註解自己就寫著
           「頻繁觸發代表規劃出來的速度整段都在死區裡，那是規劃/減速策略的
           問題，不該只靠這裡硬抬」—— 作者留了字條，但沒有人回來處理，
           於是這個警告被正常運作洗成背景雜訊 3.8 萬次。
           真的有規劃問題時，那則警告已經沒有人會看了。

        ★ **這個改動不改變任何行為**：抬升本來就把這些值變成 min_move_speed，
        這裡只是把它寫明白，讓警告恢復成「真的出事了」的訊號。
        要讓減速真正有差別，得提高 follow_speed（會改變行為，屬調參決策）。
        """
        slowed = speed * factor
        if self.min_move_speed > 0.0 and slowed < self.min_move_speed:
            # 原速本來就在死區以下時不要反而加速 —— 那種情況交給
            # _lift_deadband 處理並記 log，因為它確實是非預期狀況。
            return min(speed, self.min_move_speed)
        return slowed

    # ==================================================================
    # 終點朝向對齊（三點調頭）
    # ==================================================================
    def _align_leg(self, direction: int, kappa: float, dist: float) -> float:
        """往 direction 走 dist 公尺、曲率 kappa，回傳實際走了多少。

        每個週期都重新檢查該方向的車身外緣與淨空，不夠就提早收手 ——
        對齊動作是「錦上添花」，絕不該為了幾度朝向去撞牆。
        """
        start = self._robot_pose()
        if start is None:
            return 0.0
        v = math.copysign(self.align_speed, direction)
        moved = 0.0
        t0 = time.monotonic()
        # 逾時：dist / 速度 再乘 3 倍餘裕（死區、加速都會拖慢）
        deadline = t0 + max(3.0, dist / max(0.02, self.align_speed) * 3.0)
        while rclpy.ok() and time.monotonic() < deadline:
            pose = self._robot_pose()
            if pose is None:
                break
            moved = math.hypot(pose[0] - start[0], pose[1] - start[1])
            if moved >= dist:
                break
            dir_margin, _any_margin = self._body_margin(direction)
            if dir_margin <= self.body_margin_stop:
                self.get_logger().warn(
                    f"　對齊：{'前方' if direction > 0 else '後方'}只剩 "
                    f"{dir_margin * 100:.0f} cm，這一段提早收手")
                break
            # ω = v·κ。前進配左舵、後退配右舵時 kappa 已經帶好符號，
            # 兩段算出來的 ω 同號 —— 那正是「兩段都往同一方向轉」的意思。
            self._publish_cmd(v, v * kappa)
            time.sleep(self.control_dt)
        self._stop(3)
        return moved

    def _align_final_yaw(self, goal_yaw: float):
        """抵達位置後把車頭轉到 goal_yaw。回傳 (朝向誤差弧度, 來回次數)。

        ★ 為什麼需要這個（2026-08-24）
        純追蹤只管「把車開到路徑上的位置」，朝向是幾何的副產品。8/24 實測
        導航到門口：位置誤差 0.11 m 很好，**朝向差 23.9 度**。而來回路線裡
        「上一段的結束朝向就是下一段的起始朝向」—— 那個誤差會複利。

        ★ 為什麼不是「原地轉」
        阿克曼車做不到。這裡用對稱三點調頭：前進打一邊、後退打另一邊，
        兩段都把車頭往同一方向轉，而前後位移大部分抵銷。
        """
        if not self.align_enable:
            return None
        cycles = 0
        while cycles < self.align_max_cycles:
            pose = self._robot_pose()
            if pose is None:
                return None
            err = norm_angle(goal_yaw - pose[2])
            if abs(err) <= self.align_yaw_tol:
                break

            # 往左轉用左側的最小半徑，往右轉用右側的 —— 兩邊物理上不對稱
            # （實測左 0.944 / 右 0.751），用錯邊會要求車子做不到的舵角。
            radius = self.min_radius_left if err > 0 else self.min_radius_right
            kappa = math.copysign(1.0 / radius, err)
            # 一個來回給 2s/R，所以單段弧長是「還差的角度 x 半徑」的一半
            leg = min(self.align_leg_max, abs(err) * radius / 2.0)
            if leg < 0.03:
                break

            fwd_clear, _ = self._body_margin(+1)
            rev_clear, _ = self._body_margin(-1)
            if fwd_clear < self.align_min_clear and rev_clear < self.align_min_clear:
                self.get_logger().warn(
                    f"　對齊：前 {fwd_clear * 100:.0f} cm / 後 {rev_clear * 100:.0f} cm "
                    f"都不足 {self.align_min_clear * 100:.0f} cm，這個地點做不了對齊")
                break

            # 空間多的那邊先走，另一邊補回來
            order = ((+1, kappa), (-1, -kappa)) if fwd_clear >= rev_clear \
                else ((-1, -kappa), (+1, kappa))
            for direction, k in order:
                self._align_leg(direction, k, leg)

            cycles += 1
            pose2 = self._robot_pose()
            if pose2 is not None:
                self.get_logger().info(
                    f"　對齊第 {cycles} 個來回（每段 {leg * 100:.0f} cm）："
                    f"朝向差 {math.degrees(abs(norm_angle(goal_yaw - pose2[2]))):.1f} 度")

        pose = self._robot_pose()
        if pose is None:
            return None
        return norm_angle(goal_yaw - pose[2]), cycles

    def _unwedge_abort_cb(self, _msg) -> None:
        """緊急停止／取消 -> 中止進行中的脫困。沒在脫困時忽略（不留舊旗標）。"""
        if self._unwedge_running:
            self._unwedge_abort.set()
            self.get_logger().warn("收到 unwedge_abort（緊急停止／取消）—— 中止進行中的脫困")

    def _publish_cmd(self, lin: float, ang: float) -> None:
        # ★ 2026-10-08：脫困被緊急停止中止之後，不論哪個出口漏了檢查，都不會再發非零指令
        if self._unwedge_running and self._unwedge_abort.is_set():
            lin = ang = 0.0
        lin, ang = self._lift_deadband(lin, ang)
        # 卡住判定要比對「指令 vs 實際」，所以指令值必須留下來（見 _follow_loop）
        self._cmd_v_last = lin
        t = Twist()
        t.linear.x = lin
        t.angular.z = ang
        self.cmd_pub.publish(t)

        # ★ 脫困期間額外走一條繞過 collision_monitor 的旁路（見 __init__ 的說明）。
        #   正常循跡時 _escape_bypass 是 False，這段不會執行。
        if self._escape_bypass and self.bypass_pub is not None:
            b = Twist()
            cap = self.escape_bypass_speed
            b.linear.x = max(-cap, min(cap, lin))
            # 角速度必須按同一個比例縮。阿克曼 ω = v·κ —— 只箝制 v 而讓 ω
            # 不變，等於要求更小的轉彎半徑；韌體照 R = Vx/Vz 換算舵角，
            # 會打得比 min_turning_radius 還緊（前輪刮地，正是教導路徑
            # 產生不可行段的那個現象）。按比例縮才能保住曲率。
            if abs(lin) > 1e-6:
                b.angular.z = ang * (abs(b.linear.x) / abs(lin))
            else:
                b.angular.z = 0.0
            self.bypass_pub.publish(b)

    def _cm_cb(self, msg) -> None:
        """collision_monitor 現在在做什麼。"""
        self._cm_action = int(getattr(msg, "action_type", 0))
        self._cm_polygon = str(getattr(msg, "polygon_name", ""))
        self._cm_action_t = time.monotonic()

    def _safety_braking(self) -> bool:
        """collision_monitor 現在是不是正在煞車（APPROACH 或 STOP）。

        ★ 這個回傳值只用來**抑制**卡住判定，不用來啟動任何動作。
          所以「不知道」時回 False（＝不抑制）是安全的方向：
          最壞情況是回到 8/25 之前的行為，而不是讓車子多走一步。
          這與 cmd_vel_floor 的取捨相反 —— 那裡「不知道」要保守成不抬速度，
          因為那個回傳值會**放大**速度。方向不同，預設值就不同。
        """
        if CollisionMonitorState is None or self._cm_action is None:
            return False
        # ★★ 2026-10-01：拿掉「超過 1 秒沒來就當作不知道」★★
        #
        # 原本假設狀態「每個控制週期發一次」—— **錯的**。nav2 Jazzy（1.3.13，車上同版）
        # collision_monitor_node.cpp:510-513 只在**動作的多邊形換了**才呼叫
        # notifyActionState 發這則訊息：持續煞車 3 秒 = 只有開頭那 1 則。
        # 於是煞車滿 1 秒後這裡就回 False -> 卡住判定復活 -> 「有下指令卻沒動」
        # -> 脫困（繞過防撞）。模擬 DYN_BASE 實測：人在車前 1.5 秒距離、防撞正在
        # APPROACH，2.7 秒後就判定卡住，倒車打轉 72 度、偏離 71 cm 才停。
        # 狀態一變（SLOWDOWN / DO_NOTHING）一定會再發一則，所以「最後一則」就是現況。
        # 防撞節點死掉時最後狀態會一直留著 -> 卡住判定被壓住；那時指令本來就到不了
        # 底盤（它在指令鏈上），車子是停的，最後由導航總逾時收尾 —— 是安全的方向。
        approach = getattr(CollisionMonitorState, "APPROACH", 3)
        stop = getattr(CollisionMonitorState, "STOP", 1)
        return self._cm_action in (approach, stop)

    def _brake_update(self, bs: dict, braking: bool, x: float, y: float, now_t: float) -> bool:
        """更新「防撞煞住」狀態，回傳這一圈是不是**剛剛**鎖定為「前方被擋住」。

        bs = {"anchor": None | (x, y, t), "latched": bool, "released": bool}
        （_follow_loop 的區域狀態）
          - 沒在煞車：錨點與 released 清掉（鎖定不動，由 _brake_release 解除）
          - 煞車中：離錨點超過 0.10 m = 車子還在動（慢慢蹭）→ 重設錨點、不算卡住；
            停在原地超過 cm_brake_wait 秒 → 鎖定
          - released = 這一段煞車裡已經鎖定過、又因為本節點量到前方是空的而解除 → 不再重新鎖定。
            ★ 2026-10-08 審查：原本解除時把錨點清掉，下一圈重新計 4 秒、再鎖、再放，
            每 4 秒各印一行日誌什麼事都沒發生；現在改由 _brake_disagree_age 給有限出口。
        """
        if not braking:
            bs["anchor"] = None
            bs["released"] = False
            return False
        a = bs["anchor"]
        if a is None or math.hypot(x - a[0], y - a[1]) > 0.10:
            bs["anchor"] = (x, y, now_t)
            bs["released"] = False
            return False
        if not bs["latched"] and not bs["released"] and now_t - a[2] > self.cm_brake_wait:
            bs["latched"] = True
            return True
        return False

    def _brake_release(self, bs: dict, clearance: float, stop_d: float) -> bool:
        """前方淨空回來了（> 停車門檻 + cm_brake_release）才解除鎖定。回傳是不是剛解除。

        要有餘裕（遲滯）：防撞一煞住車子就停在離障礙 10~15 cm 處，淨空剛好略過門檻就放開的話，
        下一圈又往前衝、又被煞住，鎖定與解除會每幾秒來回一次。
        ★ 錨點不清：車子沒動，這一段煞車還沒結束；清掉會讓「煞了多久」的計時歸零，
          _brake_disagree_age 就永遠等不到。
        """
        if bs["latched"] and clearance > stop_d + self.cm_brake_release:
            bs["latched"] = False
            bs["released"] = True
            bs["no_avoid"] = False       # 障礙離開了，繞障恢復可用
            return True
        return False

    def _brake_stalled(self, bs: dict, now_t: float) -> bool:
        """已鎖定、而且煞車停在原地又過了一個 cm_brake_wait（繞障沒有讓車子動起來）→ 別再繞。

        ★ 2026-10-08 審查：鎖定後第一個動作是試著繞障，只要找得到 ≤ avoid_max 的橫向偏移
          （偏心的柱子、箱角）就進「avoiding」——這個分支沒有計時器，卡住判定又被煞車壓住，
          防撞若仍持續煞（它用 footprint 投影實際指令弧線，與本節點的矩形帶不同），
          車子就停在 avoiding 狀態到總逾時。繞了一個 cm_brake_wait 車還是沒動，就別再繞了，
          改走有逾時的等待／分類／脫困流程。
        ★ 要「黏著」（bs["no_avoid"]）：改走等待分支會 _stop()，防撞轉回 DO_NOTHING、錨點被清掉，
          只看錨點的話下一圈又回頭繞障，而繞障分支每圈把 wait_started 歸零 ->
          等待的逾時永遠起不了算，變成 8 秒一輪的無限循環。直到障礙真的離開
          （_brake_release）或脫困成功才恢復繞障。
        """
        if bs["no_avoid"]:
            return True
        a = bs["anchor"]
        if bs["latched"] and a is not None and now_t - a[2] > 2.0 * self.cm_brake_wait:
            bs["no_avoid"] = True
            return True
        return False

    def _brake_disagree_age(self, bs: dict, braking: bool, now_t: float) -> Optional[float]:
        """防撞在煞、本節點卻不覺得被擋（鎖定過又解除），且已經這樣停了 cm_brake_abort 秒。

        回傳已經停了多久（呼叫端該中止）；還沒到回 None。
        """
        a = bs["anchor"]
        if braking and bs["released"] and a is not None and now_t - a[2] > self.cm_brake_abort:
            return now_t - a[2]
        return None

    def _stop(self, frames: int = 3) -> None:
        for _ in range(frames):
            self._publish_cmd(0.0, 0.0)
            time.sleep(0.02)

    def _publish_path_viz(self, pts: List[PathPoint]) -> None:
        msg = Path()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for pt in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = pt.x
            ps.pose.position.y = pt.y
            qx, qy, qz, qw = quat_from_yaw(pt.yaw)
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def _clear_path_viz(self) -> None:
        """重播結束：發空路徑與空的局部追蹤，HMI 收到就把畫面上的線清掉（★ 2026-12-01）。

        taught_path 是 latched，不清的話晚開的平板會看到一條早就跑完的路線。
        純顯示用，失敗（例如節點正在關閉）不可以蓋掉重播的結果。
        """
        try:
            self._publish_path_viz([])
            self.local_track_pub.publish(String(data=""))
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"清除路徑顯示失敗：{e}")

    @staticmethod
    def _predict_arc(pose, lin: float, ang: float, horizon: float, n: int = 10) -> List[List[float]]:
        """固定 (v, ω) 開 horizon 秒的後軸軌跡（map 座標，含起點），給 HMI 畫。"""
        x, y, yaw = pose
        arc = [[round(x, 3), round(y, 3)]]
        for k in range(1, n + 1):
            t = horizon * k / n
            if abs(ang) < 1e-4:
                px, py = x + lin * t * math.cos(yaw), y + lin * t * math.sin(yaw)
            else:
                r, th = lin / ang, yaw + ang * t
                px, py = x + r * (math.sin(th) - math.sin(yaw)), y - r * (math.cos(th) - math.cos(yaw))
            arc.append([round(px, 3), round(py, 3)])
        return arc

    def _publish_local_track(self, pose, target, offset: float, lin: float, ang: float, state: str) -> None:
        """把這一拍純追蹤實際在追的東西送給 HMI（限頻 local_track_hz，見 local_track_pub 的說明）。

        offset 的正負與 _pure_pursuit 相同：車體座標往左為正，前進、倒車都一樣。
        ★ 整段包 try：顯示功能出任何錯都不可以中斷控制迴圈。
        """
        try:
            now = time.monotonic()
            # 20 Hz 迴圈每拍約 50 ms，這一行只擋得掉剛發完的那一拍；其餘拍只多讀一次參數就回去，
            # 查訂閱數、算弧線、組 JSON 都在下面的限頻之後（約 5 Hz）
            if now - self._local_track_t < 0.05:
                return
            hz = float(self.get_parameter("local_track_hz").value)
            if hz <= 0.0 or now - self._local_track_t < 1.0 / hz - 0.01:
                return
            self._local_track_t = now
            if self.local_track_pub.get_subscription_count() == 0:
                return
            horizon = max(0.2, min(10.0, float(self.get_parameter("local_track_horizon_sec").value)))
            # 底盤死區會把慢速抬到 min_move_speed、ω 同比例放大（見 _lift_deadband），曲率不變。
            # 這裡自己換算而不呼叫它：它會累計觸發次數並印 log。
            if 0.0 < abs(lin) < self.min_move_speed:
                k = self.min_move_speed / abs(lin)
                lin, ang = lin * k, ang * k
            yaw = pose[2]
            self.local_track_pub.publish(String(data=json.dumps({
                "lookahead": [round(target.x, 3), round(target.y, 3)],
                "target": [round(target.x - offset * math.sin(yaw), 3),
                           round(target.y + offset * math.cos(yaw), 3)],
                "offset": round(offset, 3),
                "arc": self._predict_arc(pose, lin, ang, horizon),
                "state": state,
            })))
        except Exception as e:  # noqa: BLE001
            self.get_logger().debug(f"局部追蹤顯示失敗（不影響循跡）：{e}")

    # ==================================================================
    # 重播主迴圈
    # ==================================================================
    def _execute_follow(self, goal_handle):
        req = goal_handle.request
        result = FollowTaughtPath.Result()

        with self._db_lock:
            entry = self._paths.get(req.path_id)
        if entry is None:
            goal_handle.abort()
            result.success = False
            result.message = f"找不到路徑 {req.path_id}"
            return result

        meta = entry["meta"]
        # ★ 2026-08-30 修正（T-7）：舊版是 **fail-open** ——
        #     if self.current_map and meta.get("map_id") and meta[...] != self.current_map
        #   兩邊任一為空字串就整條守門略過。而 map_service_cc_node.py:288（啟動時）
        #   與 :416（進建圖/SLAM 模式）發的就是**空字串**；在那個狀態下錄的路徑，
        #   存進 meta 的 map_id 也是 ""，於是那條路徑**一輩子不受地圖檢查保護**。
        #   後果：搬去新場地後，家裡錄的路徑會直接在新地圖上重播，而且不報錯——
        #   座標系不同，車子會照著舊座標往牆裡開。
        #   改成 fail-closed：任一邊沒有地圖名稱就擋下，並在訊息裡明講怎麼放行。
        _path_map = meta.get("map_id") or ""
        if self.get_parameter("strict_map_check").value and                 (not _path_map or not self.current_map):
            goal_handle.abort()
            result.success = False
            result.message = (
                f"路徑「{meta.get('name')}」的地圖標記是「{_path_map or '(空)'}」、"
                f"目前地圖是「{self.current_map or '(空)'}」——有一邊沒有名稱，"
                f"無法確認座標系相同，拒絕重播。★ 空字串通常代表現在是建圖/SLAM "
                f"模式，或這條路徑當初就是在 SLAM 模式下錄的。確認過確實是同一張"
                f"地圖再放行：ros2 param set /path_teach_cc_node strict_map_check false")
            self.get_logger().error("⛔ " + result.message)
            return result
        if _path_map and self.current_map and _path_map != self.current_map:
            goal_handle.abort()
            result.success = False
            result.message = (f"路徑「{meta.get('name')}」屬於地圖 {_path_map}，"
                              f"目前地圖是 {self.current_map}。座標系不同，不能重播")
            return result

        pts = list(entry["points"])
        if req.reverse:
            # 反向走：點序反轉，而且每個點的行進方向也要翻過來
            pts = [PathPoint(q.x, q.y, q.yaw, -q.direction) for q in reversed(pts)]

        # ── 可行性檢查（2026-08-06）──
        #
        # 攔在這裡，不要讓它跑到一半才發現。8/06 實測：教導路徑索引 44~49
        # 需要 0.688 m 的轉彎半徑（車子極限 0.80），重播到那裡卡住、
        # 七段脫困全滅、最後人工救車。**那是幾何限制，脫困救不回來。**
        #
        # 在 reverse 之後才檢查 —— 雖然反轉不改變朝向差的絕對值、
        # 所需半徑理論上相同，但檢查的應該是「實際要走的那條」。
        #
        # 注意這幾行必須在 self._following = True 之前：下面有 return 路徑，
        # 提早離開時那個旗標還沒設，不會留下「以為還在重播」的狀態。
        # ★ 2026-10-24：規劃出來的路徑用 xy 幾何檢查，錄製的照舊（見 _check_feasibility 的 geometric）
        feasible, feas_note, _bad = self._check_feasibility(pts, geometric=(meta.get("source") == "plan"))
        if feasible:
            self.get_logger().info(feas_note)
        else:
            self.get_logger().warn(f"⚠ 「{meta.get('name')}」{feas_note}")
            if bool(self.get_parameter("refuse_infeasible_path").value):
                goal_handle.abort()
                result.success = False
                result.message = (f"{feas_note}。"
                                  "要強制執行請設 refuse_infeasible_path:=false")
                return result
            self.get_logger().warn(
                "   仍會執行（refuse_infeasible_path=false）。"
                "預期會卡在那一段 —— 那是幾何限制，不是控制問題，脫困救不回來")

        scale = req.speed_scale if req.speed_scale > 0.0 else 1.0
        self._following = True
        self._active_path_id = req.path_id
        self._publish_path_viz(pts)
        rev_note = "（反向）" if req.reverse else ""
        self.get_logger().info(
            f"開始重播「{meta.get('name')}」：{len(pts)} 點{rev_note}，速度 x{scale:.2f}"
        )

        try:
            # ★ 2026-10-20：硬停事件參數每趟重讀（ros2 param set 不必重啟就能 A/B），並印出這趟用的值
            self._refresh_margin_params()
            self._refresh_tracking_params()
            self.get_logger().info(
                f"循跡修正：前視內插 {'開' if self._la_interp else '關'}、偏離算到線段 {'開' if self._xte_seg else '關'}、"
                f"橫向誤差積分 {'開' if self._xi_on else '關'}"
                + (f"（距離常數 {self._xi_dist:.2f} m、上限 {self._xi_max:.2f} /m、門檻 {self._xi_gate * 100:.0f} cm）"
                   if self._xi_on else ""))
            self.get_logger().info(
                f"硬停事件：恢復要 > {(self.body_margin_stop + self.margin_resume_m) * 100:.0f} cm "
                f"連續 {self.margin_resume_sec:.1f} 秒或推進 {self.stall_progress:.2f} m、"
                f"逾時 {self.margin_stop_timeout:.0f} 秒交回導航層、"
                f"事件中{'不' if self.margin_block_suppress_stuck else '仍會'}脫困")
            # ★ 2026-10-22：這一趟實際生效的現場可調參數（ros2 param get 不算驗證——要看這行）
            self.get_logger().info(
                f"本趟生效：雷射左右偏移 {self.laser_y * 100:+.1f} cm（正＝偏左）、"
                f"新障礙停車等 {self.new_obstacle_wait:.0f} 秒才交回、等不通 {self.escape_after:.0f} 秒後試脫困")
            self._trace_open(req.path_id)      # ★ 2026-10-20：逐拍紀錄（見 trace_csv_dir）
            return self._follow_loop(goal_handle, pts, scale, result)
        finally:
            self._trace_close()
            self._following = False
            self._active_path_id = ""
            self._stop(5)
            # ★ 2026-08-20：遮罩一定要復原。8/19 版本關掉之後沒有任何
            #   地方打開，於是重播結束後 AMCL 一直看得到車後的人，
            #   直到下一次按錄製為止 —— 而那可能是好幾趟之後的事。
            if self.disable_mask_on_replay:
                self._set_scan_mask(True)
            self._clear_path_viz()     # 放最後：停車與復原遮罩優先

    def _follow_loop(self, goal_handle, pts, scale, result):
        idx = 0
        cur_dir = pts[0].direction
        wait_started = 0.0
        blocker_new: Optional[bool] = None   # 這次停車等的是不是「地圖上沒有的新東西」
        blocker_why = ""
        # 防撞煞住太久的鎖定（見 _brake_update／_brake_release／_brake_stalled）
        brake_st = {"anchor": None, "latched": False, "released": False, "no_avoid": False}
        avoid_offset = 0.0
        state = "following"
        last_fb = 0.0
        escapes = 0
        stall_site = {"idx": None, "n": 0}   # 同一處反覆卡住的計數（見 _stall_site_exhausted）
        sig_hist: List[Tuple[float, List[float]]] = []   # 打滑偵測用的掃描簽章歷史
        prog_idx = -1
        last_escape_t = 0.0        # 上次脫困結束的時刻（偏離寬限期用）
        # ★★ 2026-08-20 撤回 8/19 的 `_set_scan_mask(False)` ★★
        #
        # 原本這裡寫「自主重播 = 沒有人跟在車後 -> 全 360 度偵測」。
        # **前提是錯的，而且改動有害無益：**
        #
        #   1. 本節點的避障一直訂**原始 `/scan`**（scan_topic 預設 "scan"，
        #      nav_bringup_cc.launch.py:336 也明寫 "scan"，註解說
        #      「避障要看得到人，所以訂原始的 /scan」）。
        #      -> `_body_margin` / `_forward_clearance` / `_arc_clearance` /
        #         `_side_clearance` **本來就是 360 度**，關遮罩一點好處都沒有。
        #
        #   2. 遮罩實際影響的是吃 `/scan_slam` 的 AMCL（nav2 yaml:66）與
        #      global_costmap 的 obstacle 層（:734）。那是 8/03 為了
        #      「操作者跟在車後」做的修正，地圖吻合度 71% -> 90%。
        #      關掉 = 把那個已驗證的改善默默推翻。
        #
        #   3. 重播時人**仍然會跟在車後**（SOP 要求隨時能按急停），
        #      所以 8/03 的理由在重播時完全成立。
        #
        #   4. 而且 `finally` 沒有復原，關掉會一直關到下次錄製為止。
        #
        # 服務 `/set_scan_mask` 保留（手動除錯時有用），但重播不再自動關。
        # 真要關的話帶 `disable_mask_on_replay:=true`，並且知道自己在做什麼。
        if self.disable_mask_on_replay:
            self.get_logger().warning(
                "⚠ disable_mask_on_replay=true：重播期間關閉車尾遮罩。"
                "AMCL 會看到跟在車後的人，定位可能變差（8/03 實測差別 71% vs 90%）")
            self._set_scan_mask(False)
        # 實際走出來的曲率（Δyaw / Δs）。用來對照指令曲率，
        # 涵蓋舵機延遲與欠轉 —— 見 _arc_clearance_robust。
        prev_pose_for_curv = None
        curv_meas = None
        # ★ 2026-10-24：橫向誤差積分（見 xte_integral）。前進、倒車各一個——同一個底盤偏移
        #   在倒車的行進座標裡正負相反；每趟重播從 0 開始。
        xi = {1: 0.0, -1: 0.0}
        xi_prev_xy = None
        yaw_strikes = 0            # 朝向誤差超標次數（只拿來印，判準是下面那個）
        yaw_over_sec = 0.0         # ★ 真正的判準：朝向超標累計了幾秒
        yaw_warned = False
        # ★★ 2026-08-20：起點要有寬限期，不能從 0.0 開始 ★★
        #   0.0 表示「從來沒折返過」-> `_yaw_grace` 在重播的**第一個週期**
        #   就是 False。而起點常常接在折返段之後，人把車推到起點時車頭
        #   差 40 度以上很常見 -> 8 次 strike（20 Hz 下只有 0.4 秒）
        #   -> 車子**一步都還沒動就 abort**，訊息卻說「純追蹤修不回來」。
        #   起步視為「剛折返完」，給一樣的寬限。
        last_cusp_t = time.monotonic()
        # 車身外緣硬停的起始時刻（0 = 現在沒有在硬停）。見硬停分支的說明。
        # ★ 2026-10-20：改成「硬停事件」的起始時刻 —— 有遲滯，不再一拍放行就歸零（見 margin_resume_m）
        margin_stop_t = 0.0
        margin_stop_s = 0.0        # 事件開始時的路徑弧長（推進 >= stall_progress 就算恢復）
        margin_stop_n = 0          # 事件內硬停了幾拍（訊息與逐拍紀錄用）
        margin_clear_t = 0.0       # margin 連續高於「門檻 + margin_resume_m」的起始時刻
        prog_t = time.monotonic()
        # 每個路徑點的累計弧長，給進度檢查用（見迴圈裡的說明）
        path_s = [0.0] * len(pts)
        for i in range(1, len(pts)):
            path_s[i] = path_s[i - 1] + math.hypot(pts[i].x - pts[i - 1].x,
                                                   pts[i].y - pts[i - 1].y)
        # ★ 2026-11-03：每個點所在那一段的「段尾弧長」（段尾 = 下一個折返點，最後一段是終點），
        #   給 approach_slow_m 算「離折返點／終點還有多遠」。折返點本身算下一段的起點
        #   （主迴圈走到 pts[i].direction != cur_dir 那一點才換向）。
        seg_end_s = [path_s[-1]] * len(pts)
        _end = path_s[-1]
        for i in range(len(pts) - 2, -1, -1):
            if pts[i + 1].direction != pts[i].direction:
                _end = path_s[i + 1]
            seg_end_s[i] = _end
        prog_s = -1.0
        self._escape_steer = None
        # ★ 2026-08-29 零進展脫困的追蹤狀態（見 escape_stall_max 的說明）
        self._last_escape_dyaw = float("inf")
        self._last_escape_move = float("inf")
        self._escape_stall_count = 0         # 同處零進展的連續次數
        self._escape_force_straight = False  # 下次脫困強制先直線拉開
        move_hist: List[Tuple[float, float, float, float]] = []   # (t, x, y, |指令v|)

        # ★★ 2026-08-25：所有以「秒」為單位的判準改吃**實際量到的**週期 ★★
        #
        # 8/24 把姿態判別從「次數」改成「秒」，理由寫得完全正確：
        #   「週期數這個單位本身就是錯的：它把『要歪多久才算真的歪了』這個
        #     物理問題綁在『這台機器現在跑多快』這個負載問題上。
        #     改成秒之後，頻率是多少都不影響判準。」
        # 但實作寫的是 `yaw_over_sec += self.control_dt` —— control_dt 是
        # **標稱值** 1/20，不是這一圈實際過了多久。所以那個累加器只是
        # 穿著「秒」外衣的次數計數器，它要治的病一個都沒治到。
        #
        # 為什麼標稱值一定不對：這個迴圈是「做完事再 sleep(control_dt)」，
        # 所以實際週期 = 工作時間 + control_dt，**永遠大於** control_dt。
        # 8/24 實測 15.4 Hz -> 週期 0.0649 s -> 工作時間約 15 ms，對得起來。
        # 而工作時間會隨 CPU 負載變動 -> 頻率是浮動的 -> 標稱值錯得也是浮動的。
        _tick_t = time.monotonic()          # 上一圈的時間戳
        _tick_dt = self.control_dt          # 這一圈實際過了多久（第一圈先用標稱值）
        _tick_next = _tick_t + self.control_dt   # 定速迴圈的下一個目標時刻
        _rate_t0, _rate_n, _rate_worst = _tick_t, 0, 0.0

        while rclpy.ok():
            # 這一圈實際過了多久。★ 夾在 3 倍標稱值以內：暫停、等障礙、
            #   折返靜止那些地方會 sleep 好幾秒，不夾的話一圈就把逾時累滿。
            _tick_now = time.monotonic()
            _tick_dt = min(_tick_now - _tick_t, 3.0 * self.control_dt)
            _tick_t = _tick_now
            _rate_n += 1
            if _tick_dt > _rate_worst:
                _rate_worst = _tick_dt
            if _tick_now - _rate_t0 >= 10.0:
                # ★ 把「實際頻率」印進 log。這個數字以前要事後撈 CSV 才算得出來，
                #   而它是判讀所有「持續 N 秒」訊息的前提。
                _hz = _rate_n / (_tick_now - _rate_t0)
                if _hz < 0.85 * (1.0 / self.control_dt):
                    self.get_logger().warning(
                        f"⚠ 控制迴圈只跑到 {_hz:.1f} Hz（設定 "
                        f"{1.0 / self.control_dt:.0f} Hz，最慢一圈 "
                        f"{_rate_worst * 1000:.0f} ms）—— CPU 吃緊，"
                        f"車身外緣硬停的檢查間隔也跟著變長")
                else:
                    self.get_logger().info(
                        f"控制迴圈 {_hz:.1f} Hz（最慢一圈 "
                        f"{_rate_worst * 1000:.0f} ms）")
                _rate_t0, _rate_n, _rate_worst = _tick_now, 0, 0.0

            if goal_handle.is_cancel_requested:
                self._stop()
                goal_handle.canceled()
                result.success = False
                result.message = "已取消"
                return result

            pose = self._robot_pose()
            if pose is None:
                self._stop()
                goal_handle.abort()
                result.success = False
                result.message = "定位遺失（取不到 map -> base_footprint）"
                return result
            x, y, yaw = pose

            # ── 進度 ──
            idx = self._closest_index(pts, x, y, idx)
            goal = pts[-1]
            dist_to_goal = math.hypot(goal.x - x, goal.y - y)
            # 到終點的判定要「索引也走到最後」才算，否則路徑起終點靠近時
            # 一出發就會被判定成已抵達
            if idx >= len(pts) - 3 and dist_to_goal <= self.goal_tol:
                self._stop(5)
                yaw_err0 = abs(norm_angle(goal.yaw - yaw))
                align_note = ""
                # ★ 2026-08-24：位置到了之後再把車頭轉正（見 _align_final_yaw）
                if self.align_enable and yaw_err0 > self.align_yaw_tol:
                    self.get_logger().info(
                        f"位置已到（{dist_to_goal * 100:.0f} cm），"
                        f"朝向還差 {math.degrees(yaw_err0):.1f} 度，開始對齊…")
                    outcome = self._align_final_yaw(goal.yaw)
                    if outcome is not None:
                        yaw_err_new, cyc = outcome
                        align_note = f"（對齊 {cyc} 個來回：{math.degrees(yaw_err0):.0f}→"
                        align_note += f"{math.degrees(abs(yaw_err_new)):.0f} 度）"
                    pose2 = self._robot_pose()
                    if pose2 is not None:
                        x, y, yaw = pose2
                        dist_to_goal = math.hypot(goal.x - x, goal.y - y)
                goal_handle.succeed()
                result.success = True
                result.final_error_m = dist_to_goal
                result.final_yaw_error_deg = math.degrees(abs(norm_angle(goal.yaw - yaw)))
                result.message = (f"已抵達終點，位置誤差 {dist_to_goal * 100:.0f} cm、"
                                  f"朝向誤差 {result.final_yaw_error_deg:.0f} 度{align_note}")
                self.get_logger().info(result.message)
                return result

            # ── ★★ 姿態判別（2026-08-19 新增）★★ ──
            #
            # 位置對、車頭歪，純追蹤只會愈修愈歪 —— 詳見 __init__ 的長註解。
            #
            # ★★ 一個一定要講清楚的陷阱：**倒車時不要把路徑朝向加 π**。
            #   錄製時存的 `pts[i].yaw` 就是「當下車頭朝哪」，倒車那段錄的也是車頭朝向
            #   （車頭朝前、車子往後走，方向資訊存在 `pts[i].direction`）。
            #   所以重播時**不分方向，一律直接比 yaw**。
            #   加 π 會讓倒車段每一個週期都報 180 度誤差、立刻中止。
            _yaw_err = abs(norm_angle(yaw - pts[idx].yaw))
            # ★★ 寬限期要涵蓋**兩種**刻意偏離朝向的動作，缺一個就會誤中止 ★★
            #   (a) 脫困：車子被推開，朝向本來就會亂
            #   (b) 折返（三點轉向）：**車子刻意與路徑成大角度**，這正是三點轉向
            #       的定義。而折返點的處理在本檔更下面（約 2117 行），
            #       姿態判別跑在它**之前** —— 只給脫困寬限的話，
            #       14 個折返的路徑會被反覆中止在每一個轉角。
            _now = time.monotonic()
            _yaw_grace = (
                (self.escape_grace > 0.0 and last_escape_t > 0.0
                 and _now - last_escape_t < self.escape_grace)
                or (last_cusp_t > 0.0 and _now - last_cusp_t < self.cusp_yaw_grace))
            # ★★ 2026-08-20：車子沒在動時不要累計 ★★
            #   停著歪頭不會刮到任何東西。而硬停／等障礙時 _cmd_v_last = 0，
            #   卻可能維持一個大偏航好幾秒 -> 20 Hz 下 0.4 秒就湊滿 8 次 -> 誤中止。
            _yaw_moving = abs(self._cmd_v_last) > 1e-6
            if _yaw_err > self.max_yaw_err and not _yaw_grace and _yaw_moving:
                # 累計的是**時間**不是次數：加上這一個週期實際過了多久。
                # ★ 用 _tick_dt（量到的）不是 self.control_dt（標稱的）——
                #   標稱值會讓這個「秒」退化成次數，見迴圈開頭的長註解。
                yaw_over_sec += _tick_dt
                yaw_strikes += 1
                if yaw_over_sec >= self.yaw_error_secs:
                    self._stop()
                    goal_handle.abort()
                    result.success = False
                    result.message = (
                        f"車頭偏離路徑朝向 {math.degrees(_yaw_err):.0f} 度"
                        f"（上限 {math.degrees(self.max_yaw_err):.0f} 度，"
                        f"持續 {yaw_over_sec:.1f} 秒），已停車。"
                        f"最小迴轉半徑 {self.min_radius_left:.2f} m 大於走廊寬度，"
                        f"純追蹤修不回來，硬跑會刮牆")
                    self.get_logger().error(result.message)
                    return result
            else:
                # ★★ 2026-08-20：25~40 度之間要**衰減**，不是原地不動 ★★
                #   原本只在 <= warn(25 度) 才歸零，25~40 度之間既不加也不減。
                #   yaw 在 45/30 度之間振盪時 strikes 只增不減，最後照樣中止，
                #   而訊息會謊稱「連續 N 次」—— 現場拿那個數字反推會反推錯。
                yaw_strikes = max(0, yaw_strikes - 1)
                yaw_over_sec = max(0.0, yaw_over_sec - _tick_dt)
                if _yaw_err <= self.warn_yaw_err:
                    yaw_strikes = 0
                    yaw_over_sec = 0.0
                    yaw_warned = False
                elif not yaw_warned and not _yaw_grace:
                    yaw_warned = True
                    self.get_logger().warning(
                        f"⚠ 車頭已偏離路徑朝向 {math.degrees(_yaw_err):.0f} 度"
                        f"（{math.degrees(self.warn_yaw_err):.0f} 度警告 / "
                        f"{math.degrees(self.max_yaw_err):.0f} 度中止）")

            # ── 偏離檢查 ──
            #
            # ★★ 2026-08-19：不能用 pts[idx] 算，要對**整條路徑**算 ★★
            #
            # `_closest_index` 刻意只在「目前行進方向的路段」裡找最近點
            # （見它的 docstring —— 那個限制本身是對的，折返路徑會自我交叉，
            # 純 argmin 會讓索引跳過折返動作）。但把同一個 idx 拿來當偏離量
            # 就錯了：折返點多的路徑每段很短，
            #
            #     42 點 ÷ 14 個折返 ≈ 每段 3 個點 ≈ 0.45 m
            #
            # 車子在 0.45 m 的路段裡做調姿動作，離「那一段的三個點」很容易就
            # 超過 0.60 m —— 即使它其實正貼著下一段的路徑。
            # 8/19 實測：14 折返的路徑連續四趟都在 60~61 cm 中止，
            # 而同時 costmap 顯示車子中心成本只有 38、兩側各有 0.5 m。
            #
            # 所以拆成兩件事：**追蹤**仍用受限的 idx（維持折返偵測正確），
            # **「我是不是迷路了」**對整條路徑取最小距離。
            # 後者才是這個檢查真正想問的問題（訊息本身寫的就是「定位跑掉或車子被推動」）。
            # ★ 2026-08-19（筆電端）在上面那個修正之上再加兩件事：
            #   (a) 只在 idx 附近的視窗裡找，不掃整條路徑。
            #       整條路徑取 min 有一個安全漏洞：走廊是來回的，
            #       車子跑到**對向那條腿**上時離「某個點」仍然很近，
            #       於是「我是不是迷路了」這個檢查會靜默通過。
            #       視窗 60 點 ≈ 9 m，足以涵蓋十幾個折返段，
            #       但擋得住「整條路徑對折」那種誤判。
            #   (b) 先比平方距離、最後才開一次根號。
            #       這段每個控制週期都跑，624 點的教導路徑原本是
            #       每秒上萬次 hypot()，而 ASR 的 RTF 餘裕只有 24%。
            if self.xte_window > 0:
                _lo = max(0, idx - self.xte_window)
                _hi = min(len(pts), idx + self.xte_window + 1)
            else:
                _lo, _hi = 0, len(pts)
            if self._xte_seg:
                # ★ 2026-10-24：到線段的距離，不是到最近的點（見 xte_segment）
                xte = self._xte_to_segments(pts, _lo, _hi, x, y)
            else:
                xte = math.sqrt(min((p.x - x) ** 2 + (p.y - y) ** 2 for p in pts[_lo:_hi]))
            in_grace = (self.escape_grace > 0.0 and last_escape_t > 0.0
                        and time.monotonic() - last_escape_t < self.escape_grace)
            if xte > self.max_xte and not in_grace:
                self._stop()
                goal_handle.abort()
                result.success = False
                # ★ 剛脫困過就別把帳算到定位頭上 —— 那時候車子是被**我們自己**
                #   移開的。訊息講錯會讓現場往「重新定位」的方向排查，白花時間。
                recent_escape = (last_escape_t > 0.0
                                 and time.monotonic() - last_escape_t < self.escape_grace * 2.0)
                why = ("脫困把車子移開後追不回原路徑，需要重新規劃"
                       if recent_escape else "可能是定位跑掉或車子被推動")
                result.message = (f"偏離路徑 {xte * 100:.0f} cm 超過上限 "
                                  f"{self.max_xte * 100:.0f} cm，已停車。{why}")
                self.get_logger().warn(result.message)
                return result

            # ── 進度檢查：索引沒前進就當卡住 ──
            #
            # 不看狀態、只看有沒有在前進。頂到牆的時候淨空可能還沒低到
            # stop 門檻（狀態是 slowing 而不是 waiting），車子會用 30% 速度
            # 一直頂著，輪子打滑、位姿漂移，直到偏離上限才被攔下。
            # ★ 用「沿路徑走了多遠」而不是「索引變了沒」（2026-08-04）★
            #
            # 索引數是壞的進度指標，因為它跟點距綁在一起：
            #   教導路徑點距 5 cm  -> slowing 時 (30% 速度 ≈ 0.03 m/s) 1.7 秒走一格
            #   規劃路徑點距 15 cm -> 同樣情況要 5.0 秒走一格
            # 而 no_progress_sec 就是 5.0。實測 path_3d85e56c550d：
            # 障礙早就過了、車子也在動，卻每 5 秒誤判一次卡住，
            # 10 次脫困全部用在「正常但慢」的路段上，最後放棄在 25/51。
            # 同一個門檻換條路徑就變成永久誤觸發。
            #
            # 改量實際弧長：走不到 stuck_min_advance 才算卡住，與點距無關。
            # ★ 2026-08-06：判準改成「有下指令卻沒動」，不再看路徑推進速率 ★
            #
            # 前兩版都在量「沿路徑前進得多快」，那是**行進速率**，不是卡住：
            #   v1 看索引變化   -> 被點距背叛（5 cm vs 15 cm 差三倍）
            #   v2 看弧長推進   -> 點距無關了，但**慢仍然會被當成卡住**
            # 實測 path_2fb1081910d7：走廊裡前方淨空長期低於 obs_slow，
            # 速度被壓到 30%（0.03 m/s），第一次觸發脫困時偏離只有 3~6 cm
            # 而且很穩定——車子沒卡住，只是慢。結果 78% 的時間在脫困。
            #
            # 卡住的定義是**指令與實際脫節**：有下速度指令、車子卻沒動。
            # 慢慢開不是卡住。位移取自 map -> base_footprint（AMCL 修正過的
            # 對地位姿），不是輪速——輪子打滑時輪速會謊報「有在動」，
            # 而打滑正是我們見過的卡住模式之一。
            now_t = time.monotonic()
            move_hist.append((now_t, x, y, abs(self._cmd_v_last)))
            while move_hist and now_t - move_hist[0][0] > self.no_progress:
                move_hist.pop(0)
            stuck_now = False

            # ★★★ 2026-08-25：collision_monitor 正在煞車時，三個判準全部關掉 ★★★
            #
            # 被安全機制煞停**不是**卡住。而這裡的三個判準都會把它當成卡住：
            #   判準一「有下指令卻沒動」—— _cmd_v_last 記的是鏈路縮放**之前**
            #     的值（_publish_cmd :2100），縮放發生在下游，本節點看不到。
            #     所以防撞把 0.10 壓到 0.03（低於死區 0.085）時，
            #     這裡看到的仍是「指令 0.10、實際 0」。
            #   判準二「掃描沒變」—— 車子確實沒動，掃描確實沒變。
            #   判準三「索引沒推進」—— 同上。
            # 三個一起成立，而且成立得**非常快**。
            #
            # 後果是一個閉合迴路：煞停 -> 誤判卡住 -> _do_escape ->
            # _escape_bypass = True -> 直接發 /cmd_vel 繞過 collision_monitor
            # -> 朝著它剛判定會撞的方向硬推。
            #
            # 正確的出口不是脫困，而是「等障礙移開」那條路徑（下方的 blocked
            # 分支），它有逾時、有明確訊息、而且不會繞過任何東西。
            _cm_braking = self._safety_braking()
            if _cm_braking and not self._cm_warned:
                self._cm_warned = True
                self.get_logger().info(
                    f"防撞正在煞車（{self._cm_polygon or '未具名多邊形'}），"
                    f"暫停卡住判定 —— 被煞停不是卡住")
            elif not _cm_braking:
                self._cm_warned = False
            if _cm_braking:
                # ★ 2026-10-01：煞車期間把三個判準的觀察窗一起歸零，不只是「暫停」。
                #   只暫停的話，煞車一結束（切到 PolygonSlow）第一個週期就拿
                #   「含煞車期間」的 no_progress 秒窗來判 —— 那段車子當然沒動 ->
                #   立刻判定卡住。人站在車前時防撞會在 APPROACH 與 PolygonSlow 之間切換，
                #   每切一次就是一次誤判的機會。歸零後要在**沒有煞車**的情況下
                #   重新累積滿 no_progress 秒才算卡住。
                move_hist.clear()
                sig_hist.clear()
                prog_t = now_t
            # ★★ 2026-10-08：煞太久不是「被煞停」，是「被擋住」（理由見 cm_brake_wait_sec）★★
            if self._brake_update(brake_st, _cm_braking, x, y, now_t):
                self.get_logger().warn(
                    f"防撞已煞車超過 {self.cm_brake_wait:.0f} 秒、車子沒動 —— 前方被擋住，"
                    f"改走「停車等待／分類障礙／脫困」流程（有逾時，不會一直卡著）")

            if (not _cm_braking) and len(move_hist) >= 2 \
                    and now_t - move_hist[0][0] >= self.no_progress * 0.8:
                span = now_t - move_hist[0][0]
                actual = math.hypot(x - move_hist[0][1], y - move_hist[0][2]) / max(1e-3, span)
                want = sum(h[3] for h in move_hist) / len(move_hist)
                # 有明確下指令，而實際速率不到指令的 stuck_speed_ratio
                stuck_now = (want > 0.02 and actual < self.stuck_speed_ratio * want)

            # ★ 2026-08-10 第三個判準：掃描沒變 = 車子真的沒動（打滑偵測）★
            #
            # 前兩個判準都建立在位姿上，而走廊裡位姿會被打滑的里程計拖著跑
            # （AMCL 沿長軸沒有分辨力，擋不住這個謊）。詳見 _scan_signature。
            # 這一條完全不看位姿，只問「雷射看到的世界有沒有變」。
            if not stuck_now and not _cm_braking and self.scan_still_m > 0:
                sig = self._scan_signature()
                if sig is not None:
                    sig_hist.append((now_t, sig))
                    while sig_hist and now_t - sig_hist[0][0] > self.no_progress:
                        sig_hist.pop(0)
                    if len(sig_hist) >= 2 and now_t - sig_hist[0][0] >= self.no_progress * 0.8:
                        d = self._sig_diff(sig_hist[0][1], sig)
                        want_v = sum(h[3] for h in move_hist) / max(1, len(move_hist))
                        if d is not None and want_v > 0.02 and d < self.scan_still_m:
                            self.get_logger().warn(
                                f"掃描 {now_t - sig_hist[0][0]:.1f} 秒內中位數只變了 {d*100:.1f} cm"
                                f"（門檻 {self.scan_still_m*100:.0f} cm），"
                                f"但一直在下指令（平均 {want_v:.2f} m/s）"
                                f" —— 判定輪子在打滑，車子其實沒動")
                            stuck_now = True

            # ★ 2026-08-10 補上第二個判準：「有在動，但沿路徑沒有推進」。
            #
            # 上面那個判準只問「有下指令卻沒動」。它治好了 v2 的誤觸發
            # （慢被當成卡住，78% -> 0%），但**也失去了偵測打轉/貼牆的能力** ——
            # 車子左右擺盪時實際位移跟得上指令，判準就認為它沒卡住。
            #
            # 2026-08-10 大廳→起點 實測：300 秒走到 47/48（最後一點），
            # 然後在 idx 47 原地擺盪 **116 秒**，偏離從 0 長到 60 cm 觸及上限中止，
            # 全程 `escaping` 只有 2 筆 —— 脫困根本沒被叫到。
            #
            # 兩個判準的症狀不同，缺一不可：
            #   有下指令卻沒動   -> 楔住（防撞死鎖那種）
            #   有在動但索引不動 -> 打轉、貼牆擺盪（這一種）
            #
            # 這裡用弧長而不是索引：索引會被點距背叛（v1 的教訓，5 cm 與 15 cm
            # 點距差三倍），弧長與點距無關。門檻取 stall_progress_m，
            # 預設 0.10 m —— 比 no_progress_sec 內正常前進距離小一個量級
            # （0.03 m/s × 5 s = 0.15 m），慢慢開不會誤判。
            # ★★ 2026-08-24：硬停期間不能讓這條判準把脫困叫起來 ★★
            #
            # 三個卡住判準裡，前兩個都有 `want > 0.02` 門檻，而硬停時
            # `_stop()` 會把 `_cmd_v_last` 歸零 -> want = 0 -> 兩個都擋得住。
            # **只有這一條沒有門檻**，而它偏偏是唯一在硬停狀態下仍會成立的
            # （車子確實沒有推進，計時器確實會滿）。
            #
            # 後果有安全含意：硬停的意思是「行進方向 6 cm 內有東西」，
            # 而 no_progress 秒之後系統決定**朝那個方向推** ——
            # 脫困會 `_escape_bypass = True` **繞過 collision_monitor**，
            # 而且 `_do_escape` / `_escape_legs` / `_do_escape_inner`
            # 都不呼叫 `_body_margin`。8/24 實測「脫困了 4 次才 abort」。
            #
            # ★ 8/20 修好了這條判準的死碼（prog_t 每週期歸零），
            #   等於同時把這條危險路徑打開了 —— 修好一個 bug 讓另一個變得可達。
            #
            # 硬停自己已經有逾時 -> abort（見下方硬停分支），那才是對的出口：
            # 障礙移開就恢復，不移開就講清楚請人工介入，而不是硬推過去。
            # `margin_stop_t` 在上一個週期的硬停分支設定，這裡讀到的是
            # 「上一輪是不是還在硬停」，正是需要的資訊。
            # ★ 2026-10-20：現在它代表「硬停事件還沒解除」（有遲滯），不再是「上一拍有沒有硬停」——
            #   10/20 逐拍交錯時，舊語意讓這道守門每放行一拍就打開一次。判準一、二見下方的同類守門。
            if not stuck_now and not _cm_braking \
                    and self.stall_progress > 0 and margin_stop_t <= 0.0:
                if path_s[idx] - prog_s < self.stall_progress:
                    if now_t - prog_t > self.no_progress:
                        stuck_now = True        # 有在動，但這段時間幾乎沒往前
                else:
                    prog_s = path_s[idx]        # 有實質推進，重新計起
                    prog_t = now_t

            # ★ 2026-10-08：正在等「新障礙（人）」移開時，卡住判定不插手 ——
            #   否則 no_progress 5 秒就脫困，而脫困會繞過防撞，人就站在車前。
            #   ★ 同日獨立審查補洞：光把 stuck_now 壓成 False 不夠。等待期間沒人更新
            #   prog_t／prog_s／move_hist，而 new_obstacle_wait(8 s) > no_progress(5 s)：
            #   人在第 5~8 秒走開的那一圈 wait_started 歸零、這道守衛失效，下一圈
            #   判準三（沒有 want 門檻）立刻成立 -> 「判定卡住」-> 脫困（繞過防撞）。
            #   所以等待期間**每一圈**把觀察窗歸零：人一走，要在「沒被擋」的狀態下
            #   重新累積滿 no_progress 秒才可能判卡住（只會讓判定更晚，不會讓車多走一步）。
            if blocker_new and wait_started != 0.0:
                stuck_now = False
                prog_t = now_t
                prog_s = path_s[idx]
                move_hist.clear()
                sig_hist.clear()

            # ★★ 2026-10-20：硬停事件（含遲滯的「待解除」期）期間，三個判準都不叫脫困 ★★
            #   理由與 8/24 給判準三的守門相同：硬停 = 行進方向 6 cm 內有東西，該走硬停自己的
            #   逾時出口（分類 -> 交回導航層重新規劃），不是脫困（脫困繞過防撞、也不看 _body_margin）。
            #   8/24 只擋判準三，因為判準一、二「有 want > 0.02 門檻、硬停時 _cmd_v_last = 0」——
            #   那只在**連續**硬停時成立。10/20 硬停與放行逐拍交錯，放行那幾拍照樣下 0.10 的指令，
            #   視窗平均 want 仍 > 0.02；14:52:59 判定卡住 -> 兩輪脫困（共 6 段，有量到的 4 段各移
            #   0.61~0.71 m）把車帶離路徑約 1.2 m、車頭差 109 度，最後楔在右牆（右 0.02 m、前後都不通）止損。
            #   觀察窗一起歸零（同上面兩段的作法）：事件解除後要在沒被擋的情況下重新累積滿 no_progress 秒。
            #   ★ 最後 3 點不擋：那裡的卡住分支本來就不脫困，而是「放寬容差收下／講清楚失敗」，要保留。
            if self.margin_block_suppress_stuck and margin_stop_t > 0.0 and idx < len(pts) - 3:
                stuck_now = False
                prog_t = now_t
                prog_s = path_s[idx]
                move_hist.clear()
                sig_hist.clear()

            if not stuck_now:
                prog_idx = idx
                # ★★ 2026-08-20：只有真的有推進才重設計時 ★★
                #   原本無條件 `prog_t = now_t`，但「沒推進、但還沒滿
                #   no_progress 秒」時 stuck_now 仍是 False -> 也會走到這裡
                #   -> prog_t 每個週期歸零 -> `now_t - prog_t` 永遠只有一個
                #   控制週期 -> 上面那條「有在動但沒推進」的判準**永遠不成立**。
                #   那條判準從 8/10 加進來到現在一次都沒觸發過。
                if self.stall_progress <= 0 or path_s[idx] - prog_s >= self.stall_progress:
                    prog_s = path_s[idx]
                    prog_t = now_t
                    # ★★ 2026-08-31 修正（T-NEW）：這兩行原本在 if 的**外層** ★★
                    #
                    #   脫困結束後的第一個控制週期**必然**判成「沒卡住」——
                    #   成功出口與失敗出口都會重設 prog_t、清空 move_hist/sig_hist，
                    #   於是三個卡住判準（指令vs實際、掃描簽章、弧長推進）全部不成立。
                    #   計數在外層歸零 -> 每次脫困後都被清掉 -> escape_stall_max
                    #   **永遠到不了**，_escape_force_straight 也活不過一個週期。
                    #   結果是 8/29 新增的「零進展止損 + 強制直線拉開」在卡住分支
                    #   是不可達的死碼 —— 而 8/29 記錄的病症正是「同一索引脫困 9 次」，
                    #   止損就是為那個場景寫的，卻恰好在那個場景失效。
                    #   把歸零綁進「真的推進了 stall_progress」才有意義。
                    #   ★ 自限性：脫困若真的有效，_escape_stalled 內部就會把計數歸零；
                    #     只有連續兩次「轉 <8 度且移 <0.10 m」才會止損。
                    #   ★ 到校第一趟重播要盯這行 log：「脫困零進展…第 N/2 次」
                    self._escape_stall_count = 0
                    self._escape_force_straight = False
                self._escape_steer = None      # 真的在動，下次卡住重新判斷轉向
            elif time.monotonic() - prog_t > self.no_progress:
                # ★★ 2026-08-24：終點附近不要脫困 ★★
                #
                # 8/24 實測：起點->大廳 那趟在**最後一點（45/46）**卡住，
                # 連做 7 次脫困、每次轉約 35 度，累計轉了 280 度以上，
                # 最後因為某次脫困碰巧把位置甩進 12 cm 容差內而判定「成功」，
                # 但 `final_yaw_error_deg` 是 **86 度**。
                #
                # 為什麼會卡在最後一點：那條路徑的最後一段要在 0.14 m 之內
                # 把車頭從 -79 度轉到 -56 度（23 度）。最小迴轉半徑 0.95 m
                # 轉 23 度需要走 0.95 x 0.40 = 0.38 m —— **路徑在它自己的終點
                # 就是不可行的**，脫困再多次也做不到。
                #
                # ★ 而且代價是複利的：來回路線裡「上一段的結束朝向就是下一段的
                #   起始朝向」。那 86 度直接害下一趟（大廳->起點，48/50 都是
                #   倒車點）從一個差 60~110 度的姿態開始，脫困每次都「轉了
                #   +0 度就停」，10 次全滅。
                #
                # 所以在最後幾點只有兩條路：位置夠近就收下，不夠近就講清楚為什麼
                # 失敗 —— 就是不要用脫困把朝向愈轉愈歪。
                if idx >= len(pts) - 3:
                    self._stop(5)
                    if dist_to_goal <= self.goal_tol * self.goal_relax:
                        # 推不動也一樣值得把車頭轉正 —— 下一段路要從這個朝向開始
                        if self.align_enable:
                            self._align_final_yaw(pts[-1].yaw)
                            pose2 = self._robot_pose()
                            if pose2 is not None:
                                x, y, yaw = pose2
                                dist_to_goal = math.hypot(
                                    pts[-1].x - x, pts[-1].y - y)
                        goal_handle.succeed()
                        result.success = True
                        result.final_error_m = dist_to_goal
                        result.final_yaw_error_deg = math.degrees(
                            abs(norm_angle(pts[-1].yaw - yaw)))
                        result.message = (
                            f"已抵達終點（終點段推不動，以放寬容差收下）："
                            f"位置誤差 {dist_to_goal * 100:.0f} cm、"
                            f"朝向誤差 {result.final_yaw_error_deg:.0f} 度")
                        self.get_logger().info(result.message)
                        return result
                    goal_handle.abort()
                    result.success = False
                    result.final_error_m = dist_to_goal
                    result.message = (
                        f"停在終點前 {dist_to_goal * 100:.0f} cm 推不動"
                        f"（放寬容差 {self.goal_tol * self.goal_relax * 100:.0f} cm 仍不夠）。"
                        f"★ 終點段很可能超出最小迴轉半徑做得到的範圍，"
                        f"不是控制器沒調好 —— 請重錄這條路徑的最後一段。")
                    self.get_logger().warn(result.message)
                    return result

                if self._stall_site_exhausted(stall_site, idx):
                    self._stop()
                    goal_handle.abort()
                    result.success = False
                    result.message = self._stall_site_msg(stall_site, idx, len(pts))
                    self.get_logger().warn(result.message)
                    return result

                if escapes < self.max_escapes:
                    escapes += 1
                    self.get_logger().warn(
                        f"有下速度指令但車子沒動（實際 < 指令的 "
                        f"{self.stuck_speed_ratio*100:.0f}%）已 {self.no_progress:.0f} 秒，"
                        f"索引 {idx}/{len(pts)}（或有在動但推進 < "
                        f"{self.stall_progress:.2f} m），判定卡住，"
                        f"嘗試脫困（第 {escapes}/{self.max_escapes} 次）")
                    self._stop(3)
                    _esc_ok = self._do_escape(pts, idx, cur_dir, goal_handle, escapes)
                    # ★ 2026-08-29：零進展要升級、要止損（見 _escape_stalled）
                    if self._escape_stalled(idx, goal_handle.is_cancel_requested):
                        self._stop()
                        goal_handle.abort()
                        result.success = False
                        result.message = (
                            f"卡在第 {idx}/{len(pts)} 點，連續 "
                            f"{self._escape_stall_count} 次脫困零進展（含直線拉開），"
                            f"已止損放棄。★ 繼續脫困只會把定位愈轉愈爛 —— "
                            f"請人工移車，或檢查這一段路徑是否超出最小迴轉半徑")
                        self.get_logger().warn(result.message)
                        return result
                    if _esc_ok:
                        last_escape_t = time.monotonic()   # 開始偏離寬限期
                        prog_t = time.monotonic()
                        avoid_offset = 0.0
                        wait_started = 0.0
                        state = "following"
                        move_hist.clear()   # 脫困期間主迴圈沒跑，視窗裡是舊樣本
                        sig_hist.clear()
                        continue
                    prog_t = time.monotonic()      # 退不動也重計時，讓它再試
                    move_hist.clear()
                    sig_hist.clear()
                    # ★ 2026-08-31 新增（T-10 旁證）：這條失敗 fall-through 少了
                    #   continue，於是會繼續跑完本輪迴圈、在下面發出一筆非零速度。
                    #   使用者按下取消時剛好在脫困中的話，車子會多動一個控制週期
                    #   才停。對照組：阻擋分支的 fall-through 本來就有 continue。
                    continue
                else:
                    self._stop()
                    goal_handle.abort()
                    result.success = False
                    result.message = (f"卡在第 {idx}/{len(pts)} 點，"
                                      f"脫困 {escapes} 次都無效，已放棄")
                    self.get_logger().warn(result.message)
                    return result

            # ── 折返點：先停穩再換方向 ──
            if pts[idx].direction != cur_dir:
                self._stop(5)
                was = "前進" if cur_dir > 0 else "後退"
                now_dir = "前進" if pts[idx].direction > 0 else "後退"
                self.get_logger().info(f"折返點：{was} -> {now_dir}")
                time.sleep(self.cusp_pause)
                cur_dir = pts[idx].direction
                last_cusp_t = time.monotonic()   # 開始姿態判別寬限期（三點轉向會刻意歪）
                move_hist.clear()   # 折返是刻意停車，不是卡住
                sig_hist.clear()
                continue

            # ── 障礙 ──
            #
            # ★ 2026-08-04：改用弧線淨空，不再用「沿車頭的直帶」★
            #
            # 直帶檢查在窄走廊裡會把**側牆**當成正前方障礙：車身一斜，
            # 牆就落進 ±0.22 m 的帶子裡。8/3 算過「車頭偏 35 度以上會中招」，
            # 但那是 0.967 m 的走廊；實測 0.84 m 的走廊**只要歪 19 度就中招**。
            #
            # 實測（path_2fb1081910d7，逐筆 CSV）：車子與走廊軸線差 19 度，
            # 直帶量到「後方 0.60 m 有障礙」，那個點在車體 (-0.60,+0.22)
            # ——正好卡在帶子邊緣，地圖座標 (+2.71,+1.14) 是走廊中段的側牆。
            # 後果：永遠 slowing (30% 速度) -> 走一格 4.7 秒 -> 誤判卡住
            # -> 脫困把車轉得更斜 -> 更容易誤判。78% 的時間在脫困。
            #
            # `_arc_clearance` 沿「接下來實際會走的弧線」取樣車身矩形，
            # 車子斜著走時檢查的就是斜著的那條路。它本來只用在脫困裡。
            #
            # 先算一次純追蹤的曲率當預覽（下面真正下指令時會用當時的速度
            # 重算）。
            #
            # ★★ 2026-08-24：這裡也要補軸距，否則預覽與指令是**兩個不同的
            #    目標點** ★★
            #
            # 8/20 只在下面「真正下指令」那處補了 `ld += axle_spacing`，
            # 這裡漏掉了 —— 但兩處都用 `_track_ref()`，而它在倒車時回傳的是
            # **前軸**。於是倒車時：
            #     指令端  ld = 0.42 + 0.322 = 0.742  -> 有效前視 0.42
            #     預覽端  ld = 0.42              -> 有效前視 **0.098**
            # 純追蹤增益是 2/ld²，0.098 對 0.42 等於增益差 **18 倍**。
            #
            # 後果：`preview_curv` 送進 `_arc_clearance_robust` 之後，
            # 掃的是一條半徑小很多的假弧 —— 車子實際會走的是大彎，
            # 系統卻拿小彎去比對障礙，於是**一直誤判前方被擋** ->
            # 減速/停 -> 判定卡住 -> 脫困 -> 姿態愈轉愈歪 -> 撞牆。
            # 使用者回報的「倒車不準、一直跑掉姿態、回原點每次都撞牆」
            # 就是這個。
            #
            # ★ 舊註解說「兩者的曲率一致——曲率只跟目標點幾何有關」：
            #   那句話只在兩邊用**同一個 ld** 時才成立。補上之後才真的一致。
            _pv_ld = max(self.la_min, min(self.la_max,
                (self.la_k * abs(self.follow_speed if cur_dir > 0 else self.reverse_speed)
                 + self.la_min) * (self.la_rev_scale if cur_dir < 0 else 1.0)))
            if cur_dir < 0 and self.rev_front_axle:
                _pv_ld = self.la_rev_ahead + self.axle_spacing
            _rx, _ry = self._track_ref(pose, cur_dir)
            # ★ 2026-10-24：橫向誤差積分的修正量（見 xte_integral）。增益用標稱速度的前視算，
            #   減速時 L_d 變短也不會讓積分增益跟著跳；預覽與下指令用同一個值（積分在下完指令後才更新）。
            _xi_ki = (2.0 / (_pv_ld * _pv_ld)) / self._xi_dist
            _xi_curv = -_xi_ki * xi[cur_dir] if self._xi_on else 0.0
            _pv_i, _pv_tgt = self._pick_target(pts, idx, _rx, _ry, _pv_ld)
            _pv_v, _pv_w = self._pure_pursuit(pose, _pv_tgt, cur_dir, 1.0, avoid_offset, _xi_curv)
            preview_curv = (_pv_w / abs(_pv_v)) if abs(_pv_v) > 1e-6 else 0.0
            # ★ 往前看的距離必須**大於**拿來比的門檻 ★
            # 第一版寫成 max_dist=self.obs_slow（1.20），但門檻是
            # slow_d = obs_slow - bumper = 1.11 —— 回傳值上限 1.20、
            # 「算清空」要 > 1.11，可用區間只有 9 公分，於是幾乎永遠 slowing。
            # 實測（path_07068062ebc0）686 筆裡 following 只有 1 筆。
            # 多看 0.30 m，讓「真的清空」有機會成立。
            # ★★ 2026-08-19：先做「不預測」的車身外緣檢查 ★★
            #
            # 這一段要在 _arc_clearance 之前，因為它擋的是不同的失效模式：
            #   _arc_clearance  預測「照這條弧線走會不會撞」 -> 會因預測失準而漏
            #   _body_margin    量「現在車身離障礙多遠」     -> 已經貼上去就一定抓到
            #
            # ★ 倒車時特別重要：車尾只在原點後 0.09 m、車頭有 0.40 m，
            #   同樣的預測誤差倒車會先撞。而且阿克曼打方向時車頭會外甩，
            #   `any_margin` 就是為了抓「轉彎時前角刮到側牆」這種側向接觸。
            # 實際走出來的曲率 = Δyaw / Δs（不必訂 odom，位姿每個週期都有）。
            # ★ 只在真的有移動時更新：靜止時 Δs≈0，除下去會爆出巨大的假曲率。
            # ★★ 2026-08-20：實測曲率要有基線下限、物理箝制與時效 ★★
            #
            # 原本基線只要 1 cm。但本檔 feasibility_window_m 的註解自己寫過：
            # 「教導路徑點距 5 cm，單點對的朝向差被 AMCL 的 yaw 抖動主導，
            #   會把雜訊誤判成緊彎」——1 cm 比那個還小 5 倍，同一個病。
            #
            # 更糟的是 prev_pose_for_curv 只在 _ds > 門檻時更新，也從不
            # 因折返／脫困而重置。脫困三點轉向累計轉 68 度、淨位移可能只有
            # 5 cm -> curv_meas = 1.19/0.05 = 23.8 /m（R = 4 cm），
            # 而物理極限只有 1.33 /m（R = 0.75 m）。
            # _arc_clearance_robust 取三者**最小**，垃圾值一定勝出 ->
            # 沿 R=4 cm 的假弧掃描 -> 立刻誤判前方阻擋 -> 等 4 秒 -> 脫困
            # -> 又轉一次 -> 迴圈。這與 8/03「78% 時間在脫困」是同型症狀。
            _CURV_MAX = 1.0 / 0.75          # 廠商韌體最小迴轉半徑 0.750 m
            if prev_pose_for_curv is not None:
                _px, _py, _pyaw, _pt_t = prev_pose_for_curv
                _ds = math.hypot(x - _px, y - _py)
                if time.monotonic() - _pt_t > 2.0:
                    # 太久沒更新（停著等障礙、硬停）-> 分子會是整段時間的
                    # yaw 漂移，整個丟掉重來
                    curv_meas = None
                    prev_pose_for_curv = (x, y, yaw, time.monotonic())
                elif _ds > 0.10:            # 與 feasibility_window_m 對齊
                    _k = norm_angle(yaw - _pyaw) / _ds
                    curv_meas = max(-_CURV_MAX, min(_CURV_MAX, _k))
                    prev_pose_for_curv = (x, y, yaw, time.monotonic())
            else:
                prev_pose_for_curv = (x, y, yaw, time.monotonic())

            dir_margin, any_margin = self._body_margin(cur_dir)
            # ★★ 2026-08-20：只有「行進方向」那一側可以煞停 ★★
            #
            # 原本是 min(dir_margin, any_margin)，但 `any_margin` 是點到車身
            # 矩形的距離，在走廊裡就等於**側向空隙** —— 而本專案自己記錄的
            # 實測側向空隙是 0.03 / 0.07 / 0.20 m（見 _pick_avoid_offset 與
            # wall_keepout_m 的註解），三筆有兩筆低於門檻 0.12。
            # `wall_keepout_m = 0.25` 的存在本身就宣告「設計上預期在
            # 0~0.25 m 側向空隙下運行」，門口三點轉向更是貼到幾公分。
            # 拿它當煞停條件 = 一進走廊就永久停住。
            #
            # 側向的風險（轉彎外甩刮擦）真實存在，但那是**警告**該做的事，
            # 不是煞停 —— 側向貼牆時繼續前進是安全的，往牆的方向轉才不是，
            # 而「往哪個方向轉」已經由 _arc_clearance_robust 掃過了。
            # ★★ 2026-08-24：節流用自己的計數器 ★★
            #   原本寫 `self._margin_stops % 40 == 0`，但 `_margin_stops`
            #   **只在下面的硬停分支才 +1**。正常貼牆時（側向不足、行進方向沒事）
            #   它一直停在 0 -> `0 % 40 == 0` 恆真 -> 以實測 15.4 Hz 洗 log，
            #   而洗掉的正是同一趟裡真正該看的訊息。
            #   ★ 這是一個 bug class：拿「別的路徑才會遞增的計數器」做節流。
            if any_margin <= self.body_margin_stop:
                self._side_warns += 1
                if self._side_warns % 40 == 1:
                    self.get_logger().warning(
                        f"⚠ 車身側面只剩 {any_margin * 100:.0f} cm"
                        f"（轉彎外甩風險，僅警告不煞停；第 {self._side_warns} 次）")
            else:
                self._side_warns = 0
            _hard_stop = dir_margin <= self.body_margin_stop
            if _hard_stop:
                self._stop()
                self._margin_stops += 1
                if margin_stop_t <= 0.0:
                    margin_stop_t = time.monotonic()
                    margin_stop_s = path_s[idx]
                    margin_stop_n = 0
                margin_stop_n += 1
                margin_clear_t = 0.0
                if self._margin_stops % 20 == 1:
                    self.get_logger().warning(
                        f"⚠ 行進方向車身外緣只剩 {dir_margin * 100:.0f} cm"
                        f"（門檻 {self.body_margin_stop * 100:.0f} cm），"
                        f"已煞停（累計 {self._margin_stops} 次；這次事件 "
                        f"{time.monotonic() - margin_stop_t:.0f} 秒、{margin_stop_n} 次）")
            elif margin_stop_t > 0.0:
                # ★★ 2026-10-20：放行一拍不等於恢復（遲滯，見 margin_resume_m 的說明）★★
                margin_clear_t, _why_rel = self._margin_release(
                    time.monotonic(), margin_clear_t, dir_margin, self.body_margin_stop,
                    self.margin_resume_m, self.margin_resume_sec,
                    path_s[idx] - margin_stop_s, self.stall_progress)
                if _why_rel:
                    self.get_logger().info(
                        f"車身外緣硬停解除（{_why_rel}；這次事件 "
                        f"{time.monotonic() - margin_stop_t:.1f} 秒、硬停 {margin_stop_n} 次）")
                    margin_stop_t, margin_clear_t, margin_stop_n = 0.0, 0.0, 0
            self._trace_row(
                time.time(), time.monotonic() - self._trace_t0, idx, len(pts), cur_dir, x, y,
                math.degrees(yaw), dir_margin, any_margin, int(_hard_stop),
                (time.monotonic() - margin_stop_t) if margin_stop_t > 0.0 else 0.0,
                margin_stop_n, (path_s[idx] - margin_stop_s) if margin_stop_t > 0.0 else 0.0,
                int(_cm_braking), state, self._cmd_v_last, xte)
            if margin_stop_t > 0.0:
                # ★★ 2026-08-20：硬停必須自己管逾時，不能指望卡住偵測 ★★
                #
                # 原本這裡寫「下面既有的卡住偵測會在 stuck_timeout 之後接手」。
                # 那是錯的，而且錯得很貴：
                #   1. 卡住偵測在**上面**（本函式較早的位置），`continue`
                #      根本走不到「下面」
                #   2. 三個判準全部要求 `want > 0.02`，而 `_stop()` 會把
                #      `_cmd_v_last` 歸零 -> move_hist 全是 0 -> want = 0
                #      -> 三個判準**全部失效**
                #   3. 第三個判準（有在動但沒推進）本身是死碼：
                #      `if not stuck_now:` 每個週期都把 prog_t 歸零（已一併修）
                # 結果是硬停之後永遠不 abort、不脫困，一路掛到 HMI 端
                # 300 秒 client timeout，訊息顯示「等待結果逾時」——
                # 把現場指向動作伺服器，而真因在這裡。
                # ★ 2026-10-20：逾時改看「硬停事件」多久（含事件中沒硬停的那幾拍），
                #   不再要求連續硬停 —— 見 margin_resume_m 的說明。
                if time.monotonic() - margin_stop_t > self.margin_stop_timeout:
                    self._stop()
                    # ★ 2026-10-08 獨立審查：貼到 6 cm 內的也可能是人（走到車子旁邊、伸手），
                    #   而這個分支在下方「障礙分類」之前就 continue，永遠分不出新障礙：
                    #   以一般失敗中止 -> navigation_action 計一次重試、還先呼叫 /unwedge 推車。
                    #   所以逾時要中止之前先分類一次：是新障礙就用 [新障礙] 開頭的訊息交回導航層
                    #   （不計重試、不推車，改等通道淨空）。分類失敗或判斷不了，維持原訊息。
                    _new_blk, _why_blk = None, ""
                    try:
                        _clr_blk = self._arc_clearance_robust(
                            cur_dir, preview_curv, curv_meas, max_dist=self.obs_slow + 0.30)
                        _new_blk, _why_blk = self._classify_blocker(
                            cur_dir, preview_curv, _clr_blk)
                    except Exception as e:  # noqa: BLE001 —— 分類是加分項，不能讓它擋住中止
                        self.get_logger().debug(f"硬停分類失敗（維持一般失敗訊息）：{e}")
                    goal_handle.abort()
                    result.success = False
                    if _new_blk:
                        self._new_obstacle_mono = time.monotonic()
                        result.message = (
                            f"{NEW_OBSTACLE_TAG} 車身外緣被地圖上沒有的障礙貼住"
                            f"（行進方向只剩 {dir_margin * 100:.0f} cm，{_why_blk}）"
                            f"—— 交回導航層：等通道淨空或重新規劃")
                        self._say(self.new_obstacle_speech)
                        self.get_logger().warn("⛔ " + result.message)
                    else:
                        # ★ 「車身外緣持續不足」這幾個字 navigation_action 用來認「先 /unwedge 再重新規劃」，不要改
                        result.message = (
                            f"車身外緣持續不足（行進方向只剩 {dir_margin * 100:.0f} cm，"
                            f"{time.monotonic() - margin_stop_t:.0f} 秒內硬停 {margin_stop_n} 次、"
                            f"沿路徑只推進 {(path_s[idx] - margin_stop_s) * 100:.0f} cm）。"
                            f"障礙沒有移開 —— 交回導航層：先拉開再重新規劃")
                        self.get_logger().error("⛔ " + result.message)
                    return result
            if _hard_stop:
                self._send_feedback(goal_handle, idx, len(pts),
                                    dir_margin, "blocked",
                                    f"車身外緣 {dir_margin * 100:.0f} cm")
                time.sleep(self.control_dt)
                continue
            # ★ 2026-10-20：拿掉「margin_stop_t = 0.0  # 恢復了，計時歸零」——
            #   一拍放行就歸零正是 10/20 逾時永遠湊不滿的原因；歸零改由上面的 _margin_release 決定。

            # ★ 用穩健版：涵蓋舵機延遲與欠轉（見 _arc_clearance_robust 的長註解）
            clearance = self._arc_clearance_robust(cur_dir, preview_curv, curv_meas,
                                                   max_dist=self.obs_slow + 0.30)
            speed = (self.follow_speed if cur_dir > 0 else self.reverse_speed) * scale

            # ★ 換算門檻的單位 ★
            # `_forward_clearance` 回傳「從 base_footprint 原點到障礙的距離」，
            # 車身自己的長度**含在裡面**；`_arc_clearance` 回傳「還能走多遠才撞到」，
            # 車身矩形已經扣掉了。obs_stop / obs_slow 是照前者調出來的，
            # 直接拿來比會保守一倍以上（0.45 會變成「還有 45 cm 就停」）。
            # 前保險桿在 +0.40、後保險桿在 -0.09，扣掉即可。
            bumper = 0.40 if cur_dir > 0 else 0.09
            stop_d = (self.obs_stop if cur_dir > 0 else self.obs_stop_rev) - bumper
            slow_d = self.obs_slow - bumper

            if self._brake_release(brake_st, clearance, stop_d):
                self.get_logger().info("前方淨空回來了，解除防撞鎖定，繼續前進")
            # ★ 2026-10-08 獨立審查補洞：防撞一直在煞、本節點卻量到前方是空的（已鎖定又解除）——
            #   兩邊看到的世界不一樣，等再久也不會自己好。給有限出口：中止並講清楚。
            _gap_age = self._brake_disagree_age(brake_st, _cm_braking, now_t)
            if _gap_age is not None:
                self._stop()
                goal_handle.abort()
                result.success = False
                result.message = (
                    f"防撞（collision_monitor）持續煞車 {_gap_age:.0f} 秒、車子沒動，"
                    f"但本節點量到前方淨空 {clearance * 100:.0f} cm —— 兩邊看到的不一樣。"
                    f"可能是防撞吃到本節點已濾掉的自身回波（collision_scan_topic 是否該設 /scan_nav？"
                    f"先在車上跑 scan_self_echo.py），或有東西在防撞範圍內卻不在行進帶裡（旁邊的人／物）")
                self.get_logger().error("⛔ " + result.message)
                return result
            if clearance <= stop_d or brake_st["latched"]:
                # 先試著繞開（★ 鎖定後繞了一個 cm_brake_wait 車還是沒動就別再繞，見 _brake_stalled）
                off = None if self._brake_stalled(brake_st, now_t) \
                    else self._pick_avoid_offset(cur_dir, preview_curv)
                if off is not None and abs(off) <= self.avoid_max:
                    if state != "avoiding":
                        self.get_logger().info(f"前方障礙，橫向偏移 {off * 100:+.0f} cm 繞過")
                    avoid_offset = off
                    state = "avoiding"
                    speed = self._slow(speed, 0.5)   # 繞障（見 _slow：不要減進死區）
                    wait_started = 0.0
                else:
                    # 繞不過去 -> 停下等
                    self._stop()
                    if wait_started == 0.0:
                        wait_started = time.monotonic()
                        # ★ 2026-10-01：先問擋路的是什麼（見 new_obstacle_* 參數的說明）
                        blocker_new, blocker_why = self._classify_blocker(
                            cur_dir, preview_curv, clearance)
                        if blocker_new:
                            self.get_logger().info(
                                f"前方有地圖上沒有的障礙（{blocker_why}）—— 像是人或剛放的東西："
                                f"不脫困，停車等它移開（最多 {self.new_obstacle_wait:.0f} 秒）")
                            self._say(self.new_obstacle_speech)
                        else:
                            self.get_logger().info(
                                "前方障礙且無法繞過，停車等待"
                                + (f"（{blocker_why}）" if blocker_why else ""))
                    waited = time.monotonic() - wait_started

                    if blocker_new:
                        # 新障礙：不脫困。等它自己走開（下一圈淨空就會回到 following），
                        # 等滿還在就交回導航層去繞、或去等通道淨空。
                        if waited > self.new_obstacle_wait:
                            self._stop()
                            goal_handle.abort()
                            result.success = False
                            self._new_obstacle_mono = time.monotonic()
                            result.message = (
                                f"{NEW_OBSTACLE_TAG} 前方被地圖上沒有的障礙擋住 {waited:.0f} 秒"
                                f"（{blocker_why}）—— 交回導航層：重新規劃繞過，或等通道淨空")
                            self.get_logger().warn(result.message)
                            return result
                        state = "waiting"
                        self._send_feedback(
                            goal_handle, idx, len(pts), xte, state,
                            f"等前方的人／物移開（{waited:.0f}/{self.new_obstacle_wait:.0f} 秒）")
                        time.sleep(self.control_dt)
                        continue

                    # 等一下下還沒通 -> 試著脫困。
                    # 人擋路通常幾秒內就讓開，牆不會；兩者從單幀掃描分不出來，
                    # 所以用「等了多久」當判準。
                    if waited > self.escape_after and escapes < self.max_escapes:
                        if self._stall_site_exhausted(stall_site, idx):
                            self._stop()
                            goal_handle.abort()
                            result.success = False
                            result.message = self._stall_site_msg(stall_site, idx, len(pts))
                            self.get_logger().warn(result.message)
                            return result
                        escapes += 1
                        self.get_logger().info(
                            f"等了 {waited:.0f} 秒仍不通，嘗試脫困（第 {escapes}/{self.max_escapes} 次）")
                        _t_esc = time.monotonic()
                        _esc_ok = self._do_escape(pts, idx, cur_dir, goal_handle, escapes)
                        # ★ 2026-08-29：零進展要升級、要止損（見 _escape_stalled）
                        if self._escape_stalled(idx, goal_handle.is_cancel_requested):
                            self._stop()
                            goal_handle.abort()
                            result.success = False
                            result.message = (
                                f"第 {idx}/{len(pts)} 點前方受阻，連續 "
                                f"{self._escape_stall_count} 次脫困零進展（含直線拉開），"
                                f"已止損放棄。★ 繼續脫困只會把定位愈轉愈爛 —— "
                                f"請人工移車，或確認擋路的是不是牆（牆不會自己走開）")
                            self.get_logger().warn(result.message)
                            return result
                        if _esc_ok:
                            last_escape_t = time.monotonic()   # 開始偏離寬限期
                            wait_started = 0.0
                            avoid_offset = 0.0
                            brake_st["no_avoid"] = False       # 車子換了位置，繞障重新可用
                            state = "following"
                            move_hist.clear()
                            sig_hist.clear()
                            continue
                        # ★ 2026-08-10：脫困花掉的時間不算在「等障礙移開」的頭上 ★
                        #
                        # wait_started 是在脫困**之前**起算的，而 _escape_legs 改成
                        # 連跑 3 段之後，楔死時最久要 3 x (5 直線 + 2.6 橫移 + 8 打舵)
                        # = 47 秒，遠超過 wait_timeout(20)。結果是下一圈必定 abort，
                        # max_escapes=10 實質只剩 1 次，而且錯誤訊息會把脫困耗時
                        # 記成「障礙持續 N 秒未移開」——現場會往「誰擋著」查，
                        # 但其實是自己的脫困把時鐘吃光了。
                        #
                        # 不改用調高 wait_timeout：那樣訊息仍然是錯的。
                        wait_started += time.monotonic() - _t_esc
                        waited = time.monotonic() - wait_started
                        # 退不動就繼續等，等滿 wait_timeout 再放棄

                    if waited > self.wait_timeout:
                        goal_handle.abort()
                        result.success = False
                        result.message = (
                            f"障礙持續 {waited:.0f} 秒未移開，已放棄"
                            f"（嘗試脫困 {escapes} 次）")
                        self.get_logger().warn(result.message)
                        return result
                    state = "waiting"
                    self._send_feedback(
                        goal_handle, idx, len(pts), xte, state,
                        f"等待障礙移開（{waited:.0f}/{self.wait_timeout:.0f} 秒，"
                        f"已脫困 {escapes} 次）")
                    time.sleep(self.control_dt)
                    continue
            else:
                wait_started = 0.0
                if clearance <= slow_d:
                    # 線性減速：距離越近越慢，最低到 30%
                    # ★ 2026-09-06：走 _slow 而不是直接乘 —— 0.15 × 0.3 = 0.045
                    #   遠低於死區 0.10，實際會被 _lift_deadband 抬回去。
                    #   包起來之後這條線性減速的實際範圍是 0.15 -> 0.10 然後打平，
                    #   跟以前跑出來的一模一樣，只是現在**寫出來了**。
                    span = max(1e-3, slow_d - stop_d)
                    speed = self._slow(speed, max(0.3, (clearance - stop_d) / span))
                    state = "slowing"
                else:
                    state = "following"
                    # 障礙消失就慢慢收回偏移，不要瞬間切回原路徑
                    if avoid_offset != 0.0:
                        avoid_offset *= 0.9
                        if abs(avoid_offset) < 0.01:
                            avoid_offset = 0.0

            # ── 貼牆排斥 ──
            #
            # 純追蹤只管追路徑點，路徑本身歪了就跟著歪。實測在 0.84 m 的
            # 走廊裡，車子右側只剩 0.07 m（車寬 0.37，理想是兩側各 0.235）。
            # 這裡在單側低於 wall_keepout 時把追蹤目標往外推，推的量正比於
            # 侵入深度、上限 wall_push_max。
            #
            # 刻意做成「靠太近才推」而不是「隨時往中線拉」：後者會跟路徑
            # 追蹤持續打架，而有些路徑本來就該貼一邊走。這裡只保餘裕。
            # 符號慣例：正 = 往左（與 _forward_clearance / _do_escape 一致）。
            sl, sr = self._side_clearance()
            wall_push = 0.0
            if sr < self.wall_keepout and sr < sl:
                wall_push = min(self.wall_push_max, self.wall_keepout - sr)      # 往左推
            elif sl < self.wall_keepout and sl < sr:
                wall_push = -min(self.wall_push_max, self.wall_keepout - sl)     # 往右推
            if wall_push != 0.0 and state == "following":
                state = "slowing"
                speed = self._slow(speed, 0.6)   # 貼牆（見 _slow：不要減進死區）
                if int(time.monotonic() * 2) % 4 == 0:
                    self.get_logger().info(
                        f"貼牆（左 {sl:.2f} m、右 {sr:.2f} m），"
                        f"目標往{'左' if wall_push > 0 else '右'}推 {abs(wall_push)*100:.0f} cm")

            # ── 接近折返點／終點減速（★ 2026-11-03，見 approach_slow_m）──
            # 跟其他減速取最小（乘在已經減過的 speed 上），走 _slow 不會減進死區。
            # 放在純追蹤之前：前視距離跟著實際速度縮短，靠近折返點時追得更緊。
            if self._approach_slow > 0.0:
                _remain = seg_end_s[idx] - path_s[idx]
                if _remain < self._approach_slow:
                    speed = self._slow(speed, max(0.0, _remain / self._approach_slow))

            # ── 純追蹤 ──
            # 倒車放大前視以阻尼振盪（見 lookahead_reverse_scale 的說明）
            _la_scale = self.la_rev_scale if cur_dir < 0 else 1.0
            ld = max(self.la_min,
                     min(self.la_max,
                         (self.la_k * abs(speed) + self.la_min) * _la_scale))
            # ★★ 2026-08-20：倒車走前軸時，前視距離必須補回一個軸距 ★★
            #
            # `_lookahead_point` 是從 `pts[idx]`（**後軸**最近點）往前找
            # 「距離**前軸** >= ld」的點。倒車時行進方向是 -yaw，而前軸在
            # +yaw 方向 0.322 m —— 也就是 pts[idx] 距前軸已經有 0.322 m。
            # 於是有效前視 = ld - 0.322：
            #     ld=0.42（倒車標稱）  -> 實際 0.10 m
            #     ld=0.336（減速中）   -> 實際 0.014 m
            #     ld<=0.322           -> 直接回 pts[idx]，前視 **0**
            # 而 lookahead_min_m = 0.30 **小於** axle_spacing = 0.322，
            # HMI 速度滑桿最低 30% + 走廊長期減速時一定會落到最後一列。
            #
            # 純追蹤增益是 2/ld²，前視縮到 0.1 m 等於增益放大 17 倍 ——
            # 這正好是「倒車擺盪」的成因，而換前軸參考點本來是要消除它的。
            if cur_dir < 0 and self.rev_front_axle:
                # 「往前瞄多遠」用倒車自己的值，再加軸距做幾何修正
                ld = self.la_rev_ahead + self.axle_spacing
            _rx, _ry = self._track_ref(pose, cur_dir)
            _tgt_i, target = self._pick_target(pts, idx, _rx, _ry, ld)
            total_off = avoid_offset + wall_push
            lin, ang = self._pure_pursuit(pose, target, cur_dir, abs(speed), total_off, _xi_curv)
            # ★ 2026-10-24：橫向誤差積分（見 xte_integral）——下完指令才更新，下一拍生效。
            #   繞障／貼牆推開時目標是故意偏的（total_off != 0），積進去會跟它打架；單純因為前方有東西
            #   減速（state == "slowing"，10/21 實車佔 33~65% 的拍數）目標沒偏，照積。
            #   曲率已經箝到上限時再積只會累積（積分飽和）；誤差大時交給純追蹤；
            #   一拍走超過 10 cm（脫困、定位跳）不算數。
            if self._xi_on:
                xi_prev_xy = self._xi_step(xi, xi_prev_xy, pts, idx, _rx, _ry, cur_dir,
                                           lin, ang, state, total_off, _xi_ki)

            # ★ 把橫向偏移的組成放進 feedback（2026-08-06）★
            # 實測車子在走廊裡一路貼右牆（右 0.03 / 左 0.56）而偏離持續變大，
            # 但從外面分不出是「排斥沒算出來」「被繞障抵消」還是「被曲率箝制吃掉」。
            # 這三個對應完全不同的修法。看不見就查不了——脫困失敗隱形了三天，
            # 補一行 feedback 就真相大白（見 _do_escape 的兩個失敗出口）。
            if abs(total_off) > 0.005 or state in ("avoiding", "slowing"):
                # ★ 飽和判定要用**該方向**的上限（2026-08-10）。
                #   用對稱的 min_radius 會在左轉時低估飽和程度：左邊真正的
                #   上限是 1/0.95 而不是 1/0.80，本來已經飽和的會被標成沒飽和。
                #   這一行是明天要撈的關鍵診斷，判錯等於白跑一趟。
                # ★ 倒車時 lin<0，同一個 ang 打的是反邊（見 _clamp_curv）
                _lft = (ang * lin >= 0)
                r_dir = self.min_radius_left if _lft else self.min_radius_right
                max_curv = 1.0 / max(0.05, r_dir)
                sat = "★飽和" if abs(ang) >= abs(lin) * max_curv * 0.98 else ""
                turn_side = "左" if ang >= 0 else "右"
                dbg = (f"側 左{sl:.2f}/右{sr:.2f} 排斥{wall_push:+.2f} "
                       f"繞障{avoid_offset:+.2f} 合計{total_off:+.2f} "
                       f"曲率{sat}(轉{turn_side}/上限{max_curv:.2f})")
                self._send_feedback(goal_handle, idx, len(pts), xte, state, dbg)
            self._publish_cmd(lin, ang)
            # 純顯示，放在速度指令送出**之後**：它再慢也不會延遲這一拍的指令
            self._publish_local_track(pose, target, total_off, lin, ang, state)

            now = time.monotonic()
            if now - last_fb > 0.25:
                last_fb = now
                self._send_feedback(goal_handle, idx, len(pts), xte, state, "")

            # ★★ 定速迴圈：睡到「下一個目標時刻」，不是固定睡 control_dt ★★
            #
            # 原本是 `time.sleep(self.control_dt)` 放在做完事之後，
            # 所以實際週期 = 工作時間 + control_dt，**永遠慢於設定值**，
            # 而且慢多少取決於當下 CPU 有多忙（8/24 實測 15.4 Hz / 設定 20）。
            #
            # 這件事有安全含意：車身外緣硬停 `_body_margin` 是**一圈檢查一次**，
            # 兩次檢查之間車子是照著上一個指令在走的（底盤看門狗要 1 秒才切，
            # 8/24 實測 1583 筆裡 ≥1.0 s 的空窗有 0 次，所以它不會來救）。
            # 迴圈變慢 = 檢查變疏 = 撞上去之前多滑一段。
            #
            # 落後太多時直接把基準拉到現在，不要試圖補跑 —— 補跑會變成
            # 一連串 sleep(0) 的空轉，在已經吃緊的 CPU 上只會更糟。
            _tick_next += self.control_dt
            _slack = _tick_next - time.monotonic()
            if _slack > 0.0:
                time.sleep(_slack)
            elif _slack < -self.control_dt:
                _tick_next = time.monotonic()

        self._stop()
        goal_handle.abort()
        result.success = False
        result.message = "節點關閉"
        return result

    def _refresh_margin_params(self) -> None:
        """硬停事件的四個參數（★ 2026-10-20，見 margin_resume_m）。__init__ 與每趟重播開始時讀。

        ★ 2026-10-22：同一個「每趟重讀」機制再加三個要在現場 A/B 的參數——
          new_obstacle_wait_sec（新障礙停車等多久才交回導航層，預設 5 s；11/03 前是 8 s）、
          escape_after_sec（等這麼久還沒通就試脫困，預設 4 s）、
          laser_y_offset_m（雷射左右偏移，預設 0.0）。
          這三個原本只在 __init__ 讀一次，ros2 param set 沒有效果；預設值都沒變。
        """
        p = self.get_parameter
        self.new_obstacle_wait = max(0.0, float(p("new_obstacle_wait_sec").value))
        self.escape_after = max(0.0, float(p("escape_after_sec").value))
        self.laser_y = max(-0.10, min(0.10, float(p("laser_y_offset_m").value)))
        self.margin_resume_m = max(0.0, float(p("margin_resume_m").value))
        self.margin_resume_sec = max(0.0, float(p("margin_resume_sec").value))
        self.margin_stop_timeout = float(p("margin_stop_timeout_sec").value)
        if self.margin_stop_timeout <= 0.0:
            self.margin_stop_timeout = self.no_progress * 2.0
        self.margin_block_suppress_stuck = bool(p("margin_block_suppress_stuck").value)

    def _refresh_tracking_params(self) -> None:
        """循跡即時修正的參數（★ 2026-10-24，見 lookahead_interpolate 的宣告說明）。__init__ 與每趟重播開始時讀。"""
        p = self.get_parameter
        self._la_interp = bool(p("lookahead_interpolate").value)
        self._xte_seg = bool(p("xte_segment").value)
        self._xi_on = bool(p("xte_integral").value)
        self._xi_dist = max(0.2, abs(float(p("xte_integral_dist_m").value)))
        self._xi_max = max(0.0, abs(float(p("xte_integral_max_curv").value)))
        self._xi_gate = max(0.0, abs(float(p("xte_integral_gate_m").value)))
        self._approach_slow = max(0.0, float(p("approach_slow_m").value))

    @staticmethod
    def _margin_release(now: float, clear_t: float, margin: float, stop_m: float,
                        resume_m: float, resume_sec: float,
                        advanced: float, need_adv: float) -> Tuple[float, str]:
        """硬停事件中、這一拍沒硬停：可以算「恢復」了嗎？（★ 2026-10-20，見 margin_resume_m）

        回傳 (新的 clear_t, 解除原因)；原因是空字串 = 還不能解除，事件繼續計時。
          - margin 要**連續** resume_sec 秒都大於 stop_m + resume_m（clear_t 記連續的起點，
            中間任何一拍不夠就歸零重來）
          - 或沿路徑已推進 >= need_adv（need_adv <= 0 = 不用這條）
        resume_m 與 resume_sec 都是 0 時，第一拍 margin > stop_m 就解除 = 舊行為。
        純函式（不碰節點狀態），方便離線重放 log 的情境驗證。
        """
        if margin > stop_m + resume_m:
            if clear_t <= 0.0:
                clear_t = now
        else:
            clear_t = 0.0
        if clear_t > 0.0 and now - clear_t >= resume_sec:
            return clear_t, (f"行進方向 > {(stop_m + resume_m) * 100:.0f} cm "
                             f"已連續 {now - clear_t:.1f} 秒")
        if need_adv > 0.0 and advanced >= need_adv:
            return clear_t, f"沿路徑推進 {advanced * 100:.0f} cm"
        return clear_t, ""

    # ── 逐拍紀錄（★ 2026-10-20，見 trace_csv_dir）──────────────────────
    # epoch 跟 nav log 的 [1792478988.45] 同一個時鐘（牆鐘），對時用；t 是這趟開始後的秒數
    _TRACE_COLS = ("epoch", "t", "idx", "n", "dir", "x", "y", "yaw_deg",
                   "dir_margin_m", "any_margin_m", "hard_stop", "episode_s", "episode_stops",
                   "episode_adv_m", "cm_braking", "state", "cmd_v_last", "xte_m")

    def _trace_open(self, path_id: str) -> None:
        self._trace_fh = None
        d = str(self.get_parameter("trace_csv_dir").value or "").strip()
        if not d:
            return
        try:
            d = os.path.expanduser(d)
            os.makedirs(d, exist_ok=True)
            fn = os.path.join(d, f"replay_{path_id}_live_{time.strftime('%Y%m%d_%H%M%S')}.csv")
            self._trace_fh = open(fn, "w", encoding="utf-8")
            self._trace_fh.write(",".join(self._TRACE_COLS) + "\n")
            self._trace_t0 = time.monotonic()
            self.get_logger().info(f"逐拍紀錄：{fn}")
        except Exception as e:  # noqa: BLE001 —— 紀錄是附加功能，不能擋住重播
            self._trace_fh = None
            self.get_logger().warn(f"逐拍紀錄開不起來（重播照常）：{e}")

    def _trace_row(self, *vals) -> None:
        fh = self._trace_fh
        if fh is None:
            return
        try:
            fh.write(",".join(f"{v:.4f}" if isinstance(v, float) else str(v) for v in vals) + "\n")
        except Exception as e:  # noqa: BLE001
            self._trace_fh = None
            self.get_logger().warn(f"逐拍紀錄寫入失敗，這一趟不再紀錄：{e}")

    def _trace_close(self) -> None:
        fh, self._trace_fh = self._trace_fh, None
        if fh is not None:
            try:
                fh.close()
            except Exception:  # noqa: BLE001
                pass

    def _stall_site_exhausted(self, site: dict, idx: int) -> bool:
        """這是同一處的第幾次「要脫困了」？達到 stall_site_replan_after 就回 True（呼叫端該放棄這條路徑）。

        site = {"idx": 上次卡住的路徑索引, "n": 同一處累計次數}（_follow_loop 的區域狀態）。
        索引離上次卡住處超過 stall_site_idx_tol = 換了地方（路徑有往前／往後推進）-> 重新從 1 起算。
        每次呼叫就是一次「判定卡住」，所以呼叫端只在**真的要脫困之前**呼叫一次。
        """
        if self.stall_site_limit <= 0:
            return False
        last = site.get("idx")
        if last is not None and abs(idx - last) <= self.stall_site_idx_tol:
            site["n"] += 1
        else:
            site["n"] = 1
        site["idx"] = idx
        return site["n"] >= self.stall_site_limit

    def _stall_site_msg(self, site: dict, idx: int, total: int) -> str:
        # ★ 刻意不以 NEW_OBSTACLE_TAG 開頭、也不含「車身外緣持續不足」：
        #   導航層要把它當一般失敗（計一次重試、清成本地圖、重新規劃），不是等通道，也不是推車。
        return (f"卡在第 {idx}/{total} 點附近，同一處已連續 {site['n']} 次判定卡住"
                f"（脫困後又回到原處），放棄這條路徑，交回導航層重新規劃")

    def _escape_stalled(self, idx: int, cancelled: bool = False) -> bool:
        """剛結束的那次脫困有沒有「零進展」？記帳並回傳是否該止損。

        ★★ 2026-08-29，見 escape_stall_max 的宣告說明 ★★

        「零進展」= 幾乎沒轉（< 8 度）也幾乎沒移（< 0.10 m）——
        淨效果由 _do_escape 的 finally 量好放在 _last_escape_dyaw/_move。
        位姿量不到時是 inf，不會被記成停滯（寧可多試也不要冤枉）。

        第 1 次零進展 -> 升級：設 _escape_force_straight，下一次脫困
          不管側向閘門怎麼說都先直線拉開再打舵（弧線被擋時原地重試
          同一條弧，就是 8/29 同索引 9 連敗的根源）。
        第 escape_stall_max 次 -> 回傳 True，呼叫端放棄並講清楚 ——
          每次無效脫困都在破壞 AMCL（8/29 三次獨立確認 94~100% -> 61~63%），
          繼續掙扎只會把後續所有判斷的基礎愈弄愈爛。
        """
        # ★ 2026-08-31 修正（T-10）：**取消不是停滯**。取消時各層立刻 return，
        #   位姿幾乎沒變 -> dyaw/move 都約等於 0 -> 會被記成一次零進展，
        #   甚至可能對已在 CANCELING 的 goal 呼叫 abort()、回報成「止損」。
        #   取消的正常出口是主迴圈頂端的 canceled()，不是這裡。
        if cancelled:
            return False
        stalled = (self._last_escape_dyaw < math.radians(8.0)
                   and self._last_escape_move < 0.10)
        if not stalled:
            self._escape_stall_count = 0
            self._escape_force_straight = False
            return False
        self._escape_stall_count += 1
        self._escape_force_straight = True
        self.get_logger().warn(
            f"脫困零進展（只轉 {math.degrees(self._last_escape_dyaw):.0f} 度、"
            f"移 {self._last_escape_move:.2f} m），索引 {idx} 第 "
            f"{self._escape_stall_count}/{self.escape_stall_max} 次"
            + ("，下一次強制先直線拉開" if self._escape_stall_count < self.escape_stall_max
               else " —— 止損，不再重試"))
        return self._escape_stall_count >= self.escape_stall_max

    def _do_escape(self, pts, idx, cur_dir, goal_handle, attempt: int = 1) -> bool:
        """脫困的外層：開啟防撞旁路，並保證無論從哪個出口離開都會關掉。

        `_do_escape_inner` 有十幾個 return 點（淨空被擋、移動超標、取消、
        逾時…），逐一在每個出口關旁路遲早會漏掉一個 —— 漏掉的後果是
        **正常循跡也在繞過 collision_monitor**，那比原本的死鎖危險得多。
        用 try/finally 把它變成不可能漏。

        離開前主動送一筆零速到旁路：底盤的指令逾時是 1.0 秒，不送的話
        車子會多滑一秒才停。
        """
        self._escape_bypass = True
        # ★ 2026-08-29：量整串脫困的**淨效果**（轉了多少、移了多少），
        #   給主迴圈的零進展判定用。量不到位姿時填 inf —— 寧可不判停滯，
        #   也不要因為 AMCL 斷線就把一次可能有效的脫困記成零進展。
        _p0 = self._robot_pose()
        try:
            return self._escape_legs(pts, idx, cur_dir, goal_handle, attempt)
        finally:
            _p1 = self._robot_pose()
            if _p0 is not None and _p1 is not None:
                self._last_escape_dyaw = abs(norm_angle(_p1[2] - _p0[2]))
                self._last_escape_move = math.hypot(_p1[0] - _p0[0], _p1[1] - _p0[1])
            else:
                self._last_escape_dyaw = float("inf")
                self._last_escape_move = float("inf")
            self._escape_bypass = False
            if self.bypass_pub is not None:
                self.bypass_pub.publish(Twist())

    # ── 楔住脫困（不需要路徑，也不需要規劃器） ──────────────────────────
    #
    # ★★ 2026-08-17：為什麼非要有這支不可 ★★
    #
    # 當天實測到一個**系統性死結**：車子跑完一趟後停在牆邊，
    # 車體壓在成本地圖的內切格（99）上，於是 `planner_server` 對**每一個目標**都回
    #
    #     GridBased plugin failed to plan from (4.01, 1.50) to (...): "Start occupied"
    #
    # 而所有能救它的東西都需要先規劃：
    #     - 教導-重現路線：規劃失敗，起不了跑
    #     - 退回 nav2/MPPI：同一個規劃器、同一張成本地圖，一起失敗
    #     - nav2 內建復原行為：實測 `backup failed`、`drive_on_heading failed`
    #       （它們一樣要做碰撞檢查，而車子就在碰撞狀態裡）
    #     - `_do_escape`：只在**導航進行中**才會被呼叫，導航起不來就永遠不會執行
    #
    # 結果是車子把自己開進一個出不來的狀態，只能人去搬。8/17 使用者手動救了三次。
    # 清空成本地圖沒有用 —— 擋住的是靜態層的牆，不是障礙層的殘影。
    #
    # 這支繞過規劃器，直接發「往比較空的那側打舵」的小段指令。
    # 阿克曼不能橫移，唯一能增加側向距離的方法就是邊走邊轉。
    #
    # ★ 一定要走防撞旁路：車子楔住時 collision_monitor 會停止輸出
    #   （見 collision-monitor-escape-deadlock），指令根本到不了底盤。
    #   用 try/finally 保證旁路一定關掉 —— 漏關的後果是正常循跡也在繞過防撞。
    def _unwedge_cb(self, _request, response):
        # ★ 2026-10-08：先清旗標再宣告「進行中」—— 順序反過來的話，這之前殘留的舊中止
        #   會被帶進這一次脫困（_unwedge_abort_cb 只在 _unwedge_running 時才設旗標）。
        self._unwedge_abort.clear()
        self._unwedge_running = True
        self._escape_bypass = True
        try:
            ok, msg = self._unwedge_run()
            response.success = ok
            response.message = msg
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"脫困異常：{e}"
            self.get_logger().error(response.message)
        finally:
            self._escape_bypass = False
            self._stop()
            if self.bypass_pub is not None:
                self.bypass_pub.publish(Twist())
            self._unwedge_running = False
        return response

    # 一段推多遠、最多推幾段、推到兩側各有多少就算成功
    UNWEDGE_LEG_M = 0.12
    UNWEDGE_MAX_LEGS = 8
    UNWEDGE_TARGET_M = 0.20
    UNWEDGE_SAFE_M = 0.35          # 行進方向要留的裕度
    UNWEDGE_END_TARGET_M = 0.20    # 車頭／車尾到障礙至少要有這麼多（2026-10-01）
    UNWEDGE_STRAIGHT_MAX_LEGS = 3  # 直線拉開最多幾段（3 x 0.12 = 0.36 m）
    UNWEDGE_ABORT_MSG = "脫困被緊急停止／取消中止"

    def _unwedge_run(self) -> Tuple[bool, str]:
        left, right = self._side_clearance()
        if left >= self.UNWEDGE_TARGET_M and right >= self.UNWEDGE_TARGET_M:
            # ★★ 2026-10-01：兩側有空間 ≠ 不需要脫困 ★★
            #   模擬 E3／E4（實驗室家具旁）：車頭或車尾離家具 10~12 cm、兩側卻各有
            #   0.8~1.8 m —— 規劃器回「Start occupied」，探索的前沿全部被抑制、
            #   原地乾等 150 秒；而這裡只看兩側，回「不需要脫困」，6 次呼叫 6 次什麼都沒做。
            f_gap, r_gap = self._end_gaps()
            if min(f_gap, r_gap) >= self.UNWEDGE_END_TARGET_M:
                return True, (f"四周都有裕度（左 {left:.2f} / 右 {right:.2f} / "
                              f"前 {f_gap:.2f} / 後 {r_gap:.2f} m），不需要脫困")
            return self._unwedge_straight(f_gap, r_gap)

        moved_total = 0.0
        for leg in range(1, self.UNWEDGE_MAX_LEGS + 1):
            if self._unwedge_abort.is_set():
                return False, self.UNWEDGE_ABORT_MSG
            left, right = self._side_clearance()
            if left >= self.UNWEDGE_TARGET_M and right >= self.UNWEDGE_TARGET_M:
                return True, (f"脫困完成：{leg - 1} 段、共 {moved_total:.2f} m，"
                              f"兩側 左 {left:.2f} / 右 {right:.2f} m")

            # 往比較空的那一側打。曲率為正 = 往左（前進時）；
            # _clamp_curv 會依行進方向把它箝到該側做得到的極限。
            to_left = left > right
            sign = 1.0 if to_left else -1.0
            need = self.UNWEDGE_LEG_M + self.UNWEDGE_SAFE_M

            # ★★ 2026-08-17：要**由彎到直**逐級試，不能只試打滿舵 ★★
            #
            # 第一版只算「打滿舵的弧線」，實測在門口角落回報
            #     前後都沒有空間（前 0.05 / 後 0.05 m，需要 0.47 m）
            # 但同一時間直直往前明明有 0.51 m —— 打滿舵時弧線立刻掃到側邊的牆，
            # 而**直著走是有路的**。只試一種曲率等於自己把出路排除掉。
            #
            # 順序是「彎 -> 直」而不是相反：彎的那些同時能增加側向距離，
            # 直的只能離開角落。先試效果好的，不行才退而求其次。
            direction = curv = None
            for scale in (1.0, 0.6, 0.3, 0.0):
                f_curv = self._clamp_curv(sign * scale, 1) if scale else 0.0
                r_curv = self._clamp_curv(sign * scale, -1) if scale else 0.0
                # ★ 用 _arc_clearance 而不是 _forward_clearance —— 打了舵之後
                #   車子走的是弧線，直帶檢查會把「側前方明明有空間」誤判成
                #   沒空間（2026-08-03 踩過）。scale=0 時兩者等價。
                fwd = self._arc_clearance(1, f_curv, max_dist=1.2)
                if fwd >= need:
                    direction, curv = 1, f_curv
                    break
                rev = self._arc_clearance(-1, r_curv, max_dist=1.2)
                if rev >= need:
                    direction, curv = -1, r_curv
                    break
            if direction is None:
                return False, (f"四種曲率（滿舵到直行）前後都沒有 {need:.2f} m 的空間，"
                               f"第 {leg} 段放棄。要人工介入")

            speed = self.reverse_speed if direction < 0 else self.maneuver_speed
            moved = self._unwedge_leg(direction, curv, speed)
            moved_total += moved
            self.get_logger().info(
                f"脫困第 {leg} 段：{'前進' if direction > 0 else '後退'}、"
                f"往{'左' if to_left else '右'}打，移動 {moved:.3f} m"
                f"（側向 左 {left:.2f} / 右 {right:.2f} m）")
            if self._unwedge_abort.is_set():
                return False, self.UNWEDGE_ABORT_MSG
            if moved < 0.02:
                return False, f"第 {leg} 段只移動 {moved:.3f} m —— 車子推不動，要人工介入"

        left, right = self._side_clearance()
        ok = left >= self.UNWEDGE_TARGET_M and right >= self.UNWEDGE_TARGET_M
        return ok, (f"做滿 {self.UNWEDGE_MAX_LEGS} 段、共 {moved_total:.2f} m，"
                    f"兩側 左 {left:.2f} / 右 {right:.2f} m")

    def _unwedge_straight(self, f_gap: float, r_gap: float) -> Tuple[bool, str]:
        """兩側有空間、但車頭或車尾貼著障礙 —— 直線往空的那頭拉開。

        直線就夠了：要解的是「車身矩形壓到障礙的膨脹區」，不是側向空間不足，
        打舵反而會讓車頭外甩去刮旁邊的東西。每段仍走 _unwedge_leg 的
        20 Hz 車身外緣檢查（6 cm 收手），出發前也要求行進方向有 段長+0.35 m 的淨空。
        """
        direction = -1 if f_gap < r_gap else 1
        word = "後退" if direction < 0 else "前進"
        need = self.UNWEDGE_LEG_M + self.UNWEDGE_SAFE_M
        moved_total = 0.0
        for leg in range(1, self.UNWEDGE_STRAIGHT_MAX_LEGS + 1):
            if self._unwedge_abort.is_set():
                return False, self.UNWEDGE_ABORT_MSG
            f_gap, r_gap = self._end_gaps()
            close = f_gap if direction < 0 else r_gap        # 要拉開的那一頭
            if close >= self.UNWEDGE_END_TARGET_M:
                return True, (f"直線{word}拉開完成：{leg - 1} 段、共 {moved_total:.2f} m，"
                              f"前 {f_gap:.2f} / 後 {r_gap:.2f} m")
            room = self._arc_clearance(direction, 0.0, max_dist=1.2)
            if room < need:
                return False, (f"車頭／車尾貼著障礙（前 {f_gap:.2f} / 後 {r_gap:.2f} m），"
                               f"往{word}只有 {room:.2f} m（需要 {need:.2f}）—— 要人工介入")
            speed = self.reverse_speed if direction < 0 else self.maneuver_speed
            moved = self._unwedge_leg(direction, 0.0, speed)
            moved_total += moved
            self.get_logger().info(
                f"直線拉開第 {leg} 段：{word} {moved:.3f} m（前 {f_gap:.2f} / 後 {r_gap:.2f} m）")
            if self._unwedge_abort.is_set():
                return False, self.UNWEDGE_ABORT_MSG
            if moved < 0.02:
                return False, f"直線拉開第 {leg} 段只移動 {moved:.3f} m —— 推不動，要人工介入"
        f_gap, r_gap = self._end_gaps()
        close = f_gap if direction < 0 else r_gap
        ok = close >= self.UNWEDGE_END_TARGET_M
        return ok, (f"直線{word}做滿 {self.UNWEDGE_STRAIGHT_MAX_LEGS} 段、共 {moved_total:.2f} m，"
                    f"前 {f_gap:.2f} / 後 {r_gap:.2f} m")

    def _unwedge_leg(self, direction: int, curvature: float, speed: float) -> float:
        """推一小段，回傳實際位移。速度交給 _publish_cmd 的死區地板處理。"""
        start = self._robot_pose()
        v = speed if direction >= 0 else -speed
        w = abs(v) * curvature
        # ★★ 2026-08-25：牆鐘改單調鐘 ★★
        #
        # 這裡原本是 time.time()（牆鐘），而全檔其他 41 處計時都是 monotonic。
        # 牆鐘會**跳**，而這台車跳得特別兇：RPi4 沒有 RTC 電池，開機時是
        # fake-hwclock 回填的舊時間，等連上手機熱點之後 NTP 才把它**階躍**校正。
        # 也就是說「開機就出發、網路稍後才通」正好會讓時鐘在跑的當下跳。
        #
        #   往前跳 -> time.time() - t0 瞬間變超大 -> 迴圈立刻結束 ->
        #             這一段等於沒推 -> moved≈0 -> 脫困回報失敗 -> 再脫困
        #             -> 反覆脫困把 AMCL 轉丟。這就是「導航非常不穩定」。
        #   往後跳 -> 差值變負 -> **永遠 < limit** -> 迴圈不會因逾時結束，
        #             車子一直推。只剩 moved 判斷與下面的車身外緣硬停能救，
        #             而外緣硬停是 fail-open 的（沒有回波 = 淨空）。
        #             這就是「一直撞牆然後還繼續移動沒有停」。
        #
        # monotonic 不受系統時間調整影響，是計時唯一正確的選擇。
        t0 = time.monotonic()
        limit = self.UNWEDGE_LEG_M / max(speed, 1e-3) + 3.0
        moved = 0.0
        while time.monotonic() - t0 < limit:
            # ★ 2026-10-08：緊急停止／取消要能中止（見 __init__ 的 unwedge_abort 說明）
            if self._unwedge_abort.is_set():
                self.get_logger().warn("楔住脫困：被緊急停止／取消中止，這一段收手")
                break
            cur = self._robot_pose()
            if start and cur:
                moved = math.hypot(cur[0] - start[0], cur[1] - start[1])
                if moved >= self.UNWEDGE_LEG_M:
                    break
            # ★★ 2026-08-25：楔住脫困也要看車身外緣 ★★
            #   這支原本一個淨空檢查都沒有，而它與 _do_escape 一樣走
            #   `_escape_bypass` 繞過 collision_monitor。
            #   「已經楔住了還往牆裡推」正是使用者回報的現象。
            _bm, _ = self._body_margin(direction)
            if _bm <= self.body_margin_stop:
                self.get_logger().warn(
                    f"楔住脫困：{'前方' if direction >= 0 else '後方'}"
                    f"車身外緣只剩 {_bm * 100:.0f} cm，這一段收手")
                break
            self._publish_cmd(v, w)
            time.sleep(0.05)
        self._stop()
        time.sleep(0.3)      # 等雷射與 tf 追上，否則下一段讀到的是舊淨空
        cur = self._robot_pose()
        if start and cur:
            moved = math.hypot(cur[0] - start[0], cur[1] - start[1])
        return moved

    def _escape_legs(self, pts, idx, cur_dir, goal_handle, attempt: int) -> bool:
        """★ 2026-08-10：一次呼叫做**連續多段**三點轉向，中間不還給純追蹤。

        === 為什麼要連起來 ===

        使用者現場示範的掉頭訣竅是：
            「方向打滿 -> 前後反向打 -> 多次 -> **需要開啟避障，
              不然每次都自己卡住還在做動**」

        最後那句是關鍵。原本的結構是「一次 `_do_escape` = 一段」，做完就
        `return`，主迴圈把控制權交回**純追蹤**，等它再卡住才呼叫下一次。
        兩個後果：

        1. **段與段之間沒有避障回饋**。純追蹤只追路徑、不看牆，它會把
           剛轉出來的角度又帶回去，甚至直接把車推回夾點。
        2. **防撞旁路只在 `_do_escape` 期間開**（那正是它該有的行為），
           所以段間那幾秒是 collision_monitor 說了算——車子貼牆時它會
           停止輸出，於是「還在做動卻不會動」。

        三點轉向的本質是**一連串動作的累積效果**，把它拆開執行等於沒做。
        所以改成：一次呼叫裡連跑 `escape_legs_max` 段，旁路全程開著，
        而每一段內部本來就有 `_side_clearance` / `_arc_clearance` 檢查
        ——那就是使用者要的「開啟避障」，只是它現在真的全程有效了。

        === 為什麼不是無限制地做下去 ===

        每段之間重新量朝向，累積轉夠 `escape_total_dyaw` 就收手：
        繼續轉只會把車推出可用空間。若某一段完全沒轉到（< 2 度），
        代表被擋死了，再做也是一樣，直接停——這比做滿次數快很多，
        也避免 8/04 那種「10 段轉了 250 度、淨變化 +9 度」的極限環。
        """
        p0 = self._robot_pose()
        yaw_start = p0[2] if p0 is not None else None
        legs = max(1, int(self.escape_legs_max))
        ok_any = False

        for leg in range(legs):
            if goal_handle.is_cancel_requested:
                return ok_any
            # attempt 的奇偶決定前進/後退，所以 +leg 就是自動交替
            ok = self._do_escape_inner(pts, idx, cur_dir, goal_handle, attempt + leg)
            ok_any = ok_any or ok

            p = self._robot_pose()
            if p is None or yaw_start is None:
                return ok_any
            total = abs(norm_angle(p[2] - yaw_start))

            if total >= self.escape_total_dyaw:
                self.get_logger().info(
                    f"連續脫困完成：{leg + 1} 段共轉了 "
                    f"{math.degrees(total):.0f} 度（目標 "
                    f"{math.degrees(self.escape_total_dyaw):.0f} 度）")
                return True

            # 這一段幾乎沒轉到 -> 被擋死了，再做也一樣
            if leg > 0 and not ok:
                p_prev_ok = getattr(self, "_escape_leg_yaw", None)
                if p_prev_ok is not None and abs(norm_angle(p[2] - p_prev_ok)) < math.radians(2.0):
                    self.get_logger().warn(
                        f"第 {leg + 1} 段幾乎沒轉到（< 2 度），停止連續脫困"
                        f"（累計 {math.degrees(total):.0f} 度）")
                    return ok_any
            self._escape_leg_yaw = p[2]

        p = self._robot_pose()
        if p is not None and yaw_start is not None:
            self.get_logger().info(
                f"連續脫困做滿 {legs} 段，累計轉了 "
                f"{math.degrees(abs(norm_angle(p[2] - yaw_start))):.0f} 度")
        return ok_any

    def _do_escape_inner(self, pts, idx, cur_dir, goal_handle, attempt: int = 1) -> bool:
        """卡住時的脫困：打舵前進改變車頭角度，不是直線退回去。

        === 為什麼要打舵（2026-08-03 實測後重寫）===

        第一版是「沿路徑往回退」——用純追蹤去追路徑上前面幾個點。
        那些點大致就在車子正後方，算出來的曲率接近零，等於**直線退**。
        實測連退三次、每次 0.38 m，車子姿態完全沒變，退完再進還是同樣
        卡在轉角。三次都失敗。

        阿克曼車卡在窄轉角時，問題從來不是「位置不對」而是**車頭角度不對**。
        直線進退不會改變角度，只有「打舵移動」才會。人開車過窄彎時做的
        三點轉向就是這件事：往一邊打舵前進、再往另一邊打舵後退，
        每一次都把車頭轉一點，直到角度足夠通過。

        === 往哪邊打 ===

        比較左右兩側的淨空，往寬的那邊打。用即時掃描判斷而不是寫死，
        因為卡住的方位每次都不一樣（實測是右後輪貼牆，但左後也可能）。

        曲率直接用物理極限 1/min_radius（打滿舵）——脫困要的就是
        最大的角度變化率，沒有理由留餘裕。

        回傳 True 代表車頭角度確實變了、值得重試。
        """
        # === 交替方向（2026-08-03 二次修正）===
        # 原本每次都往同一個方向脫困，等於「退、退、退」——那不是三點轉向。
        # 真正的三點轉向是**前進打左 -> 後退打右 -> 前進打左**：
        # 每一段都把車頭往同一個方向多轉一點，位置卻大致留在原地。
        # 單向重複只會把車子愈推愈遠，車頭角度卻不會累積。
        #
        # attempt 從 1 開始：奇數次往行進的反向、偶數次往行進方向。
        #
        # ★ 打舵方向**不跟著翻**（2026-08-03 修正；舊註解寫「也跟著翻」是錯的，
        #   下面的 steer 只由 yaw_err 決定，與 attempt / back_dir 完全無關）。
        #   阿克曼運動學 dθ/dt = v·tan(δ)/L：前進要 CCW 就 δ 往左、後退要 CCW
        #   就 δ 往右——兩段的方向盤位置相反，但**指令角速度同號**，韌體的
        #   Vz_to_Akm_Angle 會自己從 R = Vx/Vz 算出該打哪邊。
        #   翻了反而是把剛轉過來的角度又轉回去（實測：前進轉 20 度、
        #   後退只轉 17→14→8 度）。
        back_dir = -cur_dir if attempt % 2 == 1 else cur_dir

        # ★ 2026-08-10：改成「空間在哪就往哪」，而不是從路徑方向推 ★
        #
        # 上面那行只看 cur_dir（路徑的行進方向）與 attempt 的奇偶，
        # **完全沒有問過空間在哪一端**。2026-08-10 實測的後果：
        # 車子車尾楔進門框（左右車尾角各剩 1~2 cm），前方 0.63 m、後方 0.34 m，
        # 而它決定「先直線**後退**拉開距離」—— 往夾點的方向走，當然退不動。
        #
        # 同一時間使用者手動遙控脫困，錄下來的三段**全部是前進**
        # （0.01 m 試探、0.03 m 試探、2.08 m 開出去），餘隙 0.012 -> 0.368 m。
        # 人做的事很簡單：往空的那邊走。
        #
        # ★ 使用者的提醒很重要：「每次卡住都不太相同」。
        #   所以能寫進程式的**不是動作序列，是選法** ——
        #   每次都重新量前後淨空再決定，這對各種卡法都成立。
        #
        # 這與今天另外兩個修正是同一個病：用間接的量代替直接的量
        # （轉向只看朝向差不看牆、地圖端與實測端量不同東西）。
        if self.escape_dir_by_space:
            f_clear = self._arc_clearance(+1, 0.0, max_dist=1.5)
            r_clear = self._arc_clearance(-1, 0.0, max_dist=1.5)
            # 差距要夠明顯才推翻預設，免得在兩邊差不多時反覆橫跳
            if abs(f_clear - r_clear) >= self.escape_dir_margin:
                want = 1 if f_clear > r_clear else -1
                if want != back_dir:
                    self.get_logger().info(
                        f"脫困方向改由空間決定：前 {f_clear:.2f} m / 後 {r_clear:.2f} m"
                        f"，改成{'前進' if want > 0 else '後退'}"
                        f"（原本依路徑方向要{'前進' if back_dir > 0 else '後退'}）")
                back_dir = want

        start = self._robot_pose()
        if start is None:
            return False
        x0, y0, yaw0 = start

        # === 該往哪邊轉：看路徑要求的朝向，不是看哪邊比較空 ===
        #
        # 第一版用「左右淨空誰大」決定。那是錯的判準——脫困的目的是
        # **把車頭轉到能沿路徑繼續走的角度**，跟哪邊有空間無關。
        # 實測 log「左側淨空 0.91 m、右側 0.00 m」所以選了左邊，
        # 但使用者現場看到的是「該往右打」——選反了，於是愈蹭愈糟。
        #
        # 正確判準：比對車頭與路徑在前方幾個點的朝向差，往差的方向轉。
        # 前視 5 個點（約 25 cm）而不是當前點，因為要對齊的是「接下來
        # 要走的方向」而不是「現在站的位置」。
        look = min(idx + 5, len(pts) - 1)
        yaw_err = norm_angle(pts[look].yaw - yaw0)
        # 倒車路徑上，車頭朝向與行進方向相反，但**路徑點記的就是車頭朝向**，
        # 所以不需要額外處理——直接對齊即可。
        left = self._forward_clearance(back_dir, +0.20)
        right = self._forward_clearance(back_dir, -0.20)
        # ★ 不要翻角速度的符號 ★
        #
        # 阿克曼運動學：dθ/dt = v·tan(δ)/L。要讓車頭持續往同一邊轉：
        #     前進 (v>0) 要 CCW -> δ 往左 -> ω = v·tan(δ)/L > 0
        #     後退 (v<0) 要 CCW -> δ 往右 -> ω = (負)·(負)/L > 0   <- ω 仍為正
        # 兩段的**方向盤位置相反**（一左一右），但**指令角速度同號**。
        # 韌體的 Vz_to_Akm_Angle 會自己從 R = Vx/Vz 算出該打哪邊。
        #
        # 第一版額外翻了 ω 的符號，等於把後退那段轉回去，兩段互相抵消。
        # 實測「前進轉 20 度、後退只轉 17→14→8 度」就是這樣來的：
        # 車子在原地打轉、位置卻一點一點往牆邊漂。
        # 而且我當時記的是 abs(dyaw)，轉回去和轉過去印出來一樣，
        # 儀器本身掩蓋了錯誤——負面結果比正面結果更需要懷疑量測方式。
        # ω 的正負號 = 想要的旋轉方向（CCW 為正）。前進與後退**同號**，
        # 韌體的 Vz_to_Akm_Angle 會自己把它換算成左右相反的方向盤角度。
        steer = 1.0 if yaw_err > 0 else -1.0
        # 若朝向差很小（已經對齊了），那卡住的原因不是角度而是位置，
        # 這時才退而用淨空決定往哪邊挪
        if abs(yaw_err) < math.radians(5.0):
            steer = 1.0 if left >= right else -1.0

        # ★ 2026-08-10 貼牆否決權 ★
        #
        # 上面只看「路徑朝向差」，完全沒看**車子正貼著哪面牆**。
        # 於是貼右牆時，只要朝向差說要往右轉，它就往右轉——直接轉進牆裡。
        # 使用者實測看到的就是這個：「他退後的方向打錯邊了」。
        #
        # 朝向差是「想去哪」，牆是「不能去哪」。不能去的優先。
        # 只有真的很貼（< wall_veto_m）才否決，否則會干擾正常的朝向修正。
        veto = self.wall_veto_m
        if veto > 0:
            if right < veto and left > right:
                if steer < 0:
                    self.get_logger().warn(
                        f"貼牆否決：右側只剩 {right:.2f} m，"
                        f"原本要往順時針（右）轉會撞牆，改成逆時針")
                steer = 1.0
            elif left < veto and right > left:
                if steer > 0:
                    self.get_logger().warn(
                        f"貼牆否決：左側只剩 {left:.2f} m，"
                        f"原本要往逆時針（左）轉會撞牆，改成順時針")
                steer = -1.0

        # ★ 整串脫困只決定一次轉向，之後沿用（2026-08-04）★
        #
        # 上面那個判準本身是對的，但把它放在「每次嘗試都重算」的迴圈裡，
        # 它會自我推翻：脫困把車頭轉過去 -> 路徑朝向差變號 -> 下一次就往回轉。
        #
        # 實測（規劃路徑 path_3d85e56c550d，逐筆 CSV）：
        #     前進段  -8, -23, -24, -23, -26 度
        #     後退段 -14, +30, +32, +34, +31 度
        #     10 段脫困總共轉了約 250 度，車頭淨變化 +9 度。
        # 從第 3 段起是完美的極限環，每一對淨賺 7 度，然後永遠重複。
        #
        # 這是 8/3「v3 兩段互相抵消」換了個形式回來：那次是角速度符號寫錯，
        # 這次符號對了，但判準被放在一個會自我推翻的迴圈裡。
        # ★ 判準對不對，跟它被呼叫的時機對不對，是兩件事。
        if attempt > 1 and self._escape_steer is not None:
            if steer != self._escape_steer:
                self.get_logger().info(
                    f"沿用第一次脫困決定的轉向（本次算出的是"
                    f"{'逆時針' if steer > 0 else '順時針'}，已忽略）")
            steer = self._escape_steer
        self._escape_steer = steer
        side = "左" if steer > 0 else "右"
        turn_dir = "逆時針" if steer > 0 else "順時針"
        self.get_logger().info(
            f"脫困：{'前進' if back_dir > 0 else '後退'}、車頭往{turn_dir}轉"
            f"（路徑朝向差 {math.degrees(yaw_err):+.0f} 度；"
            f"左側淨空 {left:.2f} m、右側 {right:.2f} m）"
        )

        speed = (self.maneuver_speed if back_dir > 0 else self.reverse_speed) * 0.6
        # 打滿舵 —— 但「滿」在左右是不同的量（左 0.95 / 右 0.80）。
        # 用對稱值的話，往左脫困時會發出舵機到不了的曲率：指令看起來更急，
        # 車子卻轉得一樣多，於是「已轉角度」的判定會一直不達標而空轉。
        curv = steer / max(0.05, self.min_radius_left
                                 if steer * back_dir > 0 else self.min_radius_right)
        # 20 -> 35 度（2026-08-03）。每段轉得多，需要的來回次數就少。
        # 上限來自空間：0.80 m 轉彎半徑下轉 35 度，車子會前進約
        # 0.80 * 0.61 = 0.49 m 的弧長，走廊寬度撐得住。
        # 轉太多的風險是「衝出可用空間」，所以不會一次設到 90 度——
        # 淨空檢查隨時會提前中止，那時已轉的量仍然算數（部分成功）。
        target_dyaw = math.radians(35.0)

        # ★ 貼牆時先直線退出來，退到有空間了才打方向（2026-08-04）★
        #
        # 打滿舵的弧線第一件事是把車尾往外掃。車身側面已經貼著牆的時候，
        # 那一掃就是往牆裡送——所以 8/3 會「愈蹭愈糟」最後楔死。
        # 使用者現場的判斷是對的：「要直線後退才能打方向」，順序不能顛倒。
        #
        # 這裡不打舵、只沿 back_dir 直線走，直到兩側都有 side_min 的空間
        # 或走滿 escape_dist。走直線時車身掃掠的寬度就是車寬本身，
        # 是所有動作裡最小的，貼牆時唯一安全的選擇。
        # ★ 2026-08-06 修正閘門用錯量測 ★
        # 原本用 `left/right = _forward_clearance(back_dir, ±0.20)` 當判準，
        # 但那回傳的是「把檢查帶往側邊平移之後，**前方**最近障礙有多遠」
        # ——縱向距離，不是車身兩側的空隙。轉角處前方開闊，兩個值都很大，
        # 於是 `min < 0.15` 永遠不成立，**這整段直線脫出從來沒被執行過**。
        # 實測（path_2702ea459c8b 索引 49 楔住）：真正的側向空隙是
        # 左 +0.08 / 右 −0.09 m，而 _forward_clearance 那兩個值遠大於 0.15。
        # `_side_clearance()` 才是量車身旁邊還剩多少的函式（8/04 就寫好了，
        # 給貼牆排斥用，只是當時忘了接到這個閘門上）。
        side_min = 0.15
        s_left, s_right = self._side_clearance()
        # ★ 2026-08-29：上一次脫困零進展（弧線被擋原地打轉）時，
        #   這裡的側向閘門可能不會開（弧被「前方」擋住、側向卻夠寬），
        #   於是又去重試同一條被擋的弧。零進展後強制走一次直線拉開 ——
        #   這就是「弧線轉不動時的升級策略」（8/29 三缺陷之三）。
        _force_straight = self._escape_force_straight
        if _force_straight:
            self._escape_force_straight = False     # 一次有效，別黏著
            self.get_logger().info("上次脫困零進展 -> 本次強制先直線拉開再打舵")
        if min(s_left, s_right) < side_min or _force_straight:
            self.get_logger().info(
                f"側向太窄或強制拉開（左 {s_left:.2f} m、右 {s_right:.2f} m），先直線"
                f"{'前進' if back_dir > 0 else '後退'}拉開距離再打方向")
            # 側向接觸底線（與下面弧線段同一條規則，見該處 2026-08-29 註解）：
            # 直線段名義上不動側向，但車頭歪著走時側隙仍會變差
            _s0g = min(s_left, s_right)
            _s_floor_g = (_s0g - 0.03) if _s0g < 0.04 else 0.01
            ts = time.monotonic()
            while time.monotonic() - ts < 5.0 and rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self._stop()
                    return False
                p = self._robot_pose()
                if p is None:
                    self._stop()
                    return False
                if math.hypot(p[0] - x0, p[1] - y0) >= self.escape_dist:
                    break
                l2, r2 = self._side_clearance()
                # 強制拉開時不吃「側向已夠寬」的提前出場——重點本來就不是側向，
                # 是離開被擋的弧線；走滿 escape_dist 或被前方擋下為止
                if min(l2, r2) >= side_min and not _force_straight:
                    break
                if min(l2, r2) <= _s_floor_g:
                    self.get_logger().warn(
                        f"脫困直線段：側向淨空掉到 {min(l2, r2):+.2f} m"
                        f"（底線 {_s_floor_g:+.2f}），中止")
                    break
                if self._arc_clearance(back_dir, 0.0) <= 0.12:
                    self.get_logger().warn("直線方向也被擋住，無法拉開距離")
                    break
                # ★★ 2026-08-25：脫困也要看車身外緣 ★★
                #   脫困會 `_escape_bypass = True` **繞過 collision_monitor**，
                #   而 collision_monitor 的 PolygonStop 已經停用、
                #   PolygonSlow 只乘 0.85 永遠不到 0、FootprintApproach 只縮放 ——
                #   所以脫困期間**整台車沒有任何「停車」機制**。
                #   使用者回報的「倒車一直撞牆然後還繼續移動沒有停」就是這個。
                _bm, _ = self._body_margin(back_dir)
                if _bm <= self.body_margin_stop:
                    self._stop(3)
                    self.get_logger().warn(
                        f"脫困：{'前方' if back_dir > 0 else '後方'}車身外緣只剩 "
                        f"{_bm * 100:.0f} cm，中止這一段")
                    break
                v0 = (self.maneuver_speed if back_dir > 0 else self.reverse_speed) * 0.5
                self._publish_cmd(v0 if back_dir > 0 else -v0, 0.0)
                self._send_feedback(goal_handle, idx, len(pts), 0.0, "escaping",
                                    f"脫困中（直線{'前進' if back_dir > 0 else '後退'}拉開距離）")
                time.sleep(self.control_dt)
            self._stop(3)
            # 拉開之後車子位置變了，轉向的基準要重新取
            p = self._robot_pose()
            if p is not None:
                x0, y0, yaw0 = p

        # ── 橫移置中（2026-08-10，依使用者現場描述實作）────────────────
        #
        # 使用者的配方：「往前打左（走多一點）→ 往前打右（走少一點）修正姿態
        # 置中走廊 → 再往後退（微幅修左右）」。
        #
        # 為什麼需要這一段：前面的直線階段只能沿車身方向拉開，**不會改變
        # 車子在走廊裡的橫向位置**；而打舵階段是在原位轉頭。兩者都解不了
        # 「整台車貼在右牆上」。這一段是阿克曼版的橫移——兩段反向弧的
        # 淨效果是側移，朝向回到原值。
        #
        # 第二段刻意走得比第一段短（centre_back_ratio）：
        # 完全等長會把側移抵消掉一部分，短一點才留得住位移，
        # 而剩下的朝向差就交給後面的打舵階段。
        if self.centre_enable:
            s_left, s_right = self._side_clearance()
            near = min(s_left, s_right)
            if near < self.centre_trigger_m:
                away = 1.0 if s_left >= s_right else -1.0     # 往空的那邊
                side_txt = "左" if away > 0 else "右"
                self.get_logger().info(
                    f"橫移置中：左 {s_left:.2f} / 右 {s_right:.2f} m，"
                    f"往{side_txt}橫移（前進打{side_txt} -> 回打反向）")
                v_c = self._slow(self.maneuver_speed, 0.5)   # 橫移置中（見 _slow）
                for leg, (sgn, dur) in enumerate((
                        (away, self.centre_leg_sec),
                        (-away, self.centre_leg_sec * self.centre_back_ratio))):
                    # ★ 每一段用**該方向**做得到的曲率（2026-08-10）。
                    #   兩段方向相反，共用一個 w_c 的話一定有一邊超出能力：
                    #   往左那段會被舵機物理欠轉，於是側移量比預期小，
                    #   而「回打」那段卻是足量的 —— 淨效果反而往反方向偏。
                    curv_c = self._clamp_curv(sgn / max(0.05, self.min_radius_left
                                                        if sgn > 0 else self.min_radius_right))
                    w_c = v_c * abs(curv_c)
                    tl = time.monotonic()
                    while time.monotonic() - tl < dur and rclpy.ok():
                        if goal_handle.is_cancel_requested:
                            self._stop(); return False
                        # 前方被擋就立刻收手——這一段一律往前走
                        if self._arc_clearance(1, curv_c) <= 0.25:
                            self.get_logger().warn("橫移置中：前方不足，中止這一段")
                            break
                        l3, r3 = self._side_clearance()
                        if min(l3, r3) < 0.02:          # 真的要碰到了
                            self.get_logger().warn(
                                f"橫移置中：側向剩 {min(l3, r3):.2f} m，中止")
                            break
                        # ★ 2026-08-25：這一段一律往前，所以查前方車身外緣
                        _bm3, _ = self._body_margin(+1)
                        if _bm3 <= self.body_margin_stop:
                            self._stop(3)
                            self.get_logger().warn(
                                f"橫移置中：前方車身外緣只剩 {_bm3 * 100:.0f} cm，中止")
                            break
                        self._publish_cmd(v_c, sgn * w_c)
                        self._send_feedback(
                            goal_handle, idx, len(pts), 0.0, "escaping",
                            f"橫移置中（第 {leg+1}/2 段，前進打"
                            f"{'左' if sgn > 0 else '右'}）左{l3:.2f}/右{r3:.2f}")
                        time.sleep(self.control_dt)
                    self._stop(2)
                l4, r4 = self._side_clearance()
                self.get_logger().info(
                    f"橫移置中完成：左 {s_left:.2f}->{l4:.2f}、"
                    f"右 {s_right:.2f}->{r4:.2f} m")
                p = self._robot_pose()
                if p is not None:
                    x0, y0, yaw0 = p

        # ★★ 2026-08-29 側向接觸底線 ★★
        #
        # 8/29 三趟 CSV 抓到 55 筆**負的**側向淨空（左-0.10/右-0.08）——
        # 車身已經在障礙輪廓裡，代表脫困把車**開進去**而不是拉出來。
        # 既有的兩道檢查都看不到這件事：`_arc_clearance` 看的是弧線前方、
        # `_body_margin(back_dir)` 只取行進方向那側（any_margin 被丟掉，
        # 而且它以 0 為下限、進到裡面也只回 0，分不出「貼著」與「愈陷愈深」）。
        # `_side_clearance` 會回負值，才量得出「陷多深」。
        #
        # 底線的訂法：起手還乾淨（>= 4 cm）就不准掉到 1 cm 以下；
        # 起手已經貼牆/楔住（< 4 cm，可能是負的）就允許動、但不准再深 3 cm
        # —— 楔住時什麼都不准動等於回到 8/03 的死鎖，完全不設限則是 8/29 的
        # 55 筆負淨空，這條底線是兩個失敗案例的中間解。
        _sl0, _sr0 = self._side_clearance()
        _s0 = min(_sl0, _sr0)
        _s_floor = (_s0 - 0.03) if _s0 < 0.04 else 0.01

        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0 and rclpy.ok():
            if goal_handle.is_cancel_requested:
                self._stop()
                return False
            pose = self._robot_pose()
            if pose is None:
                self._stop()
                return False
            x, y, yaw = pose
            dyaw_signed = norm_angle(yaw - yaw0)     # 有號：看得出是累積還是抵消
            dyaw = abs(dyaw_signed)
            moved = math.hypot(x - x0, y - y0)

            _sl, _sr = self._side_clearance()
            if min(_sl, _sr) <= _s_floor:
                self._stop(3)
                self.get_logger().warn(
                    f"脫困：側向淨空掉到 {min(_sl, _sr):+.2f} m"
                    f"（起手 {_s0:+.2f}、底線 {_s_floor:+.2f}），"
                    f"再走就是往牆裡鑽，停止這一段（已轉 "
                    f"{math.degrees(dyaw_signed):+.0f} 度）")
                self._send_feedback(
                    goal_handle, idx, len(pts), 0.0, "escaping",
                    f"脫困第 {attempt} 次：側向 {min(_sl, _sr):+.2f} m 觸底線，停止")
                return dyaw > math.radians(5.0)

            if dyaw >= target_dyaw:
                self._stop(3)
                self.get_logger().info(
                    f"脫困完成：車頭轉了 {math.degrees(dyaw_signed):+.0f} 度、移動 {moved:.2f} m")
                return True

            # 脫困方向也要看淨空，不能往牆裡開
            # 沿實際會走的弧線檢查，不是正前方的直帶（見 _arc_clearance）
            # ★ 2026-08-05：以下兩個失敗出口都必須先發一筆 feedback ★
            #
            # 它們原本直接 return，而第一筆 `escaping` 的 _send_feedback 在
            # 迴圈更下面（見下方）。第一圈就被擋的話 —— 貼牆時正是如此 ——
            # **一筆 escaping 都不會發出去**，HMI 與 CSV 的 state 停在
            # `following`，看起來就像「進度檢查根本沒觸發」。
            #
            # 8/03 記錄的「索引 66 卡 40 秒沒觸發脫困、原因未明」極可能就是
            # 這個觀測缺口：主迴圈拿到 False 之後會重設 prog_t「讓它再試」，
            # 於是每 5 秒無聲重來一次，10 次才 abort（約 50 秒），
            # 而使用者在 40 秒（約 8 次）就人工取消了 —— 連 abort 訊息都沒出現。
            #
            # 這不是脫困的 bug，是**看不見脫困失敗**的 bug。
            # 修好觀測之後，下次同樣的現象才查得下去。
            if self._arc_clearance(back_dir, curv) <= 0.12:
                self._stop(3)
                self.get_logger().warn(
                    f"脫困弧線上有障礙（轉了 {math.degrees(dyaw_signed):+.0f} 度就停）")
                self._send_feedback(
                    goal_handle, idx, len(pts), 0.0, "escaping",
                    f"脫困第 {attempt} 次：弧線被擋，只轉了 "
                    f"{math.degrees(dyaw_signed):+.0f} 度")
                # 有轉到一點就算部分成功，值得重試
                return dyaw > math.radians(5.0)
            if moved > self.escape_dist * 3.0:
                self._stop(3)
                self.get_logger().warn(f"已移動 {moved:.2f} m 但只轉了 {math.degrees(dyaw):.0f} 度")
                self._send_feedback(
                    goal_handle, idx, len(pts), 0.0, "escaping",
                    f"脫困第 {attempt} 次：移動 {moved:.2f} m 但只轉了 "
                    f"{math.degrees(dyaw):.0f} 度，放棄這次")
                return dyaw > math.radians(5.0)

            # ★★ 2026-08-25：這是三點轉向的主迴圈，倒車撞牆最常發生在這裡 ★★
            #   `_arc_clearance` 掃的是**沿弧線的前方**，而車身外緣是另一件事：
            #   打舵時車尾會外甩，弧線上乾淨不代表車角不會刮到。
            #   加上脫困繞過 collision_monitor，這裡是最後一道防線。
            _bm2, _ = self._body_margin(back_dir)
            if _bm2 <= self.body_margin_stop:
                self._stop(3)
                self.get_logger().warn(
                    f"脫困：{'前方' if back_dir > 0 else '後方'}車身外緣只剩 "
                    f"{_bm2 * 100:.0f} cm，停止這一段"
                    f"（已轉 {math.degrees(dyaw_signed):+.0f} 度）")
                self._send_feedback(
                    goal_handle, idx, len(pts), 0.0, "escaping",
                    f"脫困第 {attempt} 次：車身外緣 {_bm2 * 100:.0f} cm，停止")
                return dyaw > math.radians(5.0)

            v = speed if back_dir > 0 else -speed
            self._publish_cmd(v, abs(v) * curv)
            self._send_feedback(goal_handle, idx, len(pts), 0.0, "escaping",
                                f"脫困中（{'前進' if back_dir > 0 else '後退'}），已轉 {math.degrees(dyaw_signed):+.0f}/35 度")
            time.sleep(self.control_dt)

        self._stop(3)
        return False

    def _send_feedback(self, goal_handle, idx, total, xte, state, message) -> None:
        fb = FollowTaughtPath.Feedback()
        fb.point_index = idx
        fb.total_points = total
        fb.progress = idx / max(1, total - 1)
        fb.cross_track_error_m = xte
        fb.state = state
        fb.message = message
        goal_handle.publish_feedback(fb)



    # ==================================================================
    # 地圖點選 -> 用 nav2 規劃器產生教導路徑
    # ==================================================================
    def _plan_cb(self, req, resp):
        """把使用者在地圖上點的一串位置，規劃成一條可存檔的教導路徑

        不自己做曲線內插：SmacPlannerHybrid + REEDS_SHEPP 本來就會產生
        符合最小轉彎半徑、含折返點的阿克曼可行路徑。規劃器本身沒問題，
        出問題的是 MPPI 控制器 —— 所以「用 nav2 規劃、用純追蹤執行」
        是最省事也最可靠的組合。
        """
        if self._following or self._recording:
            resp.success = False
            resp.message = "錄製或重播進行中，請先結束"
            return resp

        targets = list(req.waypoints)
        if not targets:
            resp.success = False
            resp.message = "沒有給任何位置"
            return resp

        # 起點
        if req.start_from_robot:
            pose = self._robot_pose()
            if pose is None:
                resp.success = False
                resp.message = "取不到車子目前位置，無法從車子開始規劃"
                return resp
            start = self._make_pose(pose[0], pose[1], pose[2])
            # 標記「起點＝車子現在位置」，_plan_leg 據此改用 use_start=False
            self._live_start = start
        else:
            if len(targets) < 2:
                resp.success = False
                resp.message = "不從車子開始的話至少要兩個點"
                return resp
            start = targets.pop(0)

        if not self._planner_client.wait_for_server(timeout_sec=5.0):
            resp.success = False
            resp.message = "等不到 /compute_path_to_pose 動作伺服器，nav2 有啟動嗎？"
            return resp

        # ★ 規劃前先清一次全域成本地圖 —— 見 __init__ 裡的說明。
        # 失敗不擋下規劃：清空是最佳化不是前提。
        if self.keep_new_obstacles_sec > 0.0 and time.monotonic() - self._new_obstacle_mono < self.keep_new_obstacles_sec:
            self.get_logger().info(
                f"剛被新障礙擋住（{time.monotonic() - self._new_obstacle_mono:.0f} 秒前）：這次規劃不清全域成本地圖，讓路線繞開它")
        elif self._clear_global_costmap() and self.plan_clear_settle > 0.0:
            # ★ 2026-10-01：等障礙層把「現在看得到」的東西標回去再規劃
            #   （站在路上的人），否則重新規劃永遠從人身上穿過（見 plan_clear_settle_sec）
            time.sleep(self.plan_clear_settle)

        all_pts: List[PathPoint] = []
        cur = start
        for leg, tgt in enumerate(targets, 1):
            seg = self._plan_leg(cur, tgt)
            if seg is None:
                resp.success = False
                resp.message = f"第 {leg} 段規劃失敗（{len(targets)} 段中）。目標可能落在障礙物或膨脹區裡"
                return resp
            # 相鄰段的接點會重複，去掉後面那段的第一個點
            all_pts.extend(seg[1:] if all_pts else seg)
            # ★ 2026-10-24：下一段從**這一段實際的終點**接（舊：cur = tgt）。多候選擇優可能把終點挪了幾公分
            #   （見 plan_candidates），從 tgt 接會在接點留一個小跳躍；不開多候選時 Smac 的終點就是 tgt，結果一樣。
            cur = self._make_pose(seg[-1].x, seg[-1].y, seg[-1].yaw)

        if len(all_pts) < 2:
            resp.success = False
            resp.message = "規劃結果太短"
            return resp

        self._annotate_directions(all_pts)

        name = (req.name or "").strip() or f"planned_{len(self._paths) + 1}"
        pid = "path_" + uuid.uuid4().hex[:12]
        length = self._path_length(all_pts)
        cusps = self._count_cusps(all_pts)
        meta = {
            "name": name,
            "map_id": self.current_map,
            "source": "plan",
            "created_at": self._now_iso(),
            "length_m": length,
            "num_cusps": cusps,
        }
        with self._db_lock:
            self._paths[pid] = {"meta": meta, "points": all_pts}
            ok = self._save_db()
        if not ok:
            with self._db_lock:
                self._paths.pop(pid, None)
            resp.success = False
            resp.message = "寫入資料庫失敗"
            return resp

        self._publish_path_viz(all_pts)
        # 規劃器對 minimum_turning_radius 是建構性保證，這裡檢查是為了**驗證
        # 那個保證**，順便確認門檻沒設得太嚴。8/06 用 0.80 當門檻時，
        # 規劃器的正常輸出（實測 0.79872，差 0.2%）被誤報成不可行 —— 那次
        # 誤報讓人以為規劃器壞了。門檻改 0.76 之後對照組才分得開。
        # ★ 2026-10-24：規劃路徑用 xy 幾何檢查（見 _check_feasibility 的 geometric）
        feasible, feas_note, _ = self._check_feasibility(all_pts, geometric=True)
        if feasible:
            self.get_logger().info(feas_note)
        else:
            self.get_logger().warn(
                f"⚠ 規劃器產出的路徑{feas_note}\n"
                "   規劃器本應保證這件事 —— 先看上面有沒有「暫時降到 … m 再試」（降級規劃），"
                "沒有的話確認 SmacPlannerHybrid 的 minimum_turning_radius 沒有被改小，再看門檻是不是設太嚴")
        self.get_logger().info(
            f"規劃路徑已存檔「{name}」：{len(all_pts)} 點、{length:.2f} m、{cusps} 個折返點"
        )
        resp.success = True
        resp.message = (f"已存檔「{name}」：{len(all_pts)} 點、{length:.2f} 公尺、"
                        f"{cusps} 個折返點")
        resp.path_id = pid
        resp.num_points = len(all_pts)
        resp.length_m = length
        resp.num_cusps = cusps
        return resp

    def _make_pose(self, x: float, y: float, yaw: float) -> Pose:
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        qx, qy, qz, qw = quat_from_yaw(yaw)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    def _clear_global_costmap(self, timeout: float = 3.0) -> bool:
        """清空全域成本地圖的 obstacle 層，回傳是否成功。

        **失敗不該擋下規劃。** 清空是最佳化不是前提——服務不在
        （nav2 還沒起來、或改用別的堆疊）時照樣讓規劃跑，
        讓規劃器自己回報真正的錯誤，不要在這裡多一個失敗點。

        用 `_spin_until` 輪詢而不是 `spin_until_future_complete`：
        這是在服務回呼裡呼叫的，後者會在同一個 executor 上死鎖。
        """
        if not self._clear_costmap_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn(
                "清空成本地圖的服務不在，跳過（規劃仍會進行）。"
                "若規劃失敗且訊息說「目標可能落在障礙物或膨脹區裡」，手動清一次：\n"
                "  ros2 service call /global_costmap/clear_entirely_global_costmap "
                "nav2_msgs/srv/ClearEntireCostmap '{}'")
            return False
        future = self._clear_costmap_client.call_async(ClearEntireCostmap.Request())
        if not self._spin_until(future, timeout):
            self.get_logger().warn("清空成本地圖逾時，仍繼續規劃")
            return False
        self.get_logger().info("已清空全域成本地圖的 obstacle 層")
        return True

    # 規劃候選的分數權重（越小越好；單位「相當於多走幾公尺」。★ 2026-10-24，見 plan_candidates）。
    # 與 ~/maprun/tools_1020/track_sim/plan_metrics.py 同一套——兩邊改了要一起改，離線結果才對得上。
    _SCORE_W_INFEASIBLE_M = 10.0   # 每公尺「車子轉不過去」的弧長（xy 幾何，見 _geometric_tight_spots）
    _SCORE_W_KINK = 3.0            # 每個朝向折角 > 15° 的折返點（車子轉不過去，只能甩出去）
    _SCORE_W_MICRO = 2.0           # 每段 < 0.30 m 的微折返（原地鋸齒轉向）
    _SCORE_W_CUSP = 0.8            # 每個折返點（停車換向一次）
    _SCORE_W_REVERSE_M = 1.0       # 倒車每公尺額外再算一公尺

    def _plan_leg(self, start: Pose, goal: Pose) -> Optional[List[PathPoint]]:
        """規劃一段，回傳路徑點；失敗回 None。

        ★ 2026-10-24：plan_candidates 開著時，終點原樣＋6 個小擾動各規劃一次，用 _path_score 挑最好的；
          全部失敗再依 plan_fallback_radii 暫時降低規劃半徑（見兩個參數的宣告說明）。關掉＝舊行為（只規劃一次）。
        """
        p = self.get_parameter
        gx, gy = goal.position.x, goal.position.y
        gyaw = yaw_from_quat(goal.orientation)
        cands = [("原樣", goal)]
        if bool(p("plan_candidates").value):
            d = abs(float(p("plan_candidate_shift_m").value))
            dy = math.radians(abs(float(p("plan_candidate_dyaw_deg").value)))
            c, s = math.cos(gyaw), math.sin(gyaw)
            if d > 0.0:
                cands += [("終點往前", self._make_pose(gx + d * c, gy + d * s, gyaw)),
                          ("終點往後", self._make_pose(gx - d * c, gy - d * s, gyaw)),
                          ("終點往左", self._make_pose(gx - d * s, gy + d * c, gyaw)),
                          ("終點往右", self._make_pose(gx + d * s, gy - d * c, gyaw))]
            if dy > 0.0:
                cands += [("朝向+", self._make_pose(gx, gy, gyaw + dy)),
                          ("朝向-", self._make_pose(gx, gy, gyaw - dy))]
        max_err = abs(float(p("plan_candidate_max_goal_err_m").value))
        best = self._plan_candidates(start, cands, gx, gy, max_err)
        if best is None:
            radii = [float(r) for r in p("plan_fallback_radii").value if float(r) > 0.0]
            if radii:
                best = self._plan_fallback_radii(start, goal, radii)
        if best is None:
            return None
        _score, _name, pts, _det = best
        # 終點對齊（_align_final_yaw）對的是 pts[-1].yaw：設回真正終點的朝向，不要對到擾動過的
        pts[-1].yaw = gyaw
        return pts

    def _plan_candidates(self, start: Pose, cands, gx: float, gy: float, max_err: float):
        """逐一規劃候選、打分，回傳最好的 (分數, 名稱, 路徑點, 明細)；全部失敗回 None。"""
        scored = []
        for name, g in cands:
            pts, timed_out = self._plan_once(start, g)
            if timed_out:
                break      # 規劃器沒回應：別再對其他候選各等 30 秒
            if not pts:
                continue
            if name != "原樣" and math.hypot(pts[-1].x - gx, pts[-1].y - gy) > max_err:
                continue   # 擾動後的終點離真正終點太遠（例如落進起點容許範圍、回一條長度 0 的路徑）
            self._annotate_directions(pts)
            sc, det = self._path_score(pts)
            scored.append((sc, name, pts, det))
        if not scored:
            return None
        best = min(scored, key=lambda t: t[0])
        if len(cands) > 1:
            c0 = next((t for t in scored if t[1] == "原樣"), None)
            bd = best[3]
            msg = (f"多候選規劃：{len(scored)}/{len(cands)} 條成功，選「{best[1]}」分數 {best[0]:.1f}"
                   f"（折返 {bd['cusps']}、折角 {bd['kinks']}、微折返 {bd['micro']}、"
                   f"轉不過去 {bd['tight_m']:.2f} m、長 {bd['length_m']:.2f} m）")
            if c0 is not None and c0 is not best:
                cd = c0[3]
                msg += (f"；原樣 {c0[0]:.1f}（折返 {cd['cusps']}、折角 {cd['kinks']}、微折返 {cd['micro']}、"
                        f"轉不過去 {cd['tight_m']:.2f} m）")
            elif c0 is None:
                msg += "；原樣規劃不出來"
            self.get_logger().info(msg)
        return best

    def _planner_radius(self) -> Optional[float]:
        """讀 planner_server 現在的 GridBased.minimum_turning_radius（降級前記下來、事後設回）。"""
        if not self._planner_get_params.wait_for_service(timeout_sec=2.0):
            return None
        req = GetParameters.Request()
        req.names = ["GridBased.minimum_turning_radius"]
        fut = self._planner_get_params.call_async(req)
        if not self._spin_until(fut, 5.0) or fut.result() is None or not fut.result().values:
            return None
        v = fut.result().values[0]
        return float(v.double_value) if v.type == ParameterType.PARAMETER_DOUBLE else None

    def _set_planner_radius(self, r: float, wait: bool = True) -> bool:
        """改 planner_server 的規劃半徑。Smac 在參數回呼裡重建查找表，實測阻塞約 5 秒。
        wait=False：送出就走（設回原值時用；下一次規劃請求會自己排在它後面）。"""
        if not self._planner_set_params.wait_for_service(timeout_sec=2.0):
            return False
        req = SetParameters.Request()
        req.parameters = [ParameterMsg(name="GridBased.minimum_turning_radius",
                                       value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                                            double_value=float(r)))]
        fut = self._planner_set_params.call_async(req)
        if not wait:
            return True
        if not self._spin_until(fut, 15.0) or fut.result() is None:
            return False
        return all(x.successful for x in fut.result().results)

    def _plan_fallback_radii(self, start: Pose, goal: Pose, radii: List[float]):
        """原樣與所有候選都規劃不出來：暫時降低規劃半徑再試一次原樣終點（見 plan_fallback_radii）。
        同一時間只准一個（_plan_fallback_lock）：後一個要等前一個送出「設回原值」之後才讀原值。"""
        with self._plan_fallback_lock:
            return self._plan_fallback_radii_locked(start, goal, radii)

    def _plan_fallback_radii_locked(self, start: Pose, goal: Pose, radii: List[float]):
        orig = self._planner_radius()
        if orig is None:
            self.get_logger().warn("規劃不出來，但讀不到 planner_server 的規劃半徑，不降級")
            return None
        gx, gy = goal.position.x, goal.position.y
        try:
            for r in radii:
                if r >= orig - 1e-6:
                    continue                 # 只往小的降
                self.get_logger().warn(
                    f"規劃半徑 {orig:.2f} m 規劃不出來，暫時降到 {r:.2f} m 再試（Smac 重建查找表約 5 秒）")
                if not self._set_planner_radius(r):
                    self.get_logger().warn(f"　改不了 planner_server 的規劃半徑（{r:.2f} m），跳過")
                    continue
                best = self._plan_candidates(start, [("原樣", goal)], gx, gy, float("inf"))
                if best is not None:
                    self.get_logger().warn(
                        f"⚠ 降到 {r:.2f} m 才規劃出來——這條路徑可能有車子轉不過去的地方（可行性檢查會照實列出）")
                    return best
            return None
        finally:
            if not self._set_planner_radius(orig, wait=False):
                self.get_logger().error(
                    f"⛔ 規劃半徑設不回 {orig:.2f} m！手動：ros2 param set /planner_server "
                    f"GridBased.minimum_turning_radius {orig:.2f}")

    def _geometric_tight_spots(self, pts: List[PathPoint], lim_l: Optional[float] = None,
                               lim_r: Optional[float] = None):
        """用 xy 幾何（三點外接圓，點距 >= 0.10 m、不跨折返）找車子轉不過去的地方（★ 2026-10-24）。

        回傳 (清單, 最緊半徑)。清單格式同 _check_feasibility 的 bad。門檻同 _check_feasibility：
        該方向控制器半徑 × 0.95；左右看「實際打哪邊」＝ sign(轉向 × 行進方向)。
        ★ 為什麼規劃路徑不用點上存的 yaw：Smac 在終點直接套目標朝向、在折返點留著上一格的朝向，
          用 yaw 算會把那裡報成「需要半徑 0.4 m」（10/21 log 就是這樣），車子其實照 xy 走得過去；
          而真的會讓車子甩出去的「朝向折角」由 _path_score 的折角項另外算。
        """
        if lim_l is None or lim_r is None:
            lim_l, lim_r = self.min_radius_left * 0.95, self.min_radius_right * 0.95
        segs, s = [], 0
        for i in range(1, len(pts)):
            if pts[i].direction != pts[i - 1].direction:
                segs.append((s, i))
                s = i
        segs.append((s, len(pts)))
        bad, worst = [], float("inf")
        for a, b in segs:
            idxs = [a]
            for i in range(a + 1, min(b + 1, len(pts))):      # 這一段的折線畫到折返點為止
                if math.hypot(pts[i].x - pts[idxs[-1]].x, pts[i].y - pts[idxs[-1]].y) >= 0.10:
                    idxs.append(i)
            for i0, i1, i2 in zip(idxs, idxs[1:], idxs[2:]):
                p0, p1, p2 = pts[i0], pts[i1], pts[i2]
                ax, ay, bx, by = p1.x - p0.x, p1.y - p0.y, p2.x - p1.x, p2.y - p1.y
                cross = ax * by - ay * bx
                la, lb = math.hypot(ax, ay), math.hypot(bx, by)
                lc = math.hypot(p2.x - p0.x, p2.y - p0.y)
                if abs(cross) < 1e-9 or lc < 0.5 * (la + lb):
                    continue
                r = la * lb * lc / (2.0 * abs(cross))
                worst = min(worst, r)
                left = (cross > 0) if p0.direction >= 0 else (cross < 0)
                lim = lim_l if left else lim_r
                if r < lim:
                    bad.append({"from": i0, "to": i2, "arc_m": round(0.5 * (la + lb), 4),
                                "dyaw_deg": round(math.degrees(math.atan2(abs(cross), ax * bx + ay * by)), 2),
                                "radius_m": round(r, 4), "turn": "左" if left else "右", "limit_m": round(lim, 4)})
        return bad, worst

    def _path_score(self, pts: List[PathPoint]):
        """規劃候選的分數（越小越好）與明細（★ 2026-10-24，權重見 _SCORE_W_*）。pts 要先標好行進方向。"""
        length = rev = 0.0
        for p0, p1 in zip(pts, pts[1:]):
            dl = math.hypot(p1.x - p0.x, p1.y - p0.y)
            length += dl
            if p0.direction < 0:
                rev += dl
        bad, worst = self._geometric_tight_spots(pts)
        tight_m = sum(d["arc_m"] for d in bad)
        cusps, kinks = [], 0
        for c in range(1, len(pts) - 1):
            if pts[c].direction == pts[c - 1].direction:
                continue
            cusps.append(c)
            din = math.atan2(pts[c].y - pts[c - 1].y, pts[c].x - pts[c - 1].x)
            dout = math.atan2(pts[c + 1].y - pts[c].y, pts[c + 1].x - pts[c].x)
            hin = din if pts[c - 1].direction > 0 else din + math.pi     # 幾何上的車頭朝向
            hout = dout if pts[c].direction > 0 else dout + math.pi
            kinks += abs(math.degrees(norm_angle(hout - hin))) > 15.0
        micro = 0
        for c0, c1 in zip(cusps, cusps[1:]):
            if sum(math.hypot(pts[i + 1].x - pts[i].x, pts[i + 1].y - pts[i].y) for i in range(c0, c1)) < 0.30:
                micro += 1
        score = (length + self._SCORE_W_REVERSE_M * rev + self._SCORE_W_INFEASIBLE_M * tight_m
                 + self._SCORE_W_KINK * kinks + self._SCORE_W_MICRO * micro + self._SCORE_W_CUSP * len(cusps))
        return score, {"length_m": length, "reverse_m": rev, "tight_m": tight_m, "cusps": len(cusps),
                       "kinks": kinks, "micro": micro, "worst_r": worst}

    def _plan_once(self, start: Pose, goal: Pose) -> Tuple[Optional[List[PathPoint]], bool]:
        """呼叫 nav2 規劃一次，回傳 (路徑點或 None, 是否逾時)

        ★ 2026-10-24：原本叫 _plan_leg；改名後由新的 _plan_leg 包一層多候選擇優。
          多回傳「是否逾時」：規劃器沒回應時，_plan_leg 不要再對其他候選各等 30 秒。

        用同步等待而不是 callback：這是服務回呼，本來就允許阻塞，
        而且節點用的是 MultiThreadedExecutor，不會卡住其他回呼。
        """
        req = ComputePathToPose.Goal()
        # ★ 2026-08-10：起點就是車子現在位置時，改用 use_start=False ★
        #
        # 原本一律 use_start=True，把 self._robot_pose() 明確餵進去。實測
        #（車子在 0.99 m 走廊中段，定位 100% 吻合、車頭淨空差 4.6 cm）：
        #     use_start=True   -> 任何目標都失敗，連正前方 1 m 也失敗
        #     use_start=False  -> 同一位置同一目標，status=4、8 個路徑點
        # 明確餵進去的起點會被 nav2 驗證，車子貼近膨脹邊界時判 START_OCCUPIED；
        # 讓 nav2 自己查 TF 就通過。
        # ★ 只有第一段能這樣做——第二段之後的起點是上一段終點，車子還沒到，
        #   那時必須明確餵。
        use_live = (self._live_start is not None and start is self._live_start)
        req.use_start = not use_live
        if not use_live:
            req.start = self._stamped(start)
        req.goal = self._stamped(goal)

        send_future = self._planner_client.send_goal_async(req)
        if not self._spin_until(send_future, 10.0):
            self.get_logger().error("送出規劃請求逾時")
            return None, True
        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("規劃請求被拒絕")
            return None, False

        result_future = handle.get_result_async()
        if not self._spin_until(result_future, 20.0):
            self.get_logger().error("等待規劃結果逾時")
            return None, True
        wrapped = result_future.result()
        if wrapped is None or wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            return None, False

        poses = wrapped.result.path.poses
        if len(poses) < 2:
            return None, False
        return [PathPoint(ps.pose.position.x, ps.pose.position.y,
                          yaw_from_quat(ps.pose.orientation), 1) for ps in poses], False

    def _stamped(self, pose: Pose) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose = pose
        return ps

    @staticmethod
    def _spin_until(future, timeout: float) -> bool:
        """等 future 完成。不呼叫 spin_until_future_complete —— 這裡已經在
        執行器的回呼裡，再要求執行器 spin 會遞迴進去死鎖。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if future.done():
                return True
            time.sleep(0.02)
        return False

    def _annotate_directions(self, pts: List[PathPoint]) -> None:
        """規劃器回傳的路徑沒有標行進方向，這裡從幾何反推

        Reeds-Shepp 會產生含折返的路徑：某一點的位移向量與該點朝向反向，
        就代表那一段是倒車。判定用位移在朝向上的投影，接近 0 時沿用前一點
        （避免原地小幅修正被誤判成折返）。
        """
        for i in range(len(pts) - 1):
            dx = pts[i + 1].x - pts[i].x
            dy = pts[i + 1].y - pts[i].y
            forward = dx * math.cos(pts[i].yaw) + dy * math.sin(pts[i].yaw)
            if abs(forward) > 1e-3:
                pts[i].direction = 1 if forward > 0 else -1
            elif i > 0:
                pts[i].direction = pts[i - 1].direction
        if len(pts) >= 2:
            pts[-1].direction = pts[-2].direction


def main(args=None):
    rclpy.init(args=args)
    node = PathTeachNode()
    # 動作的執行回呼裡有 sleep 迴圈，必須用多執行緒執行器，
    # 否則同一條執行緒被佔住，服務與取消請求都進不來
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        spin_resilient(executor, node)   # ★ 10/27：LazyTf 拆監聽的競態不能讓節點死掉（見 lazy_tf.py）
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
