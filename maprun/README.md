# maprun：車上的操作腳本

平常用平板的「系統開關」就能啟動、停止各個單元，**不需要這些腳本**。
它們是在終端機除錯、或手邊沒有平板時用的。

在 Raspberry Pi 上的位置是 `~/maprun`（clone 之後建一個連結，見主 README 的安裝步驟）。
腳本裡寫死了 `/home/user/maprun`（車上的使用者名稱是 `user`），換了使用者名稱要一起改。

| 腳本 | 做什麼 |
|---|---|
| `env.sh` | 共用環境：ROS 2、workspace、CycloneDDS 設定（指向 `~/cyclonedds.xml`）。其他腳本都會先載入它 |
| `run_sensors_cc.sh` | 底盤＋光達＋IMU 零偏補償。**要第一個跑**；啟動後前幾秒在校準 IMU，車子要保持靜止 |
| `run_nav_cc.sh` | 建圖／定位／導航。不帶參數＝有地圖就定位、沒地圖就建圖；也可以指定 `mapping` 或 `localization` |
| `create_map_cc.sh <地圖名稱>` | 自動探索建圖並存檔（要先跑 `run_nav_cc.sh`） |
| `stop_nav_cc.sh`、`kill_sensors_cc.sh` | 停掉導航、停掉感測器。重開導航前一定要先停乾淨，否則會出現重複的節點 |
| `run_node_cc.sh`、`kill_node_cc.sh` | 單獨啟動／停止一個節點：`run_node_cc.sh <套件> <執行檔>` |
| `run_camera_face_cc.sh`、`camera_face_only.launch.py` | 只開彩色相機給人臉辨識用（不開深度與點雲，省處理器） |
| `run_asr_cc.sh` | 用相機內建麥克風跑語音辨識（會自己找音效卡編號）。最後的版本改用平板收音，這支是備用 |
| `run_fake_robot_cc.sh` | 沒有底盤時用的假機器人（虛擬底盤＋虛擬雷射），用來測導航流程 |
| `estop_cc.sh` | 緊急停車：停掉會發速度指令的行程，並補送零速 |
| `nav_cc_check.py` | 檢查導航相關的節點與服務是不是都正常 |
| `fix_perms_cc.sh` | 恢復腳本的執行權限（從 Windows 複製過去時會掉） |

兩條規則：

- **不要用 `pkill -f`／`pgrep -f`**。它比對整條指令列，常常連下指令的 shell 一起殺掉；停節點用 `kill_node_cc.sh`。
- **感測器一定要比導航先啟動**，順序反過來會卡在建圖狀態出不來。
