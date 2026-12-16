# 基於 ROS2 與 LLM 之智慧迎賓機器人系統

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-blue)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-orange)
![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%204B%208GB-red)
![License](https://img.shields.io/badge/License-MIT-green)

大學部實務專題。一台以銀行大廳為場景的迎賓機器人：**認得來賓、聽得懂口語、依身分帶位**。
整套程式都在這個 repo，照下面的步驟可以在相同的硬體上重現，也可以只拿其中一部分（例如人臉、語音或語言模型的做法）來用。

> 本專題已於 2026 年 12 月結案，結案時的版本標為 `v1.0`。之後只補充交接說明、修正文件，不再增加功能。

## 它能做什麼

- **認人**：人臉辨識分出貴賓、一般訪客、黑名單；貴賓會被叫出名字問候
- **對話**：用說的或在平板上打字詢問銀行業務。語言模型搭配銀行知識庫回答，需要時呼叫工具（帶位、查匯率、查時間、通知行員）
- **帶位**：依身分決定能去哪裡——貴賓可以去貴賓室；一般訪客要去貴賓室會被婉拒；黑名單不帶位，並通知行員
- **通知行員**：黑名單出現、來賓求助（例如說「我被詐騙了」）時，送 Telegram 訊息給行員
- **平板介面**：迎賓頁（給來賓）、管理頁（註冊人臉、建圖、標地點、系統開關）、緊急停止

設計上的三個重點：

1. **語言模型只能「提出」帶位要求，不能直接開車。** 所有帶位要求都交給 `nav_arbiter` 依身分判斷，模型答錯也不會越權帶位。
2. **人臉與語音不上雲端。** 人臉、語音、導航都在機器人上處理；語言模型跑在同一個區域網路的筆電上（Ollama）。對外連線只有通知行員的文字訊息與查匯率。
3. **硬體門檻低。** 樹莓派 4＋阿克曼底盤＋平板，機器人本體約新臺幣 5 萬元（不含跑語言模型的筆電）。

## 硬體

| 部件 | 型號 | 用途 |
|---|---|---|
| 主機 | Raspberry Pi 4 Model B（8 GB） | 人臉、語音、導航、平板網頁的伺服器 |
| 底盤 | WHEELTEC senior_akm 阿克曼底盤（STM32 控制板） | 移動；輪速里程計與 IMU |
| 光達 | LSLiDAR N10 | 建圖、定位、偵測障礙物 |
| 相機 | Orbbec Astra S | 拍人臉 |
| 平板 | iPad（有瀏覽器的平板都可以） | 顯示介面、收音、朗讀回答 |
| 筆電 | 有 NVIDIA 顯示卡、8 GB 顯示記憶體（我們用 RTX 5060 Laptop） | 用 Ollama 跑語言模型 |

不用另外裝喇叭和麥克風：收音和朗讀都由平板的瀏覽器負責。

## 系統架構

```
[Raspberry Pi 4，在機器人上]
  相機     ──→ smartnav_vision（人臉向量）
  平板收音 ──→ smartnav_audio（切句、語音辨識）
  smartnav_llm（對話、工具呼叫、知識庫檢索） ── HTTP ──→ [筆電，同一個區域網路] Ollama：llama3.1:8b（對話）、bge-m3（知識庫向量）
  smartnav_brain（身分、權限、迎賓流程、通知行員）
  smartnav_navigation_cc（建圖、定位、規劃、追蹤）
  smartnav_hmi（平板網頁，port 8080） ←── 平板的瀏覽器
```

原則：**決策只在 `smartnav_brain`，其餘套件只負責「感測／表達／執行」，不各自做業務判斷。**

```
 smartnav_audio ──user_text──▶ smartnav_llm ──RequestNavigation──▶ ┐
 （聽、說）                     （理解與回話）                       │
                                    │ staff_notify_request          ▼
 smartnav_vision ─FaceEmbedding─▶ smartnav_brain ◀──────RequestNavigation── smartnav_hmi
 （看）                          （身分、權限、仲裁、通報）             （人機介面、管理功能）
                                    │ Navigate
                                    ▼
                             smartnav_navigation_cc（建圖、定位、導航、教導路徑）
```

| 套件 | 負責 | 明確不負責 |
|---|---|---|
| `smartnav_msgs` | 全系統的介面定義（msg／srv／action） | 任何邏輯 |
| `smartnav_vision` | 人臉偵測與向量擷取 | 判斷這張臉是誰、該怎麼對待 |
| `smartnav_audio` | 收音、切句、語音辨識 | 理解語意 |
| `smartnav_llm` | 把來賓的話變成回話與工具呼叫；知識庫與提示詞 | 能不能帶位（問 `nav_arbiter`）、直接呼叫 `/navigate` |
| `smartnav_brain` | **唯一的業務決策點**：身分與使用者資料（`user_auth`）、迎賓流程與通知（`bank_reception`）、導航仲裁與權限規則（`nav_arbiter`、`access_policy.py`） | 感測、推論模型、路徑規劃 |
| `smartnav_navigation_cc` | 建圖、定位、路徑規劃與追蹤、教導-重現、自動探索；提供 `/navigate` | 誰可以去哪裡（只執行 `nav_arbiter` 放行的目標） |
| `smartnav_hmi` | 平板網頁、遙控、地圖與使用者管理、系統開關、緊急停止 | 來賓的權限判斷 |
| `smartnav_bringup` | 分階段啟動整套系統的 launch 與 systemd 設定 | 任何執行期邏輯 |
| `smartnav_sim` | 筆電 WSL 的 Gazebo 模擬（不上車） | — |

導航的唯一入口是 `RequestNavigation`（來源分語言模型、迎賓頁、管理者三種），只有 `nav_arbiter` 會呼叫 `/navigate`；
`nav_arbiter` 沒在跑時帶位一律被拒絕。**緊急停止不經過 `nav_arbiter`**：平板直接對導航送「取消全部」。

## 各功能的做法

| 功能 | 做法 |
|---|---|
| 人臉辨識 | InsightFace（`buffalo_sc`）擷取 512 維向量，與註冊資料比對，相似度門檻 0.70 |
| 語音辨識 | 平板收音 → Silero VAD 切句 → sherpa-onnx 串流 Zipformer（中英雙語），可設熱詞 |
| 對話 | llama3.1:8b（Ollama）＋銀行知識庫檢索（BGE-M3 向量、Chroma）＋工具呼叫；每輪只開放跟問題有關的工具。幾點、匯率、營業時間這類問題由程式直接回答，不交給模型猜 |
| 帶位 | slam_toolbox 建圖、AMCL 定位、Nav2 Smac Hybrid A* 規劃、自己寫的路徑追蹤（Pure Pursuit）與路線重播；遇到地圖上沒有的障礙會先請人讓路，再重新規劃 |
| 身分權限 | `nav_arbiter` 依規則檔 `~/.smartnav/access_policy.json` 判斷 |
| 平板介面 | React 前端＋FastAPI 後端 |
| 處理器分配 | 帶位時導航優先、迎賓時恢復，由程式自動切換 |

## 安裝

repo 根目錄就是 ROS 2 workspace（在這裡 `colcon build`）。另外有一個 **`wheeltec` 分支**放 17 個 WHEELTEC 廠商驅動（底盤、光達、相機），兩個分支的歷史各自獨立、不合併。

### 1. 筆電：語言模型

安裝 [Ollama](https://ollama.com) 之後：

```bash
ollama pull llama3.1:8b
ollama pull bge-m3
```

讓 Ollama 接受區域網路的連線：設定環境變數 `OLLAMA_HOST=0.0.0.0` 後重開 Ollama，防火牆放行 TCP 11434。
機器人會依序試 `src/smartnav_llm/smartnav_llm/llm_service_node.py` 裡 `ollama_candidates` 列的位址，把它改成你筆電的 IP 或電腦名稱。
平板管理頁「選擇語言模型」的預設清單（`src/smartnav_hmi/smartnav_hmi/modules/chat/llm_profile.py`）寫的是我們兩台筆電的位址，
不用改程式：在 Pi 上放一份 `~/.smartnav/llm_profiles.json`（格式見該檔開頭的說明）就會取代它。

### 2. Raspberry Pi：系統與相依套件

Ubuntu 24.04（64 位元）＋ ROS 2 Jazzy。Python 套件裝在系統的 Python（ROS 節點用的就是它，**不要用 venv**；Ubuntu 24.04 要加 `--break-system-packages`）：

```bash
sudo apt install -y libuvc-dev libgoogle-glog-dev python3-opencv   # 前兩個是 Astra 相機驅動要的，rosdep 裝不到
pip install --break-system-packages insightface onnxruntime sherpa-onnx soxr sounddevice \
    opencc-python-reimplemented fastapi uvicorn httpx python-dotenv cryptography
pip install --break-system-packages -r src/smartnav_llm/requirements.txt   # clone 完再跑（langchain、chromadb…）
```

### 3. 建置

廠商驅動自成一個底層 workspace，我們的程式疊在它上面（ROS 標準的 underlay／overlay）：

```bash
source /opt/ros/jazzy/setup.bash

# 1. 底層：廠商驅動（wheeltec 分支），先建
git clone -b wheeltec --single-branch https://github.com/xiange1209/welcoming_robot.git ~/wheeltec_ws
cd ~/wheeltec_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash                        # 先 source 底層，主線才疊得上去

# 2. 主線。--recurse-submodules：自動探索是子模組，漏掉的話 src/frontier_exploration_ros2 是空的
git clone --recurse-submodules https://github.com/xiange1209/welcoming_robot.git ~/welcoming_robot_ws
cd ~/welcoming_robot_ws
ln -s ~/welcoming_robot_ws/maprun ~/maprun       # 操作腳本都寫死 ~/maprun
cp cyclonedds.xml ~/                             # maprun/env.sh 指向 ~/cyclonedds.xml
bash scripts/download_audio_models.sh            # 語音相關的模型（辨識、切句、合成）
# 平板網頁的前端要先建置（dist/ 不進 git，沒建＝平板白畫面）；Pi 上沒有 Node.js 就在筆電建好再複製 dist/ 過來
(cd src/smartnav_hmi/frontend && npm ci && npm run build)
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

人臉模型（`buffalo_sc`）在第一次啟動人臉辨識時由 InsightFace 自動下載。
處理器分時要另外裝 `src/smartnav_bringup/systemd/smartnav-hmi.service.d/` 的設定（安裝方式在同資料夾的 README）。

### 4. 設定檔（都放在 Pi 的 `~/.smartnav/`，不進 git）

| 檔案 | 內容 | 沒有這個檔時 |
|---|---|---|
| `access_policy.json` | 誰能去哪裡，例如 `{"vip_only_waypoints": ["貴賓室"], "guest_menu_exclude": ["起點"]}`；地點名稱要和地圖上標的一樣 | 用程式內建的預設（只有貴賓能去「貴賓室」、黑名單不能帶位） |
| `secrets/bank_reception.yaml` | `telegram_bot_token: "…"`、`telegram_chat_id: "…"` | 不送通知 |

銀行知識庫的內容在 `src/smartnav_llm/config/bank_faq.txt`，系統提示詞在同資料夾的 `system_prompt.txt`；
換成別的場域時改這兩個檔就好，向量索引會在下次啟動時自動重建。

## 使用

1. **啟動平板網頁**：`ros2 launch smartnav_hmi hmi.launch.py`，平板的瀏覽器開 `http://<Pi 的 IP>:8080`。
   要開機自動啟動，就寫一個 systemd 服務執行這一行（先載入 ROS 與 workspace 的環境）。
2. **系統開關**（管理頁）：「全部開啟」啟動所有單元；展示時不想讓車子移動，按「示範模式（不行駛）」——
   帶位要求照樣經過權限判斷，只是不會真的出發。
3. **第一次使用**：遙控建圖 → 存地圖 → 在地圖上標地點（例如「貴賓室」「櫃檯」）→ 註冊人臉並選身分（貴賓／一般訪客／黑名單）。
4. **迎賓頁**：來賓站到鏡頭前被認出後，可以用說的或打字對話，也可以按地點按鈕請機器人帶位。

不用平板也能在終端機操作，腳本說明見 [`maprun/README.md`](maprun/README.md)。

### 路線重播（教導-重現）

阿克曼車不能原地旋轉，在窄轉角常常規劃不出可行的路線。這時改用「人開一次給它看」：
錄下遙控走過的路線，之後用 Pure Pursuit 照著重播。

```bash
# 錄製（服務在根命名空間）
ros2 service call /record_path smartnav_msgs/srv/RecordPath "{action: 0}"                      # 開始，接著遙控車子
ros2 service call /record_path smartnav_msgs/srv/RecordPath "{action: 1, name: '大廳到貴賓室'}"  # 停止並存檔

# 重播（speed_scale 是倍率；實際速度由節點參數 follow_speed 決定，預設 0.15 m/s）
ros2 action send_goal /follow_taught_path smartnav_msgs/action/FollowTaughtPath \
  "{path_id: 'path_xxxx', reverse: false, speed_scale: 1.0}"
```

### 沒有機器人也能試

`src/smartnav_sim` 在筆電的 WSL（Ubuntu 24.04）用 Gazebo 模擬底盤與光達，可以跑建圖與導航，
教學在 [`src/smartnav_sim/README.md`](src/smartnav_sim/README.md)。

## 只用車子（建圖、導航，不做迎賓）

只想讓這台阿克曼車建圖和導航、在上面做自己的題目的話，人臉、語音、語言模型、平板前端都不用裝。
`smartnav_navigation_cc` 在我們自己的套件裡只依賴 `smartnav_msgs` 和自動探索的子模組（其他是 Nav2、slam_toolbox 這些 ROS 套件，rosdep 會裝），可以單獨建：

```bash
# 先照「安裝 → 3. 建置」的第 1 步建好底層（wheeltec 分支）並 source
git clone --recurse-submodules https://github.com/xiange1209/welcoming_robot.git ~/welcoming_robot_ws
cd ~/welcoming_robot_ws
ln -s ~/welcoming_robot_ws/maprun ~/maprun
cp cyclonedds.xml ~/
rosdep install --from-paths src/smartnav_msgs src/smartnav_navigation_cc src/frontier_exploration_ros2 --ignore-src -r -y
colcon build --packages-up-to smartnav_navigation_cc   # 只會建 smartnav_msgs、frontier_exploration_ros2、smartnav_navigation_cc
source install/setup.bash
```

`maprun/` 的腳本寫死了使用者名稱 `user`（`/home/user/...`），換了使用者名稱要一起改。

建圖（遙控，最穩）：

```bash
~/maprun/run_sensors_cc.sh             # 終端機 1：底盤＋光達＋IMU 補償。啟動後幾秒內車子不要動（在校準 IMU）
~/maprun/run_nav_cc.sh mapping false   # 終端機 2：建圖模式，不自動探索
~/maprun/create_map_cc.sh lab          # 終端機 3：開始建一張叫 lab 的圖，這個指令會一直等到存檔
ros2 run smartnav_navigation_cc teleop_keyboard_cc   # 終端機 4：遙控走完整個場地（按著才動、放開就停）
ros2 service call /finish_map std_srvs/srv/Trigger   # 走完：存檔、登錄到地圖清單，並切到定位模式
```

遙控請用上面這支 `teleop_keyboard_cc`，**不要用原廠的 `teleop_twist_keyboard`**：
它按一下方向鍵車子就會一直開，直到按下一個鍵才停（原因寫在 `teleop_keyboard_cc_node.py` 開頭）。
一趟建圖最多 30 分鐘，時間到會自動存下目前的圖。

導航（地圖座標，單位公尺）：

```bash
ros2 action send_goal /navigate smartnav_msgs/action/Navigate \
  "{use_target_pose: true, target_pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}"
```

下次開機只要跑終端機 1、2（`run_nav_cc.sh` 不帶參數＝有地圖就直接定位）。
這條路不經過 `nav_arbiter`，沒有身分權限判斷。
參數怎麼調、為什麼這樣調、出問題怎麼查，都在 [`src/smartnav_navigation_cc/README.md`](src/smartnav_navigation_cc/README.md)；
這台車有兩項不做就導航不準的硬體補償（IMU 零偏、轉向零位），在同一份文件第 7 節，換車或動過底盤時先看那一節。

不接底盤的時候，用 `~/maprun/run_fake_robot_cc.sh` 取代終端機 1，就能跑同一套流程（虛擬底盤照阿克曼的限制模擬，不能原地旋轉）。

## 接手這台車

車上的 Raspberry Pi 實際的擺法跟上面的安裝步驟不一樣（兩種都能跑，**不用搬**）：

```
~/welcoming_robot_ws/          colcon workspace（在這裡 colcon build）
├── src/smartnav_ws/           這個 repo，master 分支
└── src/wheeltec_ws/           同一個 repo 的 wheeltec 分支（廠商驅動）
~/.smartnav/                   執行期資料：地圖、地點、教導路徑、人臉庫、知識庫、secrets（不進 git）
```

- 車上是**複製式安裝**（沒有 `--symlink-install`）：改了 `src` 一定要 `colcon build --packages-select <套件>`，再重啟用到它的節點才會生效。
- 平板網頁由 systemd 服務 `smartnav-hmi` 開機自動啟動；改了 HMI 之後 `sudo systemctl restart smartnav-hmi`。
- `src/smartnav_ws` 留在 master、`src/wheeltec_ws` 留在 wheeltec，兩個不要互相切換分支。

## 目錄

```
.
├── src/
│   ├── smartnav_msgs/              介面定義（msg／srv／action）
│   ├── smartnav_vision/            人臉偵測與 512 維向量（InsightFace）
│   ├── smartnav_audio/             收音、切句、語音辨識（sherpa-onnx）
│   ├── smartnav_llm/               對話：工具呼叫、知識庫檢索、連到 Ollama
│   ├── smartnav_brain/             身分、權限、迎賓流程、通知行員、導航仲裁
│   ├── smartnav_navigation_cc/     建圖、定位、規劃、路徑追蹤、教導-重現、自動探索
│   ├── smartnav_hmi/               平板網頁（React＋FastAPI）與系統開關
│   ├── smartnav_bringup/           分階段啟動與 systemd 設定
│   ├── smartnav_sim/               Gazebo 模擬（筆電 WSL，不上車）
│   └── frontier_exploration_ros2/  git 子模組：自動探索（上游的 fork，修補說明在 patches/）
├── maprun/                         車上的操作腳本
├── patches/                        對 frontier_exploration_ros2 的修補
├── scripts/                        下載語音模型
├── cyclonedds.xml                  DDS 設定
└── CLAUDE.md                       給 AI 程式助理看的專案規則
```

程式註解裡偶爾會提到 `maprun/tools_*`、`maprun/verify/` 這類路徑，那是開發期間的測試與分析工具，
結案時已移出 repo，git 歷史裡也已清除。

## 踩過的坑

1. **改了 `.msg`／`.srv`／`.action` 要整個 workspace 重建，並重啟所有節點。** 只重建部分套件時，節點照跑、topic 也看得到，但訂閱端一則訊息都收不到，而且沒有任何錯誤訊息。
2. **不要用 `pkill -f`。** 它比對整條指令列，誤殺過 IMU 補償節點，也常把下指令的 shell 一起殺掉；停節點用 `maprun/kill_node_cc.sh`。
3. **重複的節點會悄悄打亂資料。** 重開導航前沒停乾淨，會同時跑好幾份過濾雷射的節點，定位跟著變差，畫面上卻看不出來。`maprun/run_nav_cc.sh` 啟動前會檢查。
4. **`ros2 param get` 回傳的值不代表硬體真的照做。** 相機參數設 15 fps，查得到 15，實際輸出仍是 30 fps；要量實際的輸出才算數。
5. **車子開著時不要換 Wi-Fi。** CycloneDDS 綁定開機時的網路位址，換網路後節點送不出資料（地圖、雷射、平板急停都不可靠），只能重開機。
6. **電池電壓低到 20 V 時只切馬達、不切舵機**（廠商韌體的行為），症狀是「方向會轉但車不走」——先量電池，不要先查 ROS。
7. **開機後 1～2 秒車子會自己往前動一點**，那是廠商的自檢，不是故障；不要放在桌上開機。
8. **Astra 相機的音效卡編號每次開機都會變**，不要寫死（`maprun/run_asr_cc.sh` 會自己找）。

## 已知限制

- 全部功能同時開啟時，Pi 4 的處理器接近滿載。
- 平面光達看不到比它低的障礙物（例如椅腳），場地要先清開。
- 阿克曼底盤不能原地旋轉，通道需要約 1.2 公尺；最小迴轉半徑會隨左右方向與校正改變。
- 自動探索建圖有功能，但還沒辦法自己建完整張圖；實際使用是遙控建圖。
- 多人環境會收到旁人的聲音；貴賓偶爾沒被認出時，會暫時被當成一般訪客。
- 語言模型仍可能**說錯**（管得住行動，管不住說話）；沒有活體偵測，不能當門禁使用。

## 授權

MIT（見 [LICENSE](LICENSE)）。`wheeltec` 分支裡的 WHEELTEC 廠商程式碼依其原始授權條款。
