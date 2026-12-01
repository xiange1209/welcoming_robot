/**
 * 後端契約。欄位名稱與 hmi_server_node.py 的 HmiState.snapshot() 一致。
 *
 * 全部標成 optional 不是偷懶——推播是「有變才帶」的增量快照
 * （messages 在對話沒變時整個欄位不會出現），而節點沒啟動時
 * map_meta / robot_pose 本來就是 null。把它當成必填會在展示現場
 * 炸在最不該炸的地方。
 */

export type UserTypeName = "GUEST" | "VIP" | "ADMIN" | "BLACKLIST";

export interface Identity {
  user_name?: string;
  user_type?: UserTypeName | string;
  recognized?: boolean;
  similarity?: number;
  description?: string;
  updated_at?: number;
  /** [x1, y1, x2, y2]。無人時 user_auth_node 明確寫死 [0,0,0,0] */
  bbox?: number[];
}

export interface ChatStats {
  total?: number;
  think?: number;
  /** think = 等待首字（客人說完 -> 第一個字）≈ retrieve + tool + ttft + other（有 LLM 節點回報才有拆解）。
   *  ttft 只含模型：請求送出 -> 第一個 token，不含檢索與工具。
   *  舊版節點沒有 ttft，剩下的整段記在 model。 */
  retrieve?: number;
  tool?: number;
  ttft?: number;
  other?: number;
  model?: number;
  generate?: number;
  cps?: number;
  chars?: number;
}

export interface ChatMessage {
  role: "user" | "robot";
  text: string;
  ts?: number;
  stats?: ChatStats;
  /** 串流中的暫時訊息，前端自己塞的，不會從後端來 */
  ghost?: boolean;
  /** 不是 LLM 推論的語音（黑名單公告、導航播報、迎賓詞…）：對話框不畫，但朗讀照常（平板讀的是這份清單） */
  hidden?: boolean;
}

export interface SystemStats {
  camera_fps?: number;
  /** 導航（帶位）進行中：後端訂 /navigation_active（★ 2026-10-29，迎賓頁切換地圖放大用） */
  navigating?: boolean;
  voltage?: number;
  charging?: boolean;
  charge_current?: number;
  speed?: number;
  cpu_temp?: number;
  cpu_load?: number;
  map_id?: string;
  llm_model?: string;
  /** ★ 2026-11-24 平板選的 LLM 主機：auto／classmate／mine（後端 modules/chat/llm_profile.py） */
  llm_profile?: string;
  /** ★ 2026-11-03 語音輸出：browser＝平板 speechSynthesis、robot＝機器人 TTS 模型＋喇叭（全系統一致，存在機器人上） */
  voice_output?: VoiceMode;
  /** ★ 2026-11-03 語音輸入：robot＝機器人麥克風、browser＝平板錄音（辨識一律在機器人上） */
  voice_input?: VoiceMode;
  /** voice_trigger 回報的實際收音狀態："robot:ok" / "robot:error:<原因>" / "browser" */
  voice_input_status?: string;
  /** 目前有沒有平板麥克風連在 /ws/mic 上 */
  mic_connected?: boolean;
  /** ★ 2026-11-03 機器人朗讀開關（語音輸出＝robot 時的「朗讀」鈕）。關＝機器人不合成、不播 */
  robot_tts_on?: boolean;
  /** ★ 2026-11-03 只給行員聽的語音提示（黑名單）。只有登入的平板才唸（lib/staffAlert.ts） */
  staff_alert?: { seq: number; text: string; ts: number };
  /** https 連接埠（0＝沒開）。平板錄音只能在 https 下拿到麥克風 */
  https_port?: number;
  /** 機器人本機的音訊硬體（只讀 /proc/asound）。喇叭：usb＝偵測到、jack＝只有耳機孔（無法確認）、none＝沒有 */
  audio_hw?: AudioHw;
}

export type VoiceMode = "browser" | "robot";

export interface AudioHw {
  mic: boolean;
  mic_detail: string;
  speaker: "usb" | "jack" | "none";
  speaker_detail: string;
}

export interface MapMeta {
  version: number;
  width: number;
  height: number;
  resolution: number;
  origin_x: number;
  origin_y: number;
}

export interface RobotPose {
  x: number;
  y: number;
  yaw: number;
}

export interface NavPath {
  /** taught = 純追蹤（主力）；其餘為 nav2 + RPP（備援） */
  source?: "taught" | "nav2" | string;
  points?: [number, number][];
}

/** 純追蹤這一刻在追的東西（map 座標，公尺）。只有循跡中才有 */
export interface LocalTrack {
  /** 路徑上的前視點 */
  lookahead: [number, number];
  /** 加上繞障／貼牆偏移之後，實際在追的點 */
  target: [number, number];
  /** 橫向偏移（公尺，車體座標往左為正） */
  offset: number;
  /** 照目前速度與轉向，接下來約 2 秒的行進弧線 */
  arc: [number, number][];
  state?: string;
}

export type JobStatus =
  | "pending"
  | "running"
  | "cancelling"
  | "succeeded"
  | "failed"
  | "cancelled";

export interface Job {
  job_id: string;
  /** 後端的 action 名稱（navigate、follow_taught_path、create_map…） */
  action?: string;
  label: string;
  status: JobStatus | string;
  message?: string;
}

export interface Registration {
  status: "running" | "succeeded" | "failed" | string;
  user_name?: string;
  message?: string;
  collected?: number;
  num_samples?: number;
  /** 伺服器時鐘。要取 deadline - started_at 的差值，不能直接拿來跟本地時間比 */
  started_at?: number;
  deadline?: number;
  finished_at?: number;
}

/** WebSocket /ws 推播的一則快照 */
export interface Snapshot {
  version: number;
  /** 伺服器送出當下的時間，用來換算 identity 有多舊 */
  now: number;
  identity?: Identity;
  messages_version?: number;
  messages?: ChatMessage[];
  partial_text?: string;
  llm_streaming?: string;
  system?: SystemStats;
  map_meta?: MapMeta | null;
  robot_pose?: RobotPose | null;
  nav_paths?: NavPath[];
  local_track?: LocalTrack | null;
  jobs?: Job[];
  registration?: Registration | null;
}

/** 後端一律用 success/message 表達成敗，HTTP 狀態碼只用來分類錯誤來源 */
export interface ApiResult {
  success?: boolean;
  message?: string;
  [key: string]: unknown;
}

export interface Waypoint {
  waypoint_id: string;
  waypoint_name: string;
  x: number;
  y: number;
  yaw?: number;
}

export interface MapEntry {
  map_id: string;
  map_name: string;
}

export interface MapStatus extends ApiResult {
  mode?: "mapping" | "localization" | "unknown" | string;
  current_map?: string;
  map_meta?: MapMeta;
  mapping_job?: { label?: string } | null;
  last_failed_job?: { message?: string } | null;
  /** ★ 2026-11-03 建圖中是不是自動探索（false＝遙控） */
  exploring?: boolean;
}

export interface TaughtPath {
  path_id: string;
  name: string;
  length_m: number;
  num_points: number;
  num_cusps: number;
  source?: "plan" | "drive" | string;
}

export interface UserRecord {
  user_uuid: string;
  user_name: string;
  user_type: number;
  user_type_name: UserTypeName | string;
  description?: string;
  num_samples: number;
}

export interface SysVariant {
  key: string;
  label: string;
  /** 會讓車子自己跑的選項，按下前要確認 */
  warn?: string;
}

export interface SysTransition {
  operation_id: string;
  action: "start" | "stop" | string;
  phase: "launching" | "sigint" | "sigterm" | "sigkill" | string;
  started_at: number;
  message?: string;
}

export interface SysUnit {
  key: string;
  label: string;
  hint?: string;
  running?: boolean;
  /** 部分節點在跑，狀態不完整——卡在一半時最需要能把它收乾淨 */
  partial?: boolean;
  /** 前置條件不足的說明。有值代表現在按下去一定失敗 */
  blocked?: string;
  /** ★ 2026-10-22 雙板：這個單元在哪一塊板子（"B"＝感知板）；空＝A 自己。燈號看 ROS 節點圖，A 不啟動／停止它 */
  remote?: string;
  variants?: SysVariant[];
  transition?: SysTransition | null;
  /** ★ 2026-11-03 啟動中：launch 已經起來、節點還在載入（transition 結束後到節點全上線之間） */
  starting?: boolean;
  /** 啟動中的起算時間（伺服器 epoch 秒） */
  starting_since?: number | null;
  /** launch 還活著，但超過時限節點仍沒全部上線（卡住） */
  start_stuck?: boolean;
}

/** 測試情境：一鍵把該開的開、該關的關（後端 SystemControlManager.SCENARIOS） */
export interface Scenario {
  key: string;
  label: string;
  why: string;
  note?: string;
  /** 會啟動的單元（後端已換成看得懂的名稱） */
  start: string[];
  /** 會先停掉的單元 */
  stop: string[];
}

export interface HealthNode {
  name: string;
  ok: boolean;
  state?: string;
  group?: string;
  device?: "pi" | "edge" | "down" | "unknown" | string;
}

export interface HealthResult extends ApiResult {
  host?: string;
  camera?: boolean;
  map?: boolean;
  nodes?: HealthNode[];
  services?: Record<string, boolean>;
  actions?: Record<string, boolean>;
}

export interface HardwareItem {
  key: string;
  label: string;
  present: boolean;
  detail?: string;
  hint?: string;
}

export interface StatsResult extends ApiResult {
  available?: boolean;
  reason?: string;
  today?: { count?: number; by_type?: Record<string, number> };
  unique_people?: number;
  total?: number;
  by_hour?: number[];
  by_day?: { date: string; count: number }[];
  recent?: { name: string; type: string; type_label?: string; time: string; confidence: number }[];
}
