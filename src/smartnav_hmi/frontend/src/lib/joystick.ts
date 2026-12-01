/* 搖桿的幾何換算。純函式，不碰 DOM 也不碰 React。 */

/** 前後死區。起步門檻比停止門檻高（遲滯）：只有一個門檻的話，手指停在門檻上
 *  微微抖動，車子就會一直起步、停車。 */
const LIN_START = 0.2;
const LIN_STOP = 0.12;
/** 左右死區：往前推時手指很難完全垂直，沒有它就開不了直線 */
const ANG_DEADZONE = 0.12;

export interface StickVector {
  /** -1~1，正值前進 */
  lin: number;
  /** -1~1，正值左轉 */
  ang: number;
}

/** 把死區以外的行程重新拉成 0~1，離開死區時才不會突然跳一段 */
function rescale(value: number, deadzone: number): number {
  const size = Math.abs(value);
  if (size <= deadzone) return 0;
  return Math.sign(value) * Math.min(1, (size - deadzone) / (1 - deadzone));
}

/**
 * 搖桿偏移（像素，y 向下為正）換成前後／轉向的比例。
 *
 * @param moving 目前是否已經在前進或後退（決定用哪一個死區門檻）
 */
export function stickToVector(dx: number, dy: number, radius: number, moving: boolean): StickVector {
  const x = dx / radius;
  const y = -dy / radius;
  const longest = Math.max(Math.abs(x), Math.abs(y));
  if (!(longest > 0)) return { lin: 0, ang: 0 };

  /* 圓形行程攤成方形：推到 45° 時 x、y 都只有 0.71，不攤開的話
     「全速＋滿舵」永遠推不出來（原本四個角的複合鍵做得到）。 */
  const stretch = Math.min(1, Math.hypot(x, y)) / longest;
  const sx = x * stretch;
  const sy = y * stretch;

  const lin =
    Math.abs(sy) < (moving ? LIN_STOP : LIN_START) ? 0 : rescale(sy, LIN_STOP);
  return { lin, ang: rescale(-sx, ANG_DEADZONE) };
}

/** 把偏移限制在圓形行程內（畫搖桿頭用） */
export function clampToCircle(dx: number, dy: number, radius: number): [number, number] {
  const dist = Math.hypot(dx, dy);
  if (dist <= radius) return [dx, dy];
  return [(dx / dist) * radius, (dy / dist) * radius];
}
