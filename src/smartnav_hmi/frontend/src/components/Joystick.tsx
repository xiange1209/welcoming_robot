import { useCallback, useEffect, useRef } from "react";
import type { PointerEvent as ReactPointerEvent } from "react";
import { clampToCircle, stickToVector } from "../lib/joystick";
import * as teleop from "../lib/teleop";

/** teleop 裡這個輸入來源的名字（鍵盤那邊是 k 開頭，不會撞） */
const KEY = "joystick";

/**
 * 遙控搖桿：上下＝前進後退的快慢，左右＝方向盤。放開自動回中並停車。
 *
 * 拖曳全程不進 React state：pointermove 一秒 60~120 次，搖桿頭直接改 transform。
 *
 * ★ 停車之後手指還壓著也不能再動：急停、視窗失焦、斷線都會讓 teleop 把這個輸入
 *   清掉，這裡跟著放掉這根手指，要放開重按才會再動。只清 teleop 而不放手指的話，
 *   下一個 pointermove 就會讓剛急停的車又開走。
 */
export function Joystick() {
  const baseRef = useRef<HTMLDivElement>(null);
  const knobRef = useRef<HTMLDivElement>(null);
  /** 正在操作的那根手指；null＝沒有人在操作 */
  const pointerRef = useRef<number | null>(null);
  const movingRef = useRef(false);

  const reset = useCallback(() => {
    pointerRef.current = null;
    movingRef.current = false;
    if (knobRef.current) knobRef.current.style.transform = "";
    if (baseRef.current) baseRef.current.dataset.on = "false";
  }, []);

  const end = useCallback(
    (pointerId: number) => {
      if (pointerRef.current !== pointerId) return;
      reset();
      teleop.release(KEY);
    },
    [reset],
  );

  useEffect(() => {
    // teleop 那邊停了（急停／失焦／斷線／401）就跟著回中
    const unsubscribe = teleop.heldKeysStore.subscribe(() => {
      if (pointerRef.current !== null && !teleop.heldKeysStore.get().has(KEY)) reset();
    });

    /* 放開的保險：指標捕捉失敗時，手指滑出搖桿才放開，pointerup 不會送到搖桿上，
       車子就會一直開。掛在 window 上，在哪裡放開都收得到。 */
    const onEnd = (e: PointerEvent) => end(e.pointerId);
    window.addEventListener("pointerup", onEnd);
    window.addEventListener("pointercancel", onEnd);
    return () => {
      unsubscribe();
      window.removeEventListener("pointerup", onEnd);
      window.removeEventListener("pointercancel", onEnd);
      if (pointerRef.current !== null) {
        pointerRef.current = null;
        teleop.release(KEY);
      }
    };
  }, [end, reset]);

  /** 讀手指位置、移動搖桿頭，回傳對應的前後／轉向比例 */
  const track = (e: ReactPointerEvent) => {
    const base = baseRef.current!.getBoundingClientRect();
    const knob = knobRef.current!;
    const radius = (base.width - knob.offsetWidth) / 2;
    const dx = e.clientX - (base.left + base.width / 2);
    const dy = e.clientY - (base.top + base.height / 2);

    const [kx, ky] = clampToCircle(dx, dy, radius);
    knob.style.transform = `translate(${kx}px, ${ky}px)`;

    const v = stickToVector(dx, dy, radius, movingRef.current);
    movingRef.current = v.lin !== 0;
    return v;
  };

  return (
    <div
      ref={baseRef}
      data-on="false"
      role="application"
      aria-label="遙控搖桿"
      className="joystick size-[224px] portrait:max-xl:size-[272px]"
      onContextMenu={(e) => e.preventDefault()}
      onPointerDown={(e) => {
        // 一次只認一根手指；滑鼠只認左鍵
        if (pointerRef.current !== null || e.button !== 0) return;
        e.preventDefault();
        try {
          e.currentTarget.setPointerCapture(e.pointerId);
        } catch {
          // 捕捉不到也能開：放開由 window 上的監聽收尾
        }
        pointerRef.current = e.pointerId;
        e.currentTarget.dataset.on = "true";
        const v = track(e);
        teleop.press(KEY, v.lin, v.ang);
      }}
      onPointerMove={(e) => {
        if (pointerRef.current !== e.pointerId) return;
        const v = track(e);
        teleop.move(KEY, v.lin, v.ang);
      }}
      onPointerUp={(e) => end(e.pointerId)}
      onPointerCancel={(e) => end(e.pointerId)}
      onLostPointerCapture={(e) => end(e.pointerId)}
    >
      <span className="joystick-mark top-2.5 left-1/2 -translate-x-1/2">▲</span>
      <span className="joystick-mark bottom-2.5 left-1/2 -translate-x-1/2">▼</span>
      <span className="joystick-mark top-1/2 left-3 -translate-y-1/2">◀</span>
      <span className="joystick-mark top-1/2 right-3 -translate-y-1/2">▶</span>
      <div ref={knobRef} className="joystick-knob" />
    </div>
  );
}
