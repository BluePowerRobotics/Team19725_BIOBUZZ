/**
 * 播放头 —— 一条可拖动的竖线，位置 = `playheadMs * pxPerMs`。
 *
 * 责任边界（按任务书）：**只渲染 + 可拖 + 回调 `onSeek(ms)`**。
 * 回放本身（把 ms 喂给 trace）由 Status 组件的实现者负责。
 */

import { useCallback, useRef, type ReactElement, type PointerEvent as ReactPointerEvent } from 'react';
import { AUTONOMOUS_DURATION_MS } from '../../model/ir';
import { RULER_HEIGHT } from '../../model/timeline';
import { fmtSec } from '../shared/format';

export interface PlayheadProps {
  /** 当前位置（ms） */
  ms: number;
  pxPerMs: number;
  /** 内容区总高（px），竖线要贯穿所有泳道 */
  height: number;
  /** 拖动 / 点击回调 */
  onSeek: (ms: number) => void;
  /** 拖拽开始 / 结束（用于置 `scrubbing`） */
  onScrubStart?: () => void;
  onScrubEnd?: () => void;
}

export default function Playhead({
  ms,
  pxPerMs,
  height,
  onSeek,
  onScrubStart,
  onScrubEnd,
}: PlayheadProps): ReactElement {
  const dragging = useRef(false);
  /** 拖动起点：鼠标 clientX + 当时的时间值，避免每帧重算导致漂移 */
  const origin = useRef({ clientX: 0, ms: 0 });

  const total = height + RULER_HEIGHT;
  const x = ms * pxPerMs;

  const seekTo = useCallback(
    (clientX: number): void => {
      const deltaMs = (clientX - origin.current.clientX) / pxPerMs;
      onSeek(Math.max(0, Math.min(AUTONOMOUS_DURATION_MS, origin.current.ms + deltaMs)));
    },
    [onSeek, pxPerMs],
  );

  const onDown = (e: ReactPointerEvent<HTMLDivElement>): void => {
    e.stopPropagation();
    e.preventDefault();
    dragging.current = true;
    origin.current = { clientX: e.clientX, ms };
    e.currentTarget.setPointerCapture(e.pointerId);
    onScrubStart?.();
  };

  const onMove = (e: ReactPointerEvent<HTMLDivElement>): void => {
    if (!dragging.current) return;
    seekTo(e.clientX);
  };

  const onUp = (e: ReactPointerEvent<HTMLDivElement>): void => {
    if (!dragging.current) return;
    dragging.current = false;
    if (e.currentTarget.hasPointerCapture(e.pointerId)) {
      e.currentTarget.releasePointerCapture(e.pointerId);
    }
    onScrubEnd?.();
  };

  return (
    <div
      className="tl-playhead"
      style={{ left: x, height: total }}
      role="slider"
      tabIndex={0}
      aria-label="播放头"
      aria-valuemin={0}
      aria-valuemax={AUTONOMOUS_DURATION_MS}
      aria-valuenow={Math.round(ms)}
      onPointerDown={onDown}
      onPointerMove={onMove}
      onPointerUp={onUp}
      onPointerCancel={onUp}
      onKeyDown={(e) => {
        const step = e.shiftKey ? 1000 : 100;
        if (e.key === 'ArrowLeft') {
          e.preventDefault();
          onSeek(Math.max(0, ms - step));
        } else if (e.key === 'ArrowRight') {
          e.preventDefault();
          onSeek(Math.min(AUTONOMOUS_DURATION_MS, ms + step));
        } else if (e.key === 'Home') {
          e.preventDefault();
          onSeek(0);
        } else if (e.key === 'End') {
          e.preventDefault();
          onSeek(AUTONOMOUS_DURATION_MS);
        }
      }}
      title={`${fmtSec(ms)}s · 拖动回放`}
    >
      <span className="tl-playhead-grip" aria-hidden="true" />
      <span className="tl-playhead-line" aria-hidden="true" />
      <span className="tl-playhead-tag mono">{fmtSec(ms)}s</span>
    </div>
  );
}
