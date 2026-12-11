/**
 * 刻度尺 —— 时间轴顶部 0~30000ms 的刻度与标签。
 *
 * 按需求：每 1000ms 一个大刻度 + 标签「0s/1s/…/30s」，每 250ms 一个次刻度。
 * 缩放很小（30s 挤在 600px 里）时 250ms 次刻度会退化成一片糊，
 * 因此**次刻度按可用像素密度自动降级**（每档至少留 6px），大刻度与标签始终保留。
 */

import { Fragment, type ReactElement } from 'react';
import { AUTONOMOUS_DURATION_MS } from '../../model/ir';
import { RULER_HEIGHT } from '../../model/timeline';

/**
 * 一个标签至少需要的横向像素，不够就隔一秒标一个。
 * 标签最长形如「30s」（约 18px @9px 字号），留 22px 即可保证默认缩放
 * （0.03 px/ms → 1000ms = 30px）仍是「0s/1s/…/30s」逐秒标注。
 */
const MIN_LABEL_PX = 22;

/** 次刻度之间的最小像素间距 */
const MIN_TICK_PX = 6;

export interface RulerProps {
  /** px / ms */
  pxPerMs: number;
  /** 内容区总宽（px） */
  width: number;
  /** 点击 / 拖动标尺定位播放头 */
  onSeek?: (ms: number) => void;
}

/** 主刻度步长（ms）：默认 1000，太挤时 2000 / 5000 / 10000 */
function majorStepMs(pxPerMs: number): number {
  for (const step of [1000, 2000, 5000, 10000]) {
    if (step * pxPerMs >= MIN_LABEL_PX) return step;
  }
  return 10000;
}

/** 次刻度步长（ms）：默认 250，太挤时放大 */
function minorStepMs(pxPerMs: number): number {
  for (const step of [250, 500, 1000]) {
    if (step * pxPerMs >= MIN_TICK_PX) return step;
  }
  return 1000;
}

export default function Ruler({ pxPerMs, width, onSeek }: RulerProps): ReactElement {
  const major = majorStepMs(pxPerMs);
  const minor = minorStepMs(pxPerMs);

  const ticks: ReactElement[] = [];
  for (let ms = 0; ms <= AUTONOMOUS_DURATION_MS; ms += minor) {
    const isMajor = ms % major === 0;
    const x = ms * pxPerMs;
    ticks.push(
      <line
        key={`t${ms}`}
        x1={x}
        x2={x}
        y1={isMajor ? RULER_HEIGHT - 12 : RULER_HEIGHT - 6}
        y2={RULER_HEIGHT}
        stroke={isMajor ? 'var(--text-dim)' : 'var(--border-strong)'}
        strokeWidth={isMajor ? 1 : 1}
      />,
    );
  }

  const labels: ReactElement[] = [];
  for (let ms = 0; ms <= AUTONOMOUS_DURATION_MS; ms += major) {
    const x = ms * pxPerMs;
    labels.push(
      <Fragment key={`l${ms}`}>
        <line
          x1={x}
          x2={x}
          y1={0}
          y2={RULER_HEIGHT}
          stroke="var(--border)"
          strokeWidth={1}
        />
        <text
          x={x + 3}
          y={11}
          fill="var(--text-faint)"
          fontSize={9}
          fontFamily="var(--font-mono)"
          style={{ userSelect: 'none' }}
        >
          {ms / 1000}s
        </text>
      </Fragment>,
    );
  }

  const seekFromEvent = (clientX: number, target: SVGSVGElement): void => {
    if (onSeek === undefined) return;
    const rect = target.getBoundingClientRect();
    const px = clientX - rect.left;
    onSeek(Math.max(0, Math.min(AUTONOMOUS_DURATION_MS, px / pxPerMs)));
  };

  return (
    <svg
      className="tl-ruler"
      width={width}
      height={RULER_HEIGHT}
      style={{ display: 'block', flex: '0 0 auto', cursor: onSeek === undefined ? 'default' : 'ew-resize' }}
      onPointerDown={(e) => {
        if (onSeek === undefined) return;
        e.currentTarget.setPointerCapture(e.pointerId);
        seekFromEvent(e.clientX, e.currentTarget);
      }}
      onPointerMove={(e) => {
        if (onSeek === undefined) return;
        if (e.buttons !== 1) return;
        seekFromEvent(e.clientX, e.currentTarget);
      }}
      onPointerUp={(e) => {
        if (e.currentTarget.hasPointerCapture(e.pointerId)) {
          e.currentTarget.releasePointerCapture(e.pointerId);
        }
      }}
    >
      <rect x={0} y={0} width={width} height={RULER_HEIGHT} fill="transparent" />
      {ticks}
      {labels}
    </svg>
  );
}
