/**
 * 时间轴回放（README §3.4-4）。
 *
 * **这是回放已录制的 trace，不是仿真** —— 拖动滑块时：
 * 1. 从 `trace.samples` 里**线性插值**出 `{x, y, heading}`（直接复用 `sampleTrace`，
 *    它已经处理了 heading 的最短弧差与越界钳制）；
 * 2. 用 `activeNodeAt(program, ms)` 反推「此刻应在哪个节点」，高亮对应节点；
 * 3. 顶部明确标注「回放模式（录制数据）」，与实时遥测区分。
 *
 * 播放由 `requestAnimationFrame` 驱动，支持 1x / 2x / 4x。
 */

import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import type { ReactElement } from 'react';
import type { AutoProgram } from '../../model/ir';
import { AUTONOMOUS_DURATION_MS } from '../../model/ir';
import { activeNodeAt, clampMs } from '../../model/timeline';
import type { TraceSample } from '../../transport';
import { sampleTrace } from '../../transport';
import './TimelinePlayback.css';

/** 速度倍率 */
const SPEEDS: readonly number[] = [1, 2, 4];

/** 最大可回放时刻（trace 可能比 30s 短） */
const TOTAL_MS = AUTONOMOUS_DURATION_MS;

export interface TimelinePlaybackProps {
  /** 已录制的 trace 采样（按 ms 升序） */
  samples: readonly TraceSample[];
  /** 当前程序（用于反推当前节点） */
  program: AutoProgram;
  /** 回放时刻变化时回调（父组件拿它去喂 `FieldView`） */
  onSeek: (ms: number) => void;
  /** 当前回放时刻（受控） */
  ms: number;
  /** 由 `ms` 反推出的节点变化时回调 */
  onNodeChange?: (nodeId: string | null) => void;
  /** 是否处于回放模式（父组件切到 run 时置 true） */
  replay: boolean;
  /** 额外的 CSS 类名 */
  className?: string;
}

/**
 * 回放控件：滑块 + 播放/暂停 + 速度。
 */
export function TimelinePlayback(props: TimelinePlaybackProps): ReactElement {
  const { samples, program, onSeek, ms, onNodeChange, replay, className } = props;

  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState(1);

  // 播放循环用 ref 保存最新值，避免每帧重建 rAF
  const msRef = useRef(ms);
  const speedRef = useRef(speed);
  useEffect(() => {
    msRef.current = ms;
  }, [ms]);
  useEffect(() => {
    speedRef.current = speed;
  }, [speed]);

  const rafRef = useRef<number | null>(null);
  const lastTsRef = useRef<number | null>(null);

  /** 停止播放 */
  const stop = useCallback(() => {
    setPlaying(false);
    if (rafRef.current !== null) {
      cancelAnimationFrame(rafRef.current);
      rafRef.current = null;
    }
    lastTsRef.current = null;
  }, []);

  /** 播放循环 */
  useEffect(() => {
    if (!playing) return;
    const step = (ts: number): void => {
      const last = lastTsRef.current;
      lastTsRef.current = ts;
      if (last !== null) {
        const dt = (ts - last) * speedRef.current;
        let next = msRef.current + dt;
        if (next >= TOTAL_MS) {
          next = TOTAL_MS;
          msRef.current = next;
          onSeek(next);
          setPlaying(false);
          return;
        }
        msRef.current = next;
        onSeek(next);
      }
      rafRef.current = requestAnimationFrame(step);
    };
    rafRef.current = requestAnimationFrame(step);
    return () => {
      if (rafRef.current !== null) {
        cancelAnimationFrame(rafRef.current);
        rafRef.current = null;
      }
      lastTsRef.current = null;
    };
  }, [playing, onSeek]);

  /** 当前时刻（插值后的位姿 + 节点） */
  const sampled = useMemo<TraceSample | null>(() => {
    if (samples.length === 0) return null;
    return sampleTrace(samples as TraceSample[], ms);
  }, [samples, ms]);

  const activeNode = useMemo(() => activeNodeAt(program, ms), [program, ms]);

  // 节点变化通知
  const lastNodeRef = useRef<string | null>(null);
  useEffect(() => {
    const id = activeNode?.id ?? null;
    if (lastNodeRef.current !== id) {
      lastNodeRef.current = id;
      onNodeChange?.(id);
    }
  }, [activeNode, onNodeChange]);

  const traceSpan = samples.length > 0 ? samples[samples.length - 1] : undefined;
  const traceEndMs = traceSpan === undefined ? 0 : traceSpan.ms;
  const covered = traceEndMs >= ms;

  /** 滑块拖动 */
  const handleSlider = useCallback(
    (ev: React.ChangeEvent<HTMLInputElement>) => {
      const next = clampMs(Number(ev.target.value));
      onSeek(next);
    },
    [onSeek],
  );

  /** 复位到 0 */
  const handleReset = useCallback(() => {
    stop();
    onSeek(0);
  }, [onSeek, stop]);

  /** 跳到 trace 末尾 */
  const handleEnd = useCallback(() => {
    stop();
    onSeek(Math.min(TOTAL_MS, traceEndMs));
  }, [onSeek, stop, traceEndMs]);

  return (
    <div className={`timeline-playback${className === undefined ? '' : ` ${className}`}`}>
      <div className="tp-head">
        <span className={`tp-mode-badge${replay ? ' tp-mode-badge--replay' : ' tp-mode-badge--live'}`}>
          {replay ? '回放模式（录制数据）' : '实时'}
        </span>
        {sampled !== null ? (
          <span className="tp-readout mono">
            t={ms.toFixed(0)}ms · ({sampled.x.toFixed(1)}, {sampled.y.toFixed(1)}) ·{' '}
            {((sampled.heading * 180) / Math.PI).toFixed(0)}°
          </span>
        ) : (
          <span className="tp-readout dim">无录制数据</span>
        )}
        {!covered && samples.length > 0 ? (
          <span className="tp-warn">超出录制范围（trace 到 {traceEndMs}ms）</span>
        ) : null}
        {activeNode !== undefined ? (
          <span className="tp-node mono" title={activeNode.action}>
            节点 {activeNode.id} · {activeNode.title ?? activeNode.action}
          </span>
        ) : (
          <span className="tp-node dim">无对应节点</span>
        )}
      </div>

      <div className="tp-controls">
        <button
          type="button"
          className="btn btn--sm btn--primary"
          onClick={() => {
            if (ms >= TOTAL_MS) onSeek(0);
            setPlaying((p) => !p);
          }}
          aria-label={playing ? '暂停' : '播放'}
        >
          {playing ? '暂停' : '播放'}
        </button>
        <button type="button" className="btn btn--sm btn--ghost" onClick={handleReset} aria-label="回到开头">
          ⏮
        </button>
        <button type="button" className="btn btn--sm btn--ghost" onClick={handleEnd} aria-label="跳到结尾">
          ⏭
        </button>

        <input
          className="tp-slider"
          type="range"
          min={0}
          max={TOTAL_MS}
          step={10}
          value={Math.round(ms)}
          onChange={handleSlider}
          aria-label="回放时间轴"
        />

        <div className="segmented tp-speed" role="group" aria-label="播放速度">
          {SPEEDS.map((s) => (
            <button
              key={s}
              type="button"
              className={`segmented-item${speed === s ? ' is-active' : ''}`}
              onClick={() => setSpeed(s)}
              aria-pressed={speed === s}
            >
              {s}x
            </button>
          ))}
        </div>
      </div>

      <div className="tp-ticks" aria-hidden="true">
        {[0, 5000, 10000, 15000, 20000, 25000, 30000].map((t) => (
          <span key={t} className="tp-tick mono">
            {(t / 1000).toFixed(0)}s
          </span>
        ))}
      </div>
    </div>
  );
}

export default TimelinePlayback;
