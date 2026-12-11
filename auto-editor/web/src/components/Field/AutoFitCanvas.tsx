/**
 * 自适应画布容器 —— 从 `dashboard-client/src/components/Canvas/AutoFitCanvas.tsx` **移植**。
 *
 * 原实现是 class + `ResizeObserver`；这里改成 `forwardRef` + hooks，**行为完全一致**：
 * - 容器 `div` 撑满（`width:100%`，高度默认 `100%`）；
 * - `ResizeObserver` 观察容器，尺寸一变就按 `devicePixelRatio` 设置 canvas 的
 *   像素尺寸（`canvas.width/height`）与 CSS 尺寸（`style.width/height`）；
 * - 设完尺寸后回调 `onResize()` —— 调用方在那里构造/复用渲染器并重画。
 *
 * 注意：`canvas.width = w` 会清空画布并把 2d 上下文变换复位，所以 `onResize` 里必须重画。
 */

import { forwardRef, useCallback, useEffect, useRef } from 'react';
import type { ForwardedRef, ReactElement } from 'react';

export interface AutoFitCanvasProps {
  /** 尺寸变化后回调（此时 canvas 的像素尺寸已经更新） */
  onResize?: () => void;
  /** 容器高度，默认 `100%` */
  containerHeight?: string;
  /** 透传给 canvas 的类名 */
  className?: string;
  /** canvas 的无障碍标签 */
  ariaLabel?: string;
}

function AutoFitCanvasInner(
  props: AutoFitCanvasProps,
  forwardedRef: ForwardedRef<HTMLCanvasElement>,
): ReactElement {
  const { onResize, containerHeight, className, ariaLabel } = props;

  const containerRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  // 用 ref 存回调，避免 onResize 每次渲染变化导致 ResizeObserver 重建
  const onResizeRef = useRef<(() => void) | undefined>(onResize);
  useEffect(() => {
    onResizeRef.current = onResize;
  }, [onResize]);

  /** 把自己持有的 canvas ref 与外部 ref 同步（函数 ref / 对象 ref 都支持） */
  const setCanvas = useCallback(
    (node: HTMLCanvasElement | null) => {
      canvasRef.current = node;
      if (typeof forwardedRef === 'function') forwardedRef(node);
      else if (forwardedRef !== null) forwardedRef.current = node;
    },
    [forwardedRef],
  );

  /** 按 devicePixelRatio 重设 canvas 尺寸（原 `resize()` 的逻辑） */
  const resize = useCallback((): void => {
    const container = containerRef.current;
    const canvas = canvasRef.current;
    if (container === null || canvas === null) return;

    const ratio = window.devicePixelRatio || 1;
    canvas.width = container.clientWidth * ratio;
    canvas.height = container.clientHeight * ratio;
    canvas.style.width = `${canvas.width / ratio}px`;
    canvas.style.height = `${canvas.height / ratio}px`;

    onResizeRef.current?.();
  }, []);

  useEffect(() => {
    // 首次同步尺寸（对应原 componentDidMount 里的 this.resize()）
    resize();
    const container = containerRef.current;
    if (container === null) return;
    const observer = new ResizeObserver((entries) => {
      for (const entry of entries) {
        if (entry.target === container) resize();
      }
    });
    observer.observe(container);
    return () => {
      observer.disconnect();
    };
  }, [resize]);

  return (
    <div
      ref={containerRef}
      style={{ width: '100%', height: containerHeight ?? '100%', minHeight: 0 }}
    >
      <canvas
        ref={setCanvas}
        className={className}
        role="img"
        aria-label={ariaLabel}
        style={{ display: 'block' }}
      />
    </div>
  );
}

/** 自适应画布（`ref` 指向内部 `<canvas>`） */
const AutoFitCanvas = forwardRef<HTMLCanvasElement, AutoFitCanvasProps>(AutoFitCanvasInner);
AutoFitCanvas.displayName = 'AutoFitCanvas';

export default AutoFitCanvas;
