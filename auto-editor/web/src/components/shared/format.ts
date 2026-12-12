/**
 * 展示层格式化小工具（不依赖 React / DOM，纯函数）。
 *
 * 时间轴、调色板、检查器共用一套「毫秒怎么写给人看」的口径，避免三处各写一遍
 * 导致 `2500ms` / `2.5s` 混排。
 */

/** 把毫秒写成人类可读：`800ms` / `2.5s` / `0ms` */
export function fmtMs(ms: number): string {
  if (!Number.isFinite(ms)) return '—';
  if (Math.abs(ms) < 1000) return `${Math.round(ms)}ms`;
  const s = ms / 1000;
  const text = Number.isInteger(s) ? String(s) : s.toFixed(2).replace(/0+$/, '').replace(/\.$/, '');
  return `${text}s`;
}

/** 秒表口径（两位小数，`1.50`）—— 标尺 / 状态条用 */
export function fmtSec(ms: number): string {
  if (!Number.isFinite(ms)) return '—';
  return (ms / 1000).toFixed(2);
}

/** 数值夹取（min 缺省 = -Infinity，max 缺省 = Infinity） */
export function clampNum(v: number, min = -Infinity, max = Infinity): number {
  if (!Number.isFinite(v)) return min;
  return Math.min(Math.max(v, min), max);
}

/** 截断长文本并补省略号 */
export function truncate(src: string, max: number): string {
  return src.length <= max ? src : `${src.slice(0, Math.max(0, max - 1))}…`;
}

/** 数字输入框里的紧凑写法（最多 4 位小数，去浮点噪声） */
export function tightNumber(v: number): string {
  if (!Number.isFinite(v)) return '0';
  if (Number.isInteger(v)) return String(v);
  return String(Number(v.toFixed(4)));
}
