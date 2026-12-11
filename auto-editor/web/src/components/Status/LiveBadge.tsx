/**
 * 连接状态徽标（`ws` / `mock` / `closed`）—— 三色。
 *
 * `ws`   = 已连上机器人 WebSocket（绿色）
 * `mock` = 本地模拟数据（黄色）
 * `closed` / `connecting` = 未连接（红色 / 黄色脉冲）
 */

import type { ReactElement } from 'react';
import type { TransportKind, TransportStatus } from '../../transport';
import './LiveBadge.css';

/** 徽标要展示的三种状态 */
export type BadgeKind = 'ws' | 'mock' | 'closed';

export interface LiveBadgeProps {
  /** 传输通道种类 */
  transportKind: TransportKind;
  /** 通道状态 */
  status: TransportStatus;
  /** 可选：覆盖自动推导的展示状态 */
  kind?: BadgeKind;
  /** 可选：额外的说明文字（展示在徽标后） */
  detail?: string;
  /** 紧凑模式（只显示短标签） */
  compact?: boolean;
}

/** 由通道种类 + 状态推导展示状态 */
export function badgeKindOf(transportKind: TransportKind, status: TransportStatus): BadgeKind {
  if (status !== 'open') return 'closed';
  return transportKind === 'ws' ? 'ws' : 'mock';
}

const LABEL: Record<BadgeKind, string> = {
  ws: 'WS 实时',
  mock: 'MOCK 模拟',
  closed: '未连接',
};

const TITLE: Record<BadgeKind, string> = {
  ws: '已连接机器人 WebSocket，数据为实时遥测',
  mock: '未连接机器人，正在使用本地模拟数据（可无机器人演示）',
  closed: '通道未打开',
};

/**
 * 连接状态徽标。
 */
export function LiveBadge(props: LiveBadgeProps): ReactElement {
  const { transportKind, status, kind, detail, compact = false } = props;
  const resolved = kind ?? badgeKindOf(transportKind, status);
  const connecting = status === 'connecting';

  return (
    <span
      className={`live-badge live-badge--${resolved}${connecting ? ' live-badge--connecting' : ''}`}
      title={TITLE[resolved]}
      role="status"
      aria-live="polite"
    >
      <span className="live-badge-dot" aria-hidden="true" />
      <span className="live-badge-text">{compact ? resolved.toUpperCase() : LABEL[resolved]}</span>
      {detail !== undefined ? <span className="live-badge-detail">{detail}</span> : null}
    </span>
  );
}

export default LiveBadge;
