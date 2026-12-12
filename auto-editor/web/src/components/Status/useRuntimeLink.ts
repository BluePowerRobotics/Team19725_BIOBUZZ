/**
 * 运行态数据桥 —— 把传输层的消息灌进 store。
 *
 * 只处理**运行态**消息（本组件负责的范围）：
 * - `telemetry`  → `setFrame`（20Hz，最新帧）
 * - `trace.data` → `setTrace`（回放用）
 * - `calib.status` / `calib.result` → `setCalib`
 * - 通道状态 → `setLinkStatus`（顶栏 / `LiveBadge` 用）
 *
 * 刻意**不碰** `registry` / `program.loaded` / `program.list` —— 那些属于编辑器侧
 * 的接线，由 Editor 组件的负责人处理，避免两处抢同一份状态。
 */

import { useEffect, useRef } from 'react';
import { createTransport, defaultTransportKind } from '../../transport';
import type { ClientMessage, ServerMessage, Transport, TransportKind } from '../../transport';
import type { Dispatch } from 'react';
import type { EditorAction } from '../../store/editor';
import { applyCalibResult, applyCalibStatus, type CalibUiState } from '../Calib/CalibPanel';

/** 运行态桥的返回值：一个发送函数（标定按钮要用） */
export interface RuntimeLink {
  /** 向服务端发一条消息（通道未就绪时静默丢弃） */
  send: (msg: ClientMessage) => void;
}

/**
 * 建立传输连接并把运行态消息写进 store。
 *
 * @param dispatch store 的 dispatch
 * @param kind     传输通道种类（`'mock'` / `'ws'`）
 * @param calib    当前标定状态（`calib.result` 要保留 recording 等字段，需要读旧值）
 */
export function useRuntimeLink(
  dispatch: Dispatch<EditorAction>,
  kind: TransportKind,
  calib: CalibUiState,
): RuntimeLink {
  const transportRef = useRef<Transport | null>(null);
  const calibRef = useRef<CalibUiState>(calib);

  useEffect(() => {
    calibRef.current = calib;
  }, [calib]);

  useEffect(() => {
    const transport = createTransport(kind);
    transportRef.current = transport;

    const offStatus = transport.onStatus((status) => {
      dispatch({
        type: 'setLinkStatus',
        status: status === 'open' ? 'online' : status === 'connecting' ? 'connecting' : 'offline',
        transportKind: kind,
      });
    });

    const offMsg = transport.onMessage((msg: ServerMessage) => {
      switch (msg.type) {
        case 'telemetry':
          dispatch({ type: 'setFrame', frame: msg });
          break;
        case 'trace.data':
          dispatch({ type: 'setTrace', samples: msg.samples });
          break;
        case 'calib.status': {
          const next = applyCalibStatus(calibRef.current, msg);
          calibRef.current = next;
          dispatch({ type: 'setCalib', patch: next });
          break;
        }
        case 'calib.result': {
          const next = applyCalibResult(calibRef.current, msg);
          calibRef.current = next;
          dispatch({ type: 'setCalib', patch: next });
          break;
        }
        default:
          // 其余消息属于编辑器侧，不在这里处理
          break;
      }
    });

    transport.connect();

    return () => {
      offStatus();
      offMsg();
      transport.close();
      transportRef.current = null;
      // 断开后清掉实时帧，避免 UI 显示过期数据
      dispatch({ type: 'setFrame', frame: null });
      dispatch({ type: 'setLinkStatus', status: 'offline', transportKind: defaultTransportKind() });
    };
  }, [dispatch, kind]);

  return {
    send: (msg: ClientMessage): void => {
      transportRef.current?.send(msg);
    },
  };
}

export default useRuntimeLink;
