import { useEffect, useMemo, useRef } from 'react';
import { useStudio, useStudioStore } from '../store/StudioContext';
import { useStudio as useStudioAlias } from '../store/StudioContext';
import { Badge, Empty, Panel, Toggle } from './controls';
import { copyText, downloadText, safeFileName } from './files';

const VISUALIZER_URL = `${import.meta.env.BASE_URL}visualizer/index.html`;

interface BridgeMessage {
  source?: string;
  type?: string;
  ok?: boolean;
  error?: string;
  path?: unknown;
}

/**
 * Same-origin iframe hosting the RR-Visualizer-Standalone build. The bridge
 * script inside the iframe speaks `auto-studio` postMessage frames; this
 * component only translates those frames into store state.
 */
export function VisualizerView() {
  const store = useStudioStore();
  const state = useStudio();
  const iframeRef = useRef<HTMLIFrameElement>(null);
  const latestPath = useRef(state.program.paths[state.selectedPathId ?? ''] ?? null);
  latestPath.current = state.program.paths[state.selectedPathId ?? ''] ?? null;
  const selectedPathId = state.selectedPathId;
  const selectedDoc = selectedPathId ? state.program.paths[selectedPathId] : undefined;

  const post = (type: string, extra: Record<string, unknown> = {}) => {
    const target = iframeRef.current?.contentWindow;
    if (!target) return;
    target.postMessage({ source: 'auto-studio', type, ...extra }, window.location.origin);
  };

  useEffect(() => {
    const onMessage = (event: MessageEvent) => {
      if (event.origin !== window.location.origin) return;
      if (iframeRef.current?.contentWindow && event.source !== iframeRef.current.contentWindow) return;
      const message = event.data as BridgeMessage;
      if (!message || message.source !== 'rr-visualizer') return;
      switch (message.type) {
        case 'ready':
          store.setVisualizerReady(true);
          break;
        case 'loaded':
          store.markVisualizerLoaded(Boolean(message.ok), message.error);
          break;
        case 'path-exported':
          if (message.path) store.importPathFromVisualizer(message.path);
          break;
        default:
          break;
      }
    };
    window.addEventListener('message', onMessage);
    return () => window.removeEventListener('message', onMessage);
  }, [store]);

  useEffect(() => {
    if (state.visualizerReady) return;
    const sendPing = () => post('ping');
    sendPing();
    const timer = window.setInterval(sendPing, 700);
    return () => window.clearInterval(timer);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [state.visualizerReady]);

  useEffect(() => {
    if (!state.visualizerReady) return;
    const path = latestPath.current;
    if (!path) return;
    post('load-path', { path });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [state.visualizerReady, state.selectedPathId, state.visualizerLoadNonce]);

  useEffect(() => {
    if (state.visualizerExportNonce <= 0 || !state.visualizerReady) return;
    post('request-export');
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [state.visualizerExportNonce, state.visualizerReady]);

  const segmentCount = useMemo(() => {
    if (!selectedDoc) return 0;
    return Array.isArray(selectedDoc.sequence)
      ? selectedDoc.sequence.filter((item) => item.kind === 'path').length
      : Array.isArray(selectedDoc.lines)
        ? selectedDoc.lines.length
        : 0;
  }, [selectedDoc]);

  return (
    <div className="visualizer-view">
      <Panel
        title="RR 可视化器 · 路径编辑"
        subtitle={`同源 iframe · ${VISUALIZER_URL}`}
        actions={
          <div className="viz-status">
            <Badge tone={state.visualizerReady ? 'ok' : 'warn'}>
              {state.visualizerReady ? '桥接已就绪' : '等待可视化器 ready'}
            </Badge>
            {selectedPathId && <Badge tone="accent">{selectedPathId}</Badge>}
          </div>
        }
      >
        <div className="viz-toolbar">
          <button
            className="btn"
            disabled={!state.visualizerReady || !selectedDoc}
            onClick={() => store.loadPathInVisualizer()}
            title="把当前选中的路径 JSON 发给可视化器"
          >
            在可视化器中编辑当前路径
          </button>
          <button
            className="btn"
            disabled={!state.visualizerReady}
            onClick={() => store.requestVisualizerExport()}
            title="要求可视化器导出当前路径 JSON，收到后写入程序 paths"
          >
            从可视化器导入路径
          </button>
          <Toggle
            checked={state.autoAddVisualizerNode}
            onChange={(value) => store.setAutoAddVisualizerNode(value)}
            label="导入时自动添加 motion.followPath 节点"
          />
          <span className="grow" />
          <button className="btn btn-ghost" onClick={() => store.importPathDocument(examplePathDoc(), 'demo-field.pp.json', true)}>
            导入示例路径（离线演示）
          </button>
        </div>
        <div className="viz-frame-wrap">
          <iframe
            ref={iframeRef}
            className="viz-frame"
            title="RR Visualizer"
            src={VISUALIZER_URL}
            onLoad={() => {
              store.setVisualizerReady(false);
              try {
                iframeRef.current?.contentWindow?.postMessage({ source: 'auto-studio', type: 'ping' }, window.location.origin);
              } catch {
                /* ignore */
              }
            }}
          />
        </div>
        <div className="viz-help">
          <p>
            可视化器内：点击 <b>Import JSON</b> 导入下方的 <code>.pp.json</code>，两点连线形成分段，点 <b>Export JSON</b>{' '}
            会通过桥接自动回传并写入程序 <code>paths</code>。也可在下方路径列表里下载 JSON，再在可视化器里导入。
          </p>
          <p className="muted">
            导入路径不会修改可视化器源码。分段/路线编辑在 iframe 内完成；起始时间在“时间轴”的路径泳道调整（写回节点
            startMs/endMs）。
          </p>
        </div>
      </Panel>

      <Panel
        title="程序中的路径"
        subtitle={selectedPathId ? `当前 ${selectedPathId} · ${segmentCount} 个分段` : '当前程序没有路径'}
        actions={
          <div className="row">
            <button className="btn btn-small" onClick={() => store.newPath()}>
              新建空路径
            </button>
            <button className="btn btn-small" onClick={() => store.loadPathInVisualizer()} disabled={!selectedDoc || !state.visualizerReady}>
              发送到可视化器
            </button>
          </div>
        }
      >
        {state.visualizerReady && !selectedDoc && Object.keys(state.program.paths).length === 0 && (
          <Empty>还没有路径。新建空路径、导入示例，或在可视化器中导出路径。</Empty>
        )}
        {Object.keys(state.program.paths).length === 0 && (
          <div className="path-empty-actions">
            <button className="btn btn-accent" onClick={() => store.importPathDocument(examplePathDoc(), 'demo-field.pp.json', true)}>
              导入离线示例路径
            </button>
            <button className="btn" onClick={() => store.newPath()}>
              新建空路径
            </button>
          </div>
        )}
        <div className="path-list">
          {Object.entries(state.program.paths).map(([id, doc]) => {
            const segments = Array.isArray(doc.sequence)
              ? doc.sequence.filter((item) => item.kind === 'path').length
              : Array.isArray(doc.lines)
                ? doc.lines.length
                : 0;
            const start = doc.startPoint;
            return (
              <div className={`path-row ${selectedPathId === id ? 'selected' : ''}`} key={id} onClick={() => store.selectPath(id)}>
                <div className="path-row-main">
                  <span className="path-id mono">{id}</span>
                  <Badge tone="muted">v{String(doc.version)}</Badge>
                  <span className="muted">{segments} 段</span>
                  {start && (
                    <span className="muted mono">
                      start ({start.x}, {start.y}, {start.headingDeg}°)
                    </span>
                  )}
                </div>
                <div className="path-row-actions" onClick={(event) => event.stopPropagation()}>
                  <button className="btn btn-ghost btn-small" onClick={() => store.selectPath(id)}>
                    选中
                  </button>
                  <button
                    className="btn btn-ghost btn-small"
                    onClick={() => downloadText(`${safeFileName(id)}.pp.json`, JSON.stringify(doc, null, 2))}
                  >
                    下载 .pp.json
                  </button>
                  <button
                    className="btn btn-ghost btn-small"
                    onClick={async () => {
                      const ok = await copyText(JSON.stringify(doc, null, 2));
                      store.setNoticeText(ok ? 'success' : 'warning', ok ? '路径 JSON 已复制，可到可视化器导入' : '复制失败');
                    }}
                  >
                    复制 JSON
                  </button>
                  <button
                    className="btn btn-ghost btn-small"
                    disabled={!state.pick}
                    title={state.pick ? '把当前选点位姿写入 startPoint' : '没有可用选点位姿'}
                    onClick={() => store.applyPickToPathStart(id)}
                  >
                    用选点写 startPoint
                  </button>
                  <button
                    className="btn btn-ghost btn-small danger"
                    onClick={() => {
                      if (window.confirm(`删除路径 ${id}？引用它的节点将校验失败。`)) store.deletePath(id);
                    }}
                  >
                    删除
                  </button>
                </div>
              </div>
            );
          })}
        </div>
      </Panel>
    </div>
  );
}

function examplePathDoc(): Record<string, unknown> {
  return {
    version: '4.0',
    coordinateSystem: 'roadrunner',
    startPoint: { x: 0, y: 0, headingDeg: 0, locked: true },
    shapes: [],
    lines: [
      {
        id: 'line-1',
        name: '分段 1',
        kind: 'atomic',
        route: 'strafeTo',
        headingMode: 'tangent',
        endPoint: { x: 12, y: 0, headingDeg: 0 },
      },
      {
        id: 'line-2',
        name: '分段 2',
        kind: 'atomic',
        route: 'splineTo',
        headingMode: 'tangent',
        endPoint: { x: 24, y: 8, headingDeg: 30 },
      },
    ],
    sequence: [
      { kind: 'wait', durationMs: 500 },
      { kind: 'path', lineId: 'line-1' },
      { kind: 'wait', durationMs: 300 },
      { kind: 'path', lineId: 'line-2' },
    ],
  };
}
