import { useEffect, useMemo, useRef, useState, type PointerEvent as ReactPointerEvent } from 'react';
import type { TimelineBlock } from '../timeline/model';
import { TIMELINE_MS, applyWindowDrag, makeProgramTimeline, type DragMode } from '../timeline/model';
import { useStudio, useStudioStore } from '../store/StudioContext';
import { Badge, DraftNumber, Empty, Panel } from './controls';
import { formatMs } from './labels';

interface Preview {
  nodeId: string;
  startMs: number;
  endMs: number;
}

const TICKS = Array.from({ length: 31 }, (_, second) => second);

function TopRuler() {
  return (
    <div className="tl-ruler">
      {TICKS.map((second) => (
        <div
          key={second}
          className={`tl-tick ${second % 5 === 0 ? 'major' : ''}`}
          style={{ left: `${(second / 30) * 100}%` }}
        >
          {second % 5 === 0 && <span>{second}s</span>}
        </div>
      ))}
    </div>
  );
}

export function Timeline() {
  const store = useStudioStore();
  const state = useStudio();
  const model = useMemo(() => makeProgramTimeline(state.program, state.registry), [state.program, state.registry]);
  const trackRef = useRef<HTMLDivElement>(null);
  const [preview, setPreview] = useState<Preview | null>(null);
  const previewRef = useRef<Preview | null>(null);
  const [selectedBlock, setSelectedBlock] = useState<string | null>(null);

  useEffect(() => {
    previewRef.current = preview;
  }, [preview]);

  const allBlocks = model.lanes.flatMap((lane) => lane.blocks);
  const selected =
    allBlocks.find((block) => block.nodeId === selectedBlock) ??
    allBlocks.find((block) => block.nodeId === state.selectedNodeId) ??
    null;
  const selectedPathBlock = selected && selected.action === 'motion.followPath' ? selected : null;

  const beginDrag = (event: ReactPointerEvent, block: TimelineBlock, mode: DragMode) => {
    if (!block.editable || event.button !== 0) return;
    event.preventDefault();
    event.stopPropagation();
    store.selectNode(block.nodeId);
    setSelectedBlock(block.nodeId);
    const track = trackRef.current;
    if (!track) return;
    const width = track.getBoundingClientRect().width || 1;
    const startX = event.clientX;
    const originStart = block.startMs;
    const originEnd = block.endMs;
    let latest: Preview = { nodeId: block.nodeId, startMs: originStart, endMs: originEnd };
    setPreview(latest);
    previewRef.current = latest;

    const onMove = (move: PointerEvent) => {
      const deltaMs = ((move.clientX - startX) / width) * TIMELINE_MS;
      const next = applyWindowDrag(originStart, originEnd, mode, deltaMs);
      latest = { nodeId: block.nodeId, ...next };
      previewRef.current = latest;
      setPreview(latest);
    };
    const onUp = () => {
      window.removeEventListener('pointermove', onMove);
      window.removeEventListener('pointerup', onUp);
      window.removeEventListener('pointercancel', onUp);
      const final = previewRef.current;
      if (final) store.setNodeWindow(final.nodeId, final.startMs, final.endMs);
      setPreview(null);
      previewRef.current = null;
    };
    window.addEventListener('pointermove', onMove);
    window.addEventListener('pointerup', onUp);
    window.addEventListener('pointercancel', onUp);
  };

  const shownStart = (block: TimelineBlock) =>
    preview && preview.nodeId === block.nodeId ? preview.startMs : block.startMs;
  const shownEnd = (block: TimelineBlock) =>
    preview && preview.nodeId === block.nodeId ? preview.endMs : block.endMs;

  return (
    <div className="timeline-view">
      <Panel
        title="程序时间轴"
        subtitle="路径泳道：整条导入路径为一个可拖动块（内部显示分段）。拖动块移动起止时间，拖左右边缘单独改起点/终点。"
        actions={
          <div className="tl-legend">
            <Badge tone="accent">路径</Badge>
            <span className="muted">0–30 s · 吸附 100 ms</span>
          </div>
        }
      >
        <div className="tl-scroll">
          <div className="tl-inner">
            <div className="tl-label-col">
              <div className="tl-label-spacer" />
              {model.lanes.map((lane) => (
                <div className="tl-lane-label" key={lane.key}>
                  <span>{lane.label}</span>
                  <span className="muted">{lane.blocks.length}</span>
                </div>
              ))}
            </div>
            <div className="tl-track-col">
              <TopRuler />
              <div className="tl-track" ref={trackRef}>
                {TICKS.filter((second) => second % 5 === 0).map((second) => (
                  <div
                    key={second}
                    className="tl-grid"
                    style={{ left: `${(second / 30) * 100}%` }}
                  />
                ))}
                {model.lanes.map((lane) => (
                  <div className={`tl-lane ${lane.key === 'path' ? 'tl-lane-path' : ''}`} key={lane.key}>
                    {lane.blocks.length === 0 && lane.key === 'path' && (
                      <div className="tl-empty">暂无路径块：添加 motion.followPath 节点并绑定路径后显示；可拖动。</div>
                    )}
                    {lane.blocks.map((block) => {
                      const start = shownStart(block);
                      const end = shownEnd(block);
                      const left = (start / TIMELINE_MS) * 100;
                      const width = Math.max(0.8, ((end - start) / TIMELINE_MS) * 100);
                      const isSelected = selected?.nodeId === block.nodeId;
                      const previewing = preview?.nodeId === block.nodeId;
                      return (
                        <div
                          key={block.nodeId}
                          className={`tl-block ${block.editable ? 'editable' : ''} ${isSelected ? 'selected' : ''} ${
                            previewing ? 'dragging' : ''
                          } ${block.action === 'motion.followPath' ? 'path-block' : ''}`}
                          style={{ left: `${left}%`, width: `${width}%` }}
                          title={`${block.label}\n节点 ${block.nodeId}\n${formatMs(start)} – ${formatMs(end)}\n${
                            block.editable ? '拖动移动；拖边缘改起止' : '顺序估算（只读）'
                          }`}
                          onPointerDown={(event) => {
                            if (block.editable) beginDrag(event, block, 'move');
                            else {
                              store.selectNode(block.nodeId);
                              setSelectedBlock(block.nodeId);
                            }
                          }}
                          onClick={() => {
                            store.selectNode(block.nodeId);
                            setSelectedBlock(block.nodeId);
                            if (block.pathId) store.selectPath(block.pathId);
                          }}
                        >
                          {block.editable && (
                            <span
                              className="tl-handle left"
                              title="拖动修改起点"
                              onPointerDown={(event) => beginDrag(event, block, 'start')}
                            />
                          )}
                          <span className="tl-block-label">{block.label}</span>
                          {block.segments && block.segments.length > 0 && block.segmentHorizonMs && (
                            <span className="tl-segments">
                              <span className="tl-segments-inner">
                                {block.segments.map((segment) => (
                                  <span
                                    key={segment.name + segment.startMs}
                                    className="tl-segment"
                                    style={{
                                      left: `${Math.max(0, (segment.startMs / block.segmentHorizonMs!) * 100)}%`,
                                      width: `${Math.max(1, (segment.durationMs / block.segmentHorizonMs!) * 100)}%`,
                                    }}
                                    title={`${segment.name} · ${formatMs(segment.startMs)} + ${formatMs(segment.durationMs)}`}
                                  />
                                ))}
                              </span>
                            </span>
                          )}
                          {block.editable && (
                            <span
                              className="tl-handle right"
                              title="拖动修改终点"
                              onPointerDown={(event) => beginDrag(event, block, 'end')}
                            />
                          )}
                        </div>
                      );
                    })}
                  </div>
                ))}
              </div>
            </div>
          </div>
        </div>
      </Panel>

      <div className="timeline-details">
        <Panel title="所选路径块" subtitle={selected ? `节点 ${selected.nodeId}` : '在时间轴上点选一个路径块'}>
          {selected ? (
            <div className="tl-detail-grid">
              <div className="kv">
                <span className="k">动作</span>
                <span className="v mono">{selected.action}</span>
              </div>
              <div className="kv">
                <span className="k">路径</span>
                <span className="v mono">{selected.pathId ?? '（未绑定）'}</span>
              </div>
              <div className="kv">
                <span className="k">开始</span>
                <span className="v">{formatMs(shownStart(selected))}</span>
              </div>
              <div className="kv">
                <span className="k">结束</span>
                <span className="v">{formatMs(shownEnd(selected))}</span>
              </div>
              {selectedPathBlock && (
                <>
                  <label className="inline-field">
                    <span>起点 (ms)</span>
                    <DraftNumber
                      value={shownStart(selectedPathBlock)}
                      min={0}
                      max={29_800}
                      step={100}
                      onCommit={(value) => store.setNodeWindow(selectedPathBlock.nodeId, value, shownEnd(selectedPathBlock))}
                    />
                  </label>
                  <label className="inline-field">
                    <span>终点 (ms)</span>
                    <DraftNumber
                      value={shownEnd(selectedPathBlock)}
                      min={200}
                      max={30_000}
                      step={100}
                      onCommit={(value) => store.setNodeWindow(selectedPathBlock.nodeId, shownStart(selectedPathBlock), value)}
                    />
                  </label>
                </>
              )}
              {selected.segments && selected.segments.length > 0 && (
                <div className="tl-segment-list">
                  {selected.segments.map((segment) => (
                    <span className="chip" key={segment.name + segment.startMs}>
                      {segment.name} · {(segment.startMs / 1000).toFixed(1)}s +{' '}
                      {(segment.durationMs / 1000).toFixed(1)}s
                    </span>
                  ))}
                </div>
              )}
            </div>
          ) : (
            <Empty>点击路径泳道中的块查看并编辑 startMs / endMs。</Empty>
          )}
        </Panel>
        <Panel title="时间轴说明">
          <ul className="hints">
            <li>路径块与 motion.followPath 节点一一对应；同一 path 被多个节点引用时显示多个块。</li>
            <li>拖动整块移动开始与结束时间；左右边缘手柄分别修改 startMs / endMs。</li>
            <li>时间写入节点的 startMs/endMs（毫秒），随程序保存/导出/导回；缺省时按执行顺序估算。</li>
            <li>块内小格为该路径全部分段在路径自身时间上的位置。分段编辑留给可视化器，时间轴只调整整块窗口。</li>
          </ul>
        </Panel>
      </div>
    </div>
  );
}
