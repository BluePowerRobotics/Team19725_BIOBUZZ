import { describe, expect, it } from 'vitest';
import {
  buildPathTimeline,
  canonicalPathDoc,
  pathOverallStartMs,
  patchStartPoint,
  setPathOverallStart,
  setSegmentStartDelay,
  validatePathDocument,
} from './pp';
import type { PpDoc } from './types';
import { SAMPLE_PATH } from '../transport/seed';

function clone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T;
}

describe('.pp.json v3/v4 structure validation', () => {
  it('accepts v3 and v4 documents', () => {
    expect(validatePathDocument(clone(SAMPLE_PATH)).ok).toBe(true);
    const v4 = clone(SAMPLE_PATH) as PpDoc;
    v4.version = '4.0';
    v4.coordinateSystem = 'pp';
    expect(validatePathDocument(v4).ok).toBe(true);
  });

  it('rejects v2, unknown coordinates and malformed start points', () => {
    const v2 = { ...clone(SAMPLE_PATH), version: '2.0' };
    expect(validatePathDocument(v2).errors.some((e) => e.path === 'version')).toBe(true);

    const coord = { ...clone(SAMPLE_PATH), coordinateSystem: 'something' };
    expect(validatePathDocument(coord).errors.some((e) => e.path === 'coordinateSystem')).toBe(true);

    const start = clone(SAMPLE_PATH);
    delete (start as Partial<PpDoc>).startPoint;
    expect(validatePathDocument(start).errors.some((e) => e.path === 'startPoint')).toBe(true);
  });

  it('rejects unknown routes, heading modes and sequence references', () => {
    const route = clone(SAMPLE_PATH);
    route.lines![0]!.route = 'teleport';
    expect(validatePathDocument(route).errors.some((e) => e.message.includes('未知 route'))).toBe(true);

    const heading = clone(SAMPLE_PATH);
    heading.lines![0]!.headingMode = 'magnetic';
    expect(validatePathDocument(heading).errors.some((e) => e.message.includes('未知 headingMode'))).toBe(true);

    const sequence = clone(SAMPLE_PATH);
    sequence.sequence = [{ kind: 'path', lineId: 'not-a-line' }];
    expect(validatePathDocument(sequence).errors.some((e) => e.path === 'sequence[0].lineId')).toBe(true);
  });

  it('validates wait ranges and compound segments', () => {
    const wait = clone(SAMPLE_PATH);
    wait.lines![0]!.waitBeforeMs = 60000;
    expect(validatePathDocument(wait).errors.some((e) => e.path.endsWith('waitBeforeMs'))).toBe(true);

    const compound = {
      ...clone(SAMPLE_PATH),
      lines: [
        {
          id: 'group',
          kind: 'compound',
          segments: [
            {
              id: 'leaf',
              kind: 'atomic',
              route: 'strafeTo',
              headingMode: 'tangent',
              endPoint: { x: 1, y: 2, headingDeg: 3 },
            },
          ],
        },
      ],
      sequence: [{ kind: 'path', lineId: 'group' }],
    };
    expect(validatePathDocument(compound).ok).toBe(true);
  });
});

describe('path start-time editing', () => {
  it('writes the whole-path start as a leading wait and reads it back', () => {
    const doc = setPathOverallStart(clone(SAMPLE_PATH), 1.5);
    expect(doc.sequence?.[0]).toEqual({ kind: 'wait', durationMs: 1500 });
    expect(pathOverallStartMs(doc)).toBe(1500);
    const cleared = setPathOverallStart(doc, 0);
    expect(pathOverallStartMs(cleared)).toBe(0);
  });

  it('writes per-segment start delays before the target path item', () => {
    const doc = setSegmentStartDelay(clone(SAMPLE_PATH), 'line-to-park', 2);
    const seq = canonicalPathDoc(doc).doc.sequence ?? [];
    const park = seq.findIndex((item) => item.kind === 'path' && item.lineId === 'line-to-park');
    expect(park).toBeGreaterThan(0);
    expect(seq[park - 1]).toEqual({ kind: 'wait', durationMs: 2000 });
    expect(seq.filter((item) => item.kind === 'wait' && item.durationMs === 2000)).toHaveLength(1);

    const timeline = buildPathTimeline(doc);
    expect(timeline.lanes.find((lane) => lane.lineId === 'line-to-score')?.delayMs).toBe(0);
    expect(timeline.lanes.find((lane) => lane.lineId === 'line-to-park')?.delayMs).toBe(2000);
  });

  it('patches the embedded start point without touching other keys', () => {
    const patched = patchStartPoint(clone(SAMPLE_PATH), { x: 3, y: 4, headingDeg: 90 });
    expect(patched.startPoint).toMatchObject({ x: 3, y: 4, headingDeg: 90, locked: true });
  });
});
