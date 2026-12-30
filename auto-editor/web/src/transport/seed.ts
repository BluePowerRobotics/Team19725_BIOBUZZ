import { SCHEMA } from '../ir/constants';
import type { PpDoc, ProgramDoc } from '../ir/types';

/** A small, valid v3 Road Runner path that the visualizer can also open. */
export const SAMPLE_PATH: PpDoc = {
  version: '3.0',
  coordinateSystem: 'roadrunner',
  startPoint: { x: 0, y: 0, headingDeg: 0, locked: true },
  shapes: [],
  lines: [
    {
      id: 'line-to-score',
      name: '前往得分点',
      kind: 'atomic',
      route: 'strafeTo',
      headingMode: 'tangent',
      endPoint: { x: 24, y: 0, headingDeg: 0 },
      beginTangentDeg: 0,
      endTangentDeg: 0,
    },
    {
      id: 'line-to-park',
      name: '回到停车区',
      kind: 'atomic',
      route: 'strafeTo',
      headingMode: 'tangent',
      endPoint: { x: 24, y: 24, headingDeg: 90 },
      beginTangentDeg: 90,
      endTangentDeg: 90,
    },
  ],
  sequence: [
    { kind: 'path', lineId: 'line-to-score' },
    { kind: 'wait', durationMs: 500 },
    { kind: 'path', lineId: 'line-to-park' },
  ],
};

export function sampleProgram(name = 'demo'): ProgramDoc {
  return {
    schema: SCHEMA,
    name,
    teamColor: 'RED',
    params: [
      {
        name: 'eat_seconds',
        type: 'number',
        default: 1.5,
        min: 0.05,
        max: 30,
        unit: 's',
        apply: 'live',
      },
      {
        name: 'speed',
        type: 'number',
        default: 40,
        min: 5,
        max: 80,
        unit: 'in/s',
        apply: 'nextNode',
      },
      {
        name: 'shots',
        type: 'integer',
        default: 4,
        min: 1,
        max: 10,
        apply: 'restart',
      },
    ],
    paramValues: { eat_seconds: 1.5, speed: 40, shots: 4 },
    poses: {
      start: { x: 0, y: 0, headingDeg: 0 },
      score: { x: 24, y: 0, headingDeg: 0 },
    },
    paths: { 'demo-path': JSON.parse(JSON.stringify(SAMPLE_PATH)) as PpDoc },
    nodes: [
      { id: 'intake', action: 'intake.eat', args: { seconds: { $param: 'eat_seconds' } } },
      {
        id: 'follow',
        action: 'motion.followPath',
        args: { path: 'demo-path', maxWheelVel: { $param: 'speed' } },
        startMs: 1500,
        endMs: 7500,
      },
      {
        id: 'score',
        action: 'score.cycle',
        args: { shotCount: { $param: 'shots' }, holdSec: 1.5 },
      },
      { id: 'stop', action: 'system.stop', args: {} },
    ],
    edges: [
      { from: 'intake', to: 'follow', when: 'ON_DONE' },
      { from: 'follow', to: 'score', when: 'ON_DONE' },
      { from: 'score', to: 'stop', when: 'ON_DONE' },
    ],
    entry: 'intake',
  };
}

export const SAMPLE_PROGRAM_NAME = 'demo';
