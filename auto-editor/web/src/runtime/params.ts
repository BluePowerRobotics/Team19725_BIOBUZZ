/**
 * Browser mirror of RuntimeParams.java's apply-timing semantics.
 *
 * - live      : accepted immediately
 * - nextNode  : queued and promoted when the next node starts
 * - restart   : queued and promoted only when the program is restarted/rebuilt
 *
 * Invalid values throw and leave the previous value untouched, matching the
 * robot's `PARAM_INVALID` behaviour.
 */
import { normalizeParamValue } from '../ir/paramSpec';
import type { ParamSpec, ParamValue, ParamsStatePayload, ParamStatusItem, ProgramDoc } from '../ir/types';

export class RuntimeParamsMachine {
  private readonly specs = new Map<string, ParamSpec>();
  private readonly current = new Map<string, ParamValue>();
  private readonly snapshot = new Map<string, ParamValue>();
  private readonly pendingNext = new Map<string, ParamValue>();
  private readonly pendingRestart = new Map<string, ParamValue>();

  constructor(program: ProgramDoc, overrides: Record<string, unknown> = {}) {
    for (const spec of program.params) this.specs.set(spec.name, spec);
    for (const [name, spec] of this.specs) {
      const value = program.paramValues?.[name] ?? spec.default;
      this.current.set(name, normalizeParamValue(spec, value));
    }
    for (const [name, value] of Object.entries(overrides)) this.set(name, value);
  }

  private spec(name: string): ParamSpec {
    const spec = this.specs.get(name);
    if (!spec) throw new Error(`unknown parameter '${name}'`);
    return spec;
  }

  /** Apply a new value according to its spec.apply mode. */
  set(name: string, raw: unknown): ParamValue {
    const spec = this.spec(name);
    const value = normalizeParamValue(spec, raw);
    switch (spec.apply) {
      case 'live':
        this.current.set(name, value);
        break;
      case 'nextNode':
        this.pendingNext.set(name, value);
        break;
      case 'restart':
        this.pendingRestart.set(name, value);
        break;
      default:
        throw new Error(`unknown apply mode ${String(spec.apply)}`);
    }
    return value;
  }

  /** Promote queued nextNode values and freeze the per-node snapshot. */
  beginNode(): void {
    for (const [name, value] of this.pendingNext) this.current.set(name, value);
    this.pendingNext.clear();
    this.snapshot.clear();
    for (const [name, value] of this.current) this.snapshot.set(name, value);
  }

  /** Promote queued nextNode/restart values (used when a program starts/restarts). */
  restart(): void {
    for (const [name, value] of this.pendingNext) this.current.set(name, value);
    this.pendingNext.clear();
    for (const [name, value] of this.pendingRestart) this.current.set(name, value);
    this.pendingRestart.clear();
    this.snapshot.clear();
    for (const [name, value] of this.current) this.snapshot.set(name, value);
  }

  currentValue(name: string): ParamValue | undefined {
    return this.current.get(name);
  }

  /** Values frozen for the currently executing node. */
  snapshotValues(): Record<string, ParamValue> {
    return Object.fromEntries(this.snapshot);
  }

  currentValues(): Record<string, ParamValue> {
    return Object.fromEntries(this.current);
  }

  needsRestart(): boolean {
    return this.pendingRestart.size > 0;
  }

  status(): ParamsStatePayload {
    const params: ParamStatusItem[] = [];
    let restartRequired = false;
    for (const [name, spec] of this.specs) {
      const item: ParamStatusItem = {
        name,
        type: spec.type,
        apply: spec.apply,
        value: this.current.get(name),
        state: 'applied',
      };
      if (spec.apply === 'nextNode' && this.pendingNext.has(name)) {
        item.state = 'pending';
        item.pending = this.pendingNext.get(name);
      } else if (spec.apply === 'restart' && this.pendingRestart.has(name)) {
        item.state = 'needsRestart';
        item.pending = this.pendingRestart.get(name);
        restartRequired = true;
      }
      params.push(item);
    }
    return { params, restartRequired };
  }
}
