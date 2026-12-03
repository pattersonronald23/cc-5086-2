import { simulate, SIM_DT } from './physics.js';

// 录制关键操作（每拍的踏板/偏置输入），存作回放
export class Recorder {
  constructor(scenario) {
    this.scenario = scenario;
    this.inputs = [];
  }

  push(input) {
    this.inputs.push({ pedal: input.pedal, bias: input.bias });
  }

  finish(run) {
    return {
      scenario: this.scenario,
      dt: SIM_DT,
      inputs: this.inputs,
      events: run.events.map((e) => ({ ...e })),
      result: { stopX: run.x, escaped: run.escaped, t: run.t },
    };
  }
}

// 回放：用录下的输入重新仿真，可逐步查看每拍状态与前后轴锁死位置
export class ReplayPlayer {
  constructor(replay) {
    this.replay = replay;
    const { run, frames } = simulate(replay.scenario, replay.inputs, replay.dt);
    this.run = run;
    this.frames = frames;
    this.i = 0;
    this.lockFrameIndices = [...new Set(run.events.filter((e) => e.type === 'lock').map((e) => e.frameIndex))];
  }

  get length() {
    return this.frames.length;
  }

  get frame() {
    return this.frames[this.i] ?? null;
  }

  get lockEvents() {
    return this.run.events.filter((e) => e.type === 'lock');
  }

  seek(i) {
    this.i = Math.max(0, Math.min(i, this.frames.length - 1));
    return this.frame;
  }

  step(n = 1) {
    return this.seek(this.i + n);
  }

  nextLock() {
    const idx = this.lockFrameIndices.find((k) => k > this.i);
    return this.seek(idx ?? this.frames.length - 1);
  }

  // 首次抱死的轮轴对回当拍法向载荷
  firstLockInfo() {
    const ev = this.lockEvents[0];
    if (!ev) return null;
    const frame = this.frames[ev.frameIndex];
    return { event: ev, frame, loads: frame ? frame.loads : null };
  }
}

export function serializeReplay(replay) {
  return JSON.stringify({
    scenarioId: replay.scenario.id,
    inputs: replay.inputs,
    result: replay.result,
  });
}

export function deserializeReplay(json, scenarioById) {
  const data = JSON.parse(json);
  const scenario = scenarioById[data.scenarioId];
  if (!scenario) return null;
  return { scenario, dt: SIM_DT, inputs: data.inputs, result: data.result };
}
