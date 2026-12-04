// 调校界面的会话状态与操作流程（与渲染/Canvas 解耦）。
// game.js 的图形入口与无头入口/测试都通过 BenchSession 驱动同一条
// stepRun → evaluateBrakeStep 执行顺序；计时赛/CLI 则直接用 physics.simulate。

import { SIM_DT, createRun, stepRun, idealFrontBias } from './physics.js';
import { evaluateRun, comparePresets } from './scenarios.js';
import { Recorder, ReplayPlayer, serializeReplay, deserializeReplay } from './replay.js';

const storageKey = (id) => `brake-balance:replay:${id}`;
const RADIUS_MIN = 0.22;
const RADIUS_MAX = 0.45;

export class BenchSession {
  constructor(scenario, { scenarioById = null } = {}) {
    this.scenarioById = scenarioById;
    this.scenario = scenario;
    this.logs = [];
    this.pedalLevel = 0;
    this.spaceHeld = false;
    this.bias = idealFrontBias(scenario.vehicle);
    this.mode = 'drive'; // 'drive' | 'replay'
    this.replayPlaying = false;
    this.evaluation = null;
    this.compareResult = null;
    this.replayData = null;
    this.player = null;
    this.run = null;
    this.recorder = null;
    this.resetRun();
  }

  log(msg) {
    this.logs.push(msg);
    if (this.logs.length > 40) this.logs.shift();
  }

  setScenario(scenario) {
    this.scenario = scenario;
    this.pedalLevel = 0;
    this.spaceHeld = false;
    this.bias = idealFrontBias(scenario.vehicle);
    this.replayData = null;
    this.resetRun();
  }

  resetRun() {
    this.run = createRun(this.scenario);
    this.recorder = new Recorder(this.scenario);
    this.evaluation = null;
    this.compareResult = null;
    this.player = null;
    this.mode = 'drive';
    this.replayPlaying = false;
    this.log(`—— ${this.scenario.name}：${this.scenario.goalText}`);
  }

  finishRun() {
    this.evaluation = evaluateRun(this.run);
    this.replayData = this.recorder.finish(this.run);
    try {
      localStorage.setItem(storageKey(this.scenario.id), serializeReplay(this.replayData));
    } catch { /* 无存储环境 */ }
    this.log(`停车点 x=${this.run.x.toFixed(1)} m｜${this.evaluation.verdict}｜得分 ${this.evaluation.score}`);
    for (const line of this.evaluation.lines) this.log(line);
  }

  loadSavedReplay() {
    try {
      const raw = localStorage.getItem(storageKey(this.scenario.id));
      if (!raw) return null;
      return deserializeReplay(raw, this.scenarioById ?? {});
    } catch {
      return null;
    }
  }

  enterReplay(autoplay) {
    const data = this.replayData ?? this.loadSavedReplay();
    if (!data) {
      this.log('暂无回放：先完成一次制动，关键操作会自动存作回放。');
      return false;
    }
    this.replayData = data;
    this.player = new ReplayPlayer(data);
    this.mode = 'replay';
    this.replayPlaying = autoplay;
    this.log(`进入重播（${this.player.length} 拍）：. 步进，L 跳到下一锁死，R 重试。`);
    return true;
  }

  toggleReplay() {
    if (this.mode === 'replay') {
      this.replayPlaying = !this.replayPlaying;
      return;
    }
    this.enterReplay(true);
  }

  stepReplay() {
    if (this.mode !== 'replay') { this.enterReplay(false); return; }
    this.replayPlaying = false;
    this.player.step(1);
  }

  jumpNextLock() {
    if (this.mode !== 'replay') { this.enterReplay(false); return; }
    this.replayPlaying = false;
    this.player.nextLock();
  }

  runCompare() {
    this.compareResult = comparePresets(this.scenario, 1);
    const s = this.compareResult.stable;
    const d = this.compareResult.shortest;
    const firstLock = (r) => (r.locks[0]
      ? `${r.locks[0].axle === 'front' ? '前' : '后'}轴先锁@${r.locks[0].x.toFixed(1)}m`
      : '无抱死');
    this.log('对比演示（过标线同踩 100% 重刹）：');
    this.log(`  稳定转向 前${(s.preset.front * 100).toFixed(1)}% → 停于 ${s.stopX.toFixed(1)} m（${firstLock(s)}）`);
    this.log(`  最短距离 前${(d.preset.front * 100).toFixed(1)}% → 停于 ${d.stopX.toFixed(1)} m（${firstLock(d)}）`);
    this.log(`  结论：最短距离方案少滑 ${this.compareResult.delta.toFixed(1)} m。`);
  }

  currentInput() {
    return { pedal: this.spaceHeld ? 1 : this.pedalLevel, bias: this.bias };
  }

  // 推进一个仿真拍。input 缺省读图形输入状态；无头入口可注入同构输入序列。
  tick(dt = SIM_DT, input = null) {
    if (this.mode === 'drive') {
      if (!this.run.finished) {
        const inp = input ?? this.currentInput();
        this.recorder.push(inp);
        stepRun(this.run, inp, dt);
        if (this.run.finished) this.finishRun();
      }
    } else if (this.mode === 'replay' && this.replayPlaying && this.player) {
      if (this.player.i < this.player.length - 1) this.player.step(1);
      else this.replayPlaying = false;
    }
  }

  get frame() {
    return this.mode === 'replay' && this.player ? this.player.frame : this.run.frame;
  }

  get events() {
    return this.mode === 'replay' && this.player ? this.player.run.events : this.run.events;
  }

  get rearRadius() {
    const r = this.scenario.vehicle.wheelRadius;
    return typeof r === 'number' ? r : (r.rear ?? 0.34);
  }

  setRearRadius(m) {
    const rear = Math.min(RADIUS_MAX, Math.max(RADIUS_MIN, Number(m)));
    const cur = this.scenario.vehicle.wheelRadius;
    const front = typeof cur === 'number' ? cur : (cur.front ?? 0.34);
    this.scenario.vehicle.wheelRadius = { front, rear: +rear.toFixed(3) };
    this.log(`后轮半径 → ${rear.toFixed(2)} m：踏板输入与总力矩命令不变，轮端 F=T/r 重新裁决锁止`);
  }

  adjustRearRadius(delta) {
    this.setRearRadius(this.rearRadius + delta);
  }
}
