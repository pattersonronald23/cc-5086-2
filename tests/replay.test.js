import test from 'node:test';
import assert from 'node:assert/strict';
import { SIM_DT, createRun, stepRun, idealFrontBias } from '../src/physics.js';
import { slopedMarkerScenario } from '../src/scenarios.js';
import { Recorder, ReplayPlayer, serializeReplay, deserializeReplay } from '../src/replay.js';

// 录一次带中途操作的 run：滑行 → 调偏置 → 重刹
function recordRun() {
  const scenario = slopedMarkerScenario();
  const run = createRun(scenario);
  const recorder = new Recorder(scenario);
  const ideal = idealFrontBias(scenario.vehicle);
  while (!run.finished) {
    const input = {
      pedal: run.x >= scenario.markerX ? 1 : 0,
      bias: run.t < 1.5 ? ideal : ideal + 0.05, // 中途改变前后偏置
    };
    recorder.push(input);
    stepRun(run, input, SIM_DT);
  }
  return { scenario, run, replay: recorder.finish(run) };
}

test('关键操作存作回放：重播结果与原跑一致（确定性）', () => {
  const { run, replay } = recordRun();
  const player = new ReplayPlayer(replay);
  assert.ok(Math.abs(player.run.x - run.x) < 1e-9, '停车点应一致');
  const origLocks = run.events.filter((e) => e.type === 'lock');
  const replayLocks = player.run.events.filter((e) => e.type === 'lock');
  assert.equal(replayLocks.length, origLocks.length);
  origLocks.forEach((e, i) => {
    assert.equal(replayLocks[i].axle, e.axle);
    assert.ok(Math.abs(replayLocks[i].x - e.x) < 1e-9, '锁死位置应一致');
    assert.deepEqual(replayLocks[i].loads, e.loads, '锁止瞬间法向载荷应一致');
  });
});

test('重试入口逐步查看：步进与跳转可逐拍定位前后轴锁死位置', () => {
  const { replay } = recordRun();
  const player = new ReplayPlayer(replay);
  assert.ok(player.lockFrameIndices.length >= 1, '应有锁死拍');

  // 逐步推进到第一拍锁死
  player.seek(0);
  while (player.i < player.lockFrameIndices[0]) player.step(1);
  const f = player.frame;
  assert.ok(f.locked.front || f.locked.rear, '该拍应处于抱死状态');

  // 跳到下一锁死
  if (player.lockFrameIndices.length > 1) {
    player.seek(0);
    player.nextLock();
    assert.equal(player.i, player.lockFrameIndices[0]);
    player.nextLock();
    assert.equal(player.i, player.lockFrameIndices[1]);
  }
});

test('重播中把首次抱死的轮轴对回当拍法向载荷', () => {
  const { replay } = recordRun();
  const player = new ReplayPlayer(replay);
  const info = player.firstLockInfo();
  assert.ok(info, '应有首次抱死');
  assert.deepEqual(info.loads, info.event.loads, '当拍帧载荷应与锁死事件一致');
  const axle = info.event.axle;
  assert.ok(info.frame.locked[axle], '当拍帧中该轴应处于抱死');
  // 各轮法向载荷合计 = 轴荷
  const wl = info.event.wheelLoads;
  assert.ok(Math.abs(wl.FL + wl.FR - info.event.loads.front) < 1e-9);
  assert.ok(Math.abs(wl.RL + wl.RR - info.event.loads.rear) < 1e-9);
});

test('回放可序列化保存，载入后仍可逐步查看', () => {
  const { replay, scenario } = recordRun();
  const json = serializeReplay(replay);
  const restored = deserializeReplay(json, { [scenario.id]: scenario });
  assert.ok(restored, '应能按场景 id 还原回放');
  const player = new ReplayPlayer(restored);
  assert.equal(player.length, replay.inputs.length);
  assert.ok(Math.abs(player.run.x - replay.result.stopX) < 1e-9);
  assert.deepEqual(player.lockFrameIndices, new ReplayPlayer(replay).lockFrameIndices);
});
