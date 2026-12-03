import test from 'node:test';
import assert from 'node:assert/strict';
import { G, defaultVehicle, idealFrontBias, simulate } from '../src/physics.js';
import {
  slopedMarkerScenario, heavyDownhillScenario,
  biasPresets, comparePresets, evaluateRun, markerBrakeController,
} from '../src/scenarios.js';

// 刹车平衡独立回归用例：覆盖带坡度的制动标线

test('带坡度的制动标线：同一踏板从平地驶向下坡，前后轴抓地重新分配', () => {
  const s = slopedMarkerScenario();
  const pedal = 0.75;
  const bias = 0.74;
  const { run, frames } = simulate(s, () => ({ pedal, bias }));

  const slopeStart = 50;
  const flatFrames = frames.filter((f) => f.x < slopeStart);
  assert.ok(flatFrames.length > 0, '应先在平地行驶');
  assert.ok(flatFrames.every((f) => !f.locked.front && !f.locked.rear), '平地上该踏板不应抱死');

  const locks = run.events.filter((e) => e.type === 'lock');
  assert.ok(locks.length >= 1, '驶上下坡后应出现抱死');
  assert.equal(locks[0].axle, 'rear', '下坡载荷前移，后轴先抱死');
  assert.ok(locks[0].x >= slopeStart, '抱死应发生在坡段上');

  // 抓地（μN）重新分配：同踏板下，坡上载荷明显前移
  const flatLoad = flatFrames[flatFrames.length - 1].loads;
  assert.ok(locks[0].loads.front > flatLoad.front, '前轴法向载荷增大');
  assert.ok(locks[0].loads.rear < flatLoad.rear, '后轴法向载荷减小');

  // 保留锁止瞬间各轮法向载荷：每轮 = 轴荷一半，四轮合计 = 法向总载荷
  const wl = locks[0].wheelLoads;
  assert.ok(Math.abs(wl.FL - locks[0].loads.front / 2) < 1e-9);
  assert.ok(Math.abs(wl.RR - locks[0].loads.rear / 2) < 1e-9);
  const m = s.vehicle.mass;
  assert.ok(Math.abs(wl.FL + wl.FR + wl.RL + wl.RR - m * G * Math.cos(locks[0].theta)) < 1e-6);

  // 重播中把首次抱死的轮轴对回当拍法向载荷
  const frameAtLock = frames[locks[0].frameIndex];
  assert.deepEqual(frameAtLock.loads, locks[0].loads);
  assert.ok(frameAtLock.locked.rear && !frameAtLock.locked.front);
});

test('同一制动力分别施于上下坡：首锁轮轴不同，且能对回当拍法向载荷', () => {
  const vehicle = defaultVehicle();
  const mkTrack = (grade) => ({
    segments: [{ x0: -20, x1: 300, grade }],
    length: 300,
  });
  const mkScenario = (id, grade) => ({
    id, name: id, vehicle,
    track: mkTrack(grade),
    start: { x: 0, v: 20 },
    markerX: 0,
    targetZone: { x0: 1e9, x1: 1e9 + 1 },
  });
  const pedal = 0.75;
  const bias = 0.74;
  const hold = () => ({ pedal, bias });

  const down = simulate(mkScenario('下坡', 0.08), hold);
  const up = simulate(mkScenario('上坡', -0.08), hold);

  const downLock = down.run.events.find((e) => e.type === 'lock');
  assert.ok(downLock, '下坡应抱死');
  assert.equal(downLock.axle, 'rear', '下坡载荷前移 → 后轴先抱死');
  assert.equal(up.run.events.filter((e) => e.type === 'lock').length, 0, '上坡同制动力不抱死');

  // 首锁轮轴对回当拍法向载荷：事件载荷 == 该拍帧载荷，且该拍后轴需求越过滑动附着
  const f = down.frames[downLock.frameIndex];
  assert.deepEqual(f.loads, downLock.loads);
  const demandRear = (1 - bias) * (pedal * 1.15 * vehicle.muPeak * G + G * Math.sin(downLock.theta)) * vehicle.mass;
  assert.ok(demandRear > vehicle.muSlide * downLock.loads.rear, '当拍后轴需求超过滑动附着');
  assert.ok(f.locked.rear && !f.locked.front);
});

test('比较稳定转向与最短距离：同一重刹，最短距离方案停得更短', () => {
  const s = slopedMarkerScenario();
  const cmp = comparePresets(s, 1);
  assert.ok(cmp.shortest.stopX < cmp.stable.stopX, '最短距离方案停车点更靠前');
  assert.ok(cmp.delta > 1, `差距应显著（实测 ${cmp.delta.toFixed(2)} m）`);
  assert.equal(cmp.stable.locks[0].axle, 'front', '稳定转向：前轴先抱死');
  const axles = new Set(cmp.shortest.locks.map((l) => l.axle));
  assert.ok(axles.has('front') && axles.has('rear'), '最短距离：双轴均到极限');
});

test('局内目标：参考操作停进目标区，得分与解释按锁死位置给出', () => {
  const s = slopedMarkerScenario();
  const ideal = idealFrontBias(s.vehicle);
  // 参考操作：滑行至标线，再以 0.77 踏板（临界制动）刹停
  const { run } = simulate(s, markerBrakeController(s, { pedal: 0.77, bias: ideal }));
  const ev = evaluateRun(run);
  const z = s.targetZone;
  assert.ok(ev.stopX >= z.x0 && ev.stopX <= z.x1, `应停进目标区（实际 ${ev.stopX.toFixed(1)}）`);
  assert.ok(ev.score >= 80, `临界制动应得高分（实际 ${ev.score}）`);
  assert.equal(ev.progress, 1);
  assert.ok(ev.lines.some((l) => l.includes('无抱死') || l.includes('抱死')));

  // 重刹对比：抱死拖长距离，解释须含锁死位置
  const slam = simulate(s, markerBrakeController(s, { pedal: 1, bias: ideal }));
  const evSlam = evaluateRun(slam.run);
  assert.ok(evSlam.stopX > z.x1, '重刹抱死应冲过目标区');
  assert.ok(evSlam.lines.some((l) => l.includes('锁死位置')), '解释应给出锁死位置');
  assert.ok(evSlam.lines.some((l) => l.includes('首次抱死')), '解释应给出首次抱死轮轴');
});

test('重载车下坡制动：阈值踏板停进目标区，重刹则冲过', () => {
  const s = heavyDownhillScenario();
  const ideal = idealFrontBias(s.vehicle);
  const { run } = simulate(s, markerBrakeController(s, { pedal: 0.72, bias: ideal }));
  const ev = evaluateRun(run);
  const z = s.targetZone;
  assert.ok(ev.stopX >= z.x0 && ev.stopX <= z.x1, `重载车应停进目标区（实际 ${ev.stopX.toFixed(1)}）`);

  const slam = simulate(s, markerBrakeController(s, { pedal: 1, bias: ideal }));
  assert.ok(slam.run.x > z.x1, '重载车重刹抱死应冲过目标区');
});

test('重载车下坡：偏置方案对比仍然成立', () => {
  const s = heavyDownhillScenario();
  const cmp = comparePresets(s, 1);
  assert.ok(cmp.shortest.stopX < cmp.stable.stopX);
  assert.equal(cmp.stable.locks[0].axle, 'front');
});
