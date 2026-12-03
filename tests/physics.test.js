import test from 'node:test';
import assert from 'node:assert/strict';
import {
  G, defaultVehicle, axleLoads, idealFrontBias, simulate,
} from '../src/physics.js';
import { slopedMarkerScenario, heavyDownhillScenario, biasPresets } from '../src/scenarios.js';

test('平地静态轴荷按轴距分配', () => {
  const v = defaultVehicle();
  const lr = v.wheelbase - v.cgToFront;
  const loads = axleLoads(v, 0, 0);
  assert.ok(Math.abs(loads.front - v.mass * G * lr / v.wheelbase) < 1e-9);
  assert.ok(Math.abs(loads.rear - v.mass * G * v.cgToFront / v.wheelbase) < 1e-9);
  assert.ok(Math.abs(loads.front + loads.rear - v.mass * G) < 1e-9);
});

test('制动载荷转移与轮胎纵向力成正比', () => {
  const v = defaultVehicle();
  const fb = 6000;
  const base = axleLoads(v, 0, 0);
  const loads = axleLoads(v, 0, fb);
  const transfer = fb * v.cgHeight / v.wheelbase;
  assert.ok(Math.abs(loads.front - (base.front + transfer)) < 1e-9);
  assert.ok(Math.abs(loads.rear - (base.rear - transfer)) < 1e-9);
});

test('坡道驻车：法向载荷含坡度转移项', () => {
  const v = defaultVehicle();
  const theta = Math.atan(0.12);
  // 驻车所需的轮胎力 = 重力沿坡分量
  const loads = axleLoads(v, theta, v.mass * G * Math.sin(theta));
  const lr = v.wheelbase - v.cgToFront;
  const expectFront = v.mass * G * (lr * Math.cos(theta) + v.cgHeight * Math.sin(theta)) / v.wheelbase;
  assert.ok(Math.abs(loads.front - expectFront) < 1e-9);
});

test('理想偏置公式：(lr + μh)/L，与坡度无关', () => {
  const v = defaultVehicle();
  const lr = v.wheelbase - v.cgToFront;
  assert.ok(Math.abs(idealFrontBias(v) - (lr + v.muPeak * v.cgHeight) / v.wheelbase) < 1e-12);
});

test('理想偏置重刹：前后轴同一拍抱死', () => {
  const s = slopedMarkerScenario();
  const ideal = idealFrontBias(s.vehicle);
  const { run } = simulate(s, (st) => ({ pedal: st.x >= s.markerX ? 1 : 0, bias: ideal }));
  const locks = run.events.filter((e) => e.type === 'lock');
  assert.equal(locks.length, 2);
  assert.ok(Math.abs(locks[0].t - locks[1].t) < 1 / 120, '双轴应同拍抱死');
});

test('纵向减速可从各轮力合成（重载车下坡制动，含抱死拍）', () => {
  const s = heavyDownhillScenario();
  assert.match(s.expectation, /纵向减速可从各轮力合成/);
  // 先中等踏板后重刹，覆盖未抱死与抱死两种状态
  const { frames } = simulate(s, (st) => ({
    pedal: st.x < s.markerX ? 0.4 : 1,
    bias: idealFrontBias(s.vehicle),
  }));
  assert.ok(frames.some((f) => f.locked.front || f.locked.rear), '应出现抱死拍');
  const m = s.vehicle.mass;
  for (const f of frames) {
    const sumWheels = f.wheelForces.FL + f.wheelForces.FR + f.wheelForces.RL + f.wheelForces.RR;
    assert.ok(Math.abs(f.decel - sumWheels / m) < 1e-9, `t=${f.t} 减速度应由各轮力合成`);
    assert.ok(Math.abs(f.accel - (G * Math.sin(f.theta) - f.decel)) < 1e-9);
    const sumLoads = f.wheelLoads.FL + f.wheelLoads.FR + f.wheelLoads.RL + f.wheelLoads.RR;
    assert.ok(Math.abs(sumLoads - m * G * Math.cos(f.theta)) < 1e-6, '轮荷之和等于法向总载荷');
  }
});

test('抱死迟滞：踏板松开后轮轴恢复滚动', () => {
  const s = slopedMarkerScenario();
  let phase = 0;
  const { frames } = simulate(s, (st) => {
    if (st.x >= s.markerX && phase === 0) phase = 1;
    if (st.t > 6 && phase === 1) phase = 2;
    return { pedal: phase === 1 ? 1 : phase === 2 ? 0 : 0, bias: idealFrontBias(s.vehicle) };
  });
  const lastLocked = frames.findLast((f) => f.locked.front || f.locked.rear);
  assert.ok(lastLocked, '重刹阶段应抱死');
  const after = frames[frames.indexOf(lastLocked) + 1];
  assert.ok(after && !after.locked.front && !after.locked.rear, '松踏板后应解除抱死');
});

test('两种偏置方案的属性：稳定转向更靠前，最短距离即理想偏置', () => {
  const s = slopedMarkerScenario();
  const presets = biasPresets(s.vehicle);
  assert.ok(presets.stable.front > presets.shortest.front);
  assert.ok(Math.abs(presets.shortest.front - idealFrontBias(s.vehicle)) < 1e-12);
});
