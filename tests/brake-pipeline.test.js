import test from 'node:test';
import assert from 'node:assert/strict';
import {
  G, SIM_DT, defaultVehicle, idealFrontBias, maxRequestDecel, simulate,
} from '../src/physics.js';
import { evaluateBrakeStep } from '../src/brake/pipeline.js';
import { mapPedalIntent } from '../src/brake/pedal.js';
import { axleLoads, loadSnapshot, wheelRadiiOf } from '../src/brake/vehicle.js';
import { adjudicateAxle, axleCapacity } from '../src/brake/wheelEnd.js';
import { distributeBrake } from '../src/brake/distributor.js';
import { slopedMarkerScenario, heavyDownhillScenario } from '../src/scenarios.js';
import { compareRearRadius, timeBrakeInputs, cornerEntryCase } from '../src/brake/analysis.js';

// 新刹车平衡接口的模块边界、单位契约与反馈责任。

test('踏板映射：踏板开度 → 减速度 → 力 → 力矩，单位链完整且标定不随轮半径改变', () => {
  const v = defaultVehicle();
  const theta = Math.atan(0.1);
  const intent = mapPedalIntent(v, 0.75, theta);

  assert.equal(intent.pedal, 0.75);
  assert.ok(Math.abs(intent.driverDecel - 0.75 * maxRequestDecel(v)) < 1e-12, 'driverDecel 单位 m/s²');
  assert.ok(Math.abs(intent.gradeDecel - G * Math.sin(theta)) < 1e-12, '坡度补偿项单位 m/s²');
  const expectForce = v.mass * (intent.driverDecel + intent.gradeDecel);
  assert.ok(Math.abs(intent.requestedForce - expectForce) < 1e-6, 'requestedForce 单位 N');
  assert.ok(Math.abs(intent.requestedTorque - intent.requestedForce * 0.34) < 1e-6, 'requestedTorque = F·r，单位 N·m');

  // 更换后轮半径：同一踏板输入的总力矩命令保持不变（标定半径取前轴 0.34）。
  const swapped = defaultVehicle({ wheelRadius: { front: 0.34, rear: 0.26 } });
  const intent2 = mapPedalIntent(swapped, 0.75, theta);
  assert.ok(Math.abs(intent2.requestedTorque - intent.requestedTorque) < 1e-9, '后轮半径更换不改踏板总力矩');
  assert.deepEqual(wheelRadiiOf(swapped), { front: 0.34, rear: 0.26 });
});

test('轴荷估计：快照公式与广播内容（含坡道力矩项）', () => {
  const v = defaultVehicle();
  const theta = 0.05;
  const snap = loadSnapshot(v, theta, 6000);
  const loads = axleLoads(v, theta, 6000);
  assert.deepEqual({ front: snap.front, rear: snap.rear }, loads);
  assert.ok(Math.abs(snap.total - v.mass * G * Math.cos(theta)) < 1e-6, '快照总量 = 法向总载荷');
  const transfer = 6000 * v.cgHeight / v.wheelbase;
  const base = axleLoads(v, theta, 0);
  assert.ok(Math.abs(snap.front - (base.front + transfer)) < 1e-9);
  assert.ok(Math.abs(snap.rear - (base.rear - transfer)) < 1e-9);
});

test('轮端限幅：力矩经 F=T/r 换算，附着包络同时给出力与力矩上限，未满足量可回传', () => {
  const v = defaultVehicle(); // r=0.34，μPeak=1
  const cap = axleCapacity(v, 'rear', 10000);
  assert.ok(Math.abs(cap.radius - 0.34) < 1e-12);
  assert.ok(Math.abs(cap.peakForce - 10000) < 1e-9);
  assert.ok(Math.abs(cap.peakTorque - 3400) < 1e-9, 'capTorque = μN·r 单位 N·m');
  assert.ok(Math.abs(cap.slideTorque - 0.72 * 10000 * 0.34) < 1e-9);

  // 下发 4080 N·m → 力需求 12000 N，越过峰值 10000 N。
  const verdict = adjudicateAxle({ vehicle: v, axle: 'rear', torqueRequest: 4080, load: 10000, locked: false });
  assert.ok(Math.abs(verdict.forceRequest - 12000) < 1e-9, 'F = T/r');
  assert.ok(Math.abs(verdict.peakExcessForce - 2000) < 1e-9, '超限部分 = 2000 N 退回分配器');
  assert.ok(Math.abs(verdict.peakExcessTorque - 680) < 1e-9);

  // 锁死裁决下按滑动附着输出，未满足量 = 需求 - 滑动输出。
  const locked = adjudicateAxle({ vehicle: v, axle: 'rear', torqueRequest: 4080, load: 10000, locked: true });
  assert.equal(locked.mode, 'sliding');
  assert.ok(Math.abs(locked.deliveredForce - 7200) < 1e-9);
  assert.ok(Math.abs(locked.deliveredTorque - 7200 * 0.34) < 1e-9);
  assert.ok(Math.abs(locked.unmetForce - (12000 - 7200)) < 1e-9);
});

test('分配器：偏置拆分总力矩；不等轮半径使同力矩产生不同轴力需求', () => {
  const theta = Math.atan(0.1);
  const v0 = defaultVehicle();
  const intent0 = mapPedalIntent(v0, 1, theta);
  const d0 = distributeBrake({ vehicle: v0, theta, intent: intent0, bias: 0.7778, prevLocked: { front: false, rear: false } });
  // 默认等半径：力矩份额比例 == 力需求比例，且与历史 demand 公式一致。
  assert.ok(Math.abs(d0.forceDemand.front / intent0.requestedForce - 0.7778) < 1e-6);
  assert.ok(Math.abs(d0.forceDemand.rear / intent0.requestedForce - 0.2222) < 1e-6);

  const vr = defaultVehicle({ wheelRadius: { front: 0.34, rear: 0.28 } });
  const intentR = mapPedalIntent(vr, 1, theta);
  const dR = distributeBrake({ vehicle: vr, theta, intent: intentR, bias: 0.7778, prevLocked: { front: false, rear: false } });
  // 总力矩命令相同（标定半径不变），后轴力需求因 r 变小而放大 0.34/0.28。
  assert.ok(Math.abs(intentR.requestedTorque - intent0.requestedTorque) < 1e-6);
  assert.ok(Math.abs(dR.forceDemand.rear - d0.forceDemand.rear * (0.34 / 0.28)) < 1e-6);
  assert.ok(Math.abs(dR.forceDemand.front - d0.forceDemand.front) < 1e-6);

  // 反馈账本闭合：请求 = 输出 + 各轴未满足。
  assert.equal(dR.totals.accountClosed, true);
  assert.ok(Math.abs(dR.totals.requestedTorque - (dR.torqueRequest.front + dR.torqueRequest.rear)) < 1e-6);
});

test('带坡度标线新接口求值：后轴先锁时，级联把超限尝试交给前轴，反馈量回传且无重复限幅', () => {
  const s = slopedMarkerScenario();
  const theta = Math.atan(0.1);
  const result = evaluateBrakeStep({
    vehicle: s.vehicle, theta, pedal: 0.75, bias: 0.74,
    prevLocked: { front: false, rear: false },
  });

  assert.equal(result.locked.rear, true, '该拍后轴锁死');
  assert.equal(result.locked.front, false, '前轴滚动');
  const rear = result.trace.axles.rear;
  const front = result.trace.axles.front;
  assert.ok(rear.unmetForce > 0, '锁死后轴存在未满足制动量');
  assert.equal(front.unmetForce, 0, '滚动前轴全额输出请求，无重复限幅');
  assert.equal(result.trace.crossings[0].axle, 'rear', '级联首个触顶轴为后轴');
  assert.equal(result.trace.crossings[0].otherAxle, 'front', '超限后另一轴继续尝试');
  assert.equal(result.trace.totals.accountClosed, true);

  // 运动学使用的力正是轮端一次限幅的输出：frame 级恒等式
  const { frames } = simulate(s, (st) => ({
    pedal: st.x >= s.markerX ? 0.75 : 0, bias: 0.74,
  }));
  const lockFrame = frames[frames.findIndex((f) => f.locked.rear)];
  const sumWheels = lockFrame.wheelForces.FL + lockFrame.wheelForces.FR
    + lockFrame.wheelForces.RL + lockFrame.wheelForces.RR;
  assert.ok(Math.abs(lockFrame.decel - sumWheels / s.vehicle.mass) < 1e-9, '纵向减速由各轮力合成');
  assert.ok(Math.abs(lockFrame.brake.totals.deliveredForce
    - (lockFrame.forces.front + lockFrame.forces.rear)) < 1e-9, '帧力 == 轮端输出之和');
  assert.ok(frames.every((f) => f.brake?.schema === 'brake-balance/v1'), '每帧携带新接口轨迹');
  assert.ok(frames.every((f) => f.brake.totals.accountClosed), '每拍反馈账本闭合');
});

test('下坡重分配全程：重载车边界样例满足力合成且限幅只发生一次', () => {
  const s = heavyDownhillScenario();
  const ideal = idealFrontBias(s.vehicle);
  const { frames } = simulate(s, (st) => ({
    pedal: st.x < s.markerX ? 0.4 : 1, bias: ideal,
  }));
  assert.ok(frames.some((f) => f.locked.front || f.locked.rear), '应覆盖抱死拍');
  const m = s.vehicle.mass;
  for (const f of frames) {
    const sumWheels = f.wheelForces.FL + f.wheelForces.FR + f.wheelForces.RL + f.wheelForces.RR;
    assert.ok(Math.abs(f.decel - sumWheels / m) < 1e-9);
    // 每轴输出力矩 == 输出力 × 实际半径（轮端裁决的同一结果，未被二次限幅改写）
    const rf = f.brake.axles.front.radius;
    const rr = f.brake.axles.rear.radius;
    assert.ok(Math.abs(f.torques.front - f.forces.front * rf) < 1e-6);
    assert.ok(Math.abs(f.torques.rear - f.forces.rear * rr) < 1e-6);
    assert.ok(Math.abs(f.brake.totals.deliveredForce - sumWheels) < 1e-6);
  }
});

test('同一输入重复求值：新接口无状态泄漏，结果逐拍确定', () => {
  const s = slopedMarkerScenario();
  const inputs = timeBrakeInputs(s, { coastTime: 1.2, brakeTime: 6, pedal: 0.8, bias: idealFrontBias(s.vehicle) });
  const a = simulate(s, inputs);
  const b = simulate(s, inputs);
  assert.equal(a.frames.length, b.frames.length);
  assert.ok(Math.abs(a.run.x - b.run.x) < 1e-12);
  a.frames.forEach((f, i) => {
    assert.ok(Math.abs(f.brake.totals.deliveredForce - b.frames[i].brake.totals.deliveredForce) < 1e-12);
    assert.deepEqual(f.locked, b.frames[i].locked);
  });
});

test('更换后轮半径 + 同一条驾驶输入：首锁轴可翻转，并定位沿赛道变化最大地点', () => {
  const s = slopedMarkerScenario();
  const ideal = idealFrontBias(s.vehicle);
  // 踏板随时间加深的同一条输入：基准前轴先锁；后轮换小半径后后轴更早锁。
  const rampInputs = Array.from({ length: 1500 }, (_, i) => ({
    pedal: Math.min(1, 0.3 + i / 1200), bias: ideal,
  }));
  const report = compareRearRadius(s, rampInputs, { rearRadius: 0.28 });

  const baseFirst = report.base.locks[0];
  const modFirst = report.modified.locks[0];
  assert.equal(baseFirst.axle, 'front', '基准局面前轴先锁');
  assert.equal(modFirst.axle, 'rear', '后轮半径更换后同一输入下后轴先锁');
  const rearShift = report.shifts.find((x) => x.axle === 'rear');
  assert.equal(rearShift.baseX, null, '基准全程后轴未锁');
  assert.ok(rearShift.modifiedX > 0, '换轮后后轴锁死位置在坡段上');
  assert.ok(report.divergenceCount > 0, '沿赛道存在锁止状态差异网格');
  assert.ok(report.maxChangeLocation.x > 0 && Number.isFinite(report.maxChangeLocation.x), '给出变化最大的赛道地点');

  // 跨坡恒定踏板情形：基准后轴恰在平路/下坡分界 x=50 首锁，换小轮后在 x≈0 即锁。
  const stepInputs = Array.from({ length: 1400 }, () => ({ pedal: 0.75, bias: 0.74 }));
  const cross = compareRearRadius(s, stepInputs, { rearRadius: 0.3 });
  const baseRear = cross.base.locks.find((l) => l.axle === 'rear');
  const modRear = cross.modified.locks.find((l) => l.axle === 'rear');
  assert.ok(Math.abs(baseRear.x - 50) < 0.2, `基准后轴在坡线 x=50 附近首锁（实际 ${baseRear.x}）`);
  assert.ok(modRear.x < 1, `换轮后后轴在平路起点即锁（实际 ${modRear.x}）`);
  const shift = cross.shifts.find((x) => x.axle === 'rear');
  assert.ok(Math.abs(shift.deltaX + 50.01) < 0.5, `锁死位置变化约 50 m（实际 ${shift.deltaX}）`);
  assert.ok(cross.divergenceZone.x0 < 50 && cross.divergenceZone.x1 >= 49, '差异区间覆盖平路段直到坡线');
});

test('固定进弯初速情形：新接口首锁轮与独立闭式复算一致', () => {
  const c = cornerEntryCase({ v0: 25, grade: 0.1, pedal: 0.75, bias: 0.74 });
  assert.equal(c.firstLockAxle, 'rear', '0.75 踏板/0.74 偏置/10% 下坡：后轴首个触顶');
  assert.ok(Math.abs(c.firstCrossing.lambda - 0.9501) < 0.002);

  // 独立手算（空锁止集合爬升）：后轴越限 λ 小于 1，前轴全程不越限。
  const V = defaultVehicle();
  const theta = Math.atan(0.1);
  const fReq = V.mass * (0.75 * maxRequestDecel(V) + G * Math.sin(theta));
  const Df = fReq * 0.74;
  const Dr = fReq * 0.26;
  const wn = V.mass * G * Math.cos(theta);
  const hOverL = V.cgHeight / V.wheelbase;
  const nbaseR = wn * V.cgToFront / V.wheelbase; // 后轴 nbase（lf=cgToFront）
  const beta = Df + Dr;
  const lambdaR = (V.muPeak * nbaseR) / (Dr - V.muPeak * (-1) * hOverL * beta);
  // 后轴 sign=-1：den = Dr - μ·(-1)·hOverL·β = Dr + μ hOverL β
  assert.ok(Math.abs(lambdaR - c.firstCrossing.lambda) < 1e-6, '手算 λ 与接口级联一致');
  const capFrontAt1 = V.muPeak * (wn * (V.wheelbase - V.cgToFront) / V.wheelbase + hOverL * beta);
  assert.ok(Df <= capFrontAt1 + 1e-9, '前轴在爬升全程不越限 → 首锁为后轴');
  assert.equal(c.stopRun.run.events.filter((e) => e.type === 'lock')[0].axle, 'rear');
});

test('重载车下坡作为边界样例：阈值踏板不抱死且停进目标区，重刹双轴抱死', () => {
  const s = heavyDownhillScenario();
  const ideal = idealFrontBias(s.vehicle);
  const clean = simulate(s, (st) => ({ pedal: st.x >= s.markerX ? 0.72 : 0, bias: ideal }));
  assert.equal(clean.run.events.filter((e) => e.type === 'lock').length, 0);
  assert.ok(clean.run.x >= s.targetZone.x0 && clean.run.x <= s.targetZone.x1);
  const slam = simulate(s, (st) => ({ pedal: st.x >= s.markerX ? 1 : 0, bias: ideal }));
  const axles = new Set(slam.run.events.filter((e) => e.type === 'lock').map((e) => e.axle));
  assert.ok(axles.has('front') && axles.has('rear'));
  assert.ok(slam.run.x > s.targetZone.x1);
});

test('时间步长常量与接口版本契约稳定', () => {
  assert.ok(Math.abs(SIM_DT - 1 / 120) < 1e-15);
  const s = slopedMarkerScenario();
  const r = evaluateBrakeStep({ vehicle: s.vehicle, theta: 0, pedal: 0, bias: idealFrontBias(s.vehicle) });
  assert.equal(r.trace.schema, 'brake-balance/v1');
  assert.equal(r.decel, 0);
  assert.equal(r.fbTotal, 0);
});
