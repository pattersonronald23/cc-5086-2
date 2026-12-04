// 刹车平衡的局面分析：轮半径对照实验、固定进弯初速首锁复算、
// 沿赛道定位前后轴锁死位置变化最大的地点。供独立调用端 CLI 与测试共用。

import { SIM_DT, simulate, idealFrontBias } from '../physics.js';
import { slopedMarkerScenario } from '../scenarios.js';
import { distributeBrake } from './distributor.js';
import { mapPedalIntent } from './pedal.js';

// 同一条驾驶输入：按拍给出 {pedal, bias}。前 coastSteps 拍保持踏板 0
// （坡上仅作重力补偿），之后恒定制动；时间轴固定，不随轨迹变化，
// 因此更换后轮半径后两条局面的输入序列完全一致。
export function timeBrakeInputs(scenario, {
  dt = SIM_DT,
  coastTime = 2.4,
  brakeTime = 9,
  pedal = 1,
  bias = idealFrontBias(scenario.vehicle),
} = {}) {
  const coastSteps = Math.round(coastTime / dt);
  const brakeSteps = Math.round(brakeTime / dt);
  const inputs = [];
  for (let i = 0; i < coastSteps; i++) inputs.push({ pedal: 0, bias });
  for (let i = 0; i < brakeSteps; i++) inputs.push({ pedal, bias });
  return inputs;
}

export function withVehicle(scenario, vehicleOverride) {
  return { ...scenario, vehicle: { ...scenario.vehicle, ...vehicleOverride } };
}

export function lockEventsOf(run) {
  return run.events.filter((e) => e.type === 'lock').map((e) => ({
    axle: e.axle, x: e.x, t: e.t, frameIndex: e.frameIndex,
    theta: e.theta, pedal: e.pedal, bias: e.bias,
    loads: { ...e.loads },
  }));
}

// 把逐帧锁止状态投影到赛道 x 网格：每个网格点取不超过该 x 的最后一帧状态。
export function lockStateGrid(frames, { x0, x1, step = 0.5 } = {}) {
  const xs = frames.map((f) => f.x);
  const lo = x0 ?? Math.min(...xs);
  const hi = x1 ?? Math.max(...xs);
  const grid = [];
  let fi = 0;
  for (let x = lo; x <= hi + 1e-9; x += step) {
    while (fi + 1 < frames.length && frames[fi + 1].x <= x) fi += 1;
    const f = frames[fi];
    grid.push({ x: +x.toFixed(2), front: !!f.locked.front, rear: !!f.locked.rear });
  }
  return grid;
}

// 对照同一驾驶输入在两种后轮半径下的局面，定位锁死位置变化最大的地点。
export function compareRearRadius(scenario, inputs, {
  rearRadius = 0.28,
  frontRadius = 0.34,
  gridStep = 0.5,
} = {}) {
  const baseScenario = withVehicle(scenario, {
    wheelRadius: { front: frontRadius, rear: frontRadius },
  });
  const modScenario = withVehicle(scenario, {
    wheelRadius: { front: frontRadius, rear: rearRadius },
  });

  const base = simulate(baseScenario, inputs);
  const mod = simulate(modScenario, inputs);
  const baseLocks = lockEventsOf(base.run);
  const modLocks = lockEventsOf(mod.run);

  const firstLockX = (locks, axle) => locks.find((l) => l.axle === axle)?.x ?? null;
  const shifts = ['front', 'rear'].map((axle) => {
    const b = firstLockX(baseLocks, axle);
    const m = firstLockX(modLocks, axle);
    return { axle, baseX: b, modifiedX: m, deltaX: b === null || m === null ? null : +(m - b).toFixed(3) };
  });

  // 沿赛道网格比较两局的锁止状态差异区间。
  const g0 = lockStateGrid(base.frames, { step: gridStep });
  const g1 = lockStateGrid(mod.frames, { step: gridStep });
  const n = Math.min(g0.length, g1.length);
  const divergences = [];
  for (let i = 0; i < n; i++) {
    const a = g0[i];
    const b = g1[i];
    const changedAxles = [];
    if (a.front !== b.front) changedAxles.push('front');
    if (a.rear !== b.rear) changedAxles.push('rear');
    if (changedAxles.length) {
      divergences.push({ x: a.x, changedAxles, base: { front: a.front, rear: a.rear }, modified: { front: b.front, rear: b.rear } });
    }
  }

  // 变化最大的地点：首锁位置位移绝对值最大的轴对应的新锁止位置；
  // 若两局首锁轴都改变，则取差异网格中差异最密集区间的中点。
  const measurable = shifts.filter((s) => s.deltaX !== null);
  measurable.sort((a, b) => Math.abs(b.deltaX) - Math.abs(a.deltaX));
  const biggestShift = measurable[0] ?? null;

  let zone = null;
  if (divergences.length) {
    // 合并连续差异网格为区间
    const intervals = [];
    let start = divergences[0].x;
    let prev = divergences[0].x;
    let axles = new Set(divergences[0].changedAxles);
    for (const d of divergences.slice(1)) {
      if (Math.abs(d.x - prev - gridStep) > gridStep * 1.5) {
        intervals.push({ x0: start, x1: prev, axles: [...axles] });
        start = d.x; axles = new Set();
      }
      prev = d.x;
      d.changedAxles.forEach((a) => axles.add(a));
    }
    intervals.push({ x0: start, x1: prev, axles: [...axles] });
    zone = intervals.sort((a, b) => (b.x1 - b.x0) - (a.x1 - a.x0))[0];
  }

  const maxChangeLocation = biggestShift
    ? {
      x: biggestShift.modifiedX,
      trackSpan: biggestShift,
      reason: `${biggestShift.axle === 'front' ? '前' : '后'}轴首锁位置移动 ${Math.abs(biggestShift.deltaX).toFixed(2)} m`
        + `（${biggestShift.baseX?.toFixed(1)} → ${biggestShift.modifiedX?.toFixed(1)} m）`,
      divergenceZone: zone,
    }
    : { x: zone ? (zone.x0 + zone.x1) / 2 : null, trackSpan: null, reason: '首锁轴未发生位移', divergenceZone: zone };

  return {
    scenarioId: scenario.id,
    inputCount: inputs.length,
    radii: { base: { front: frontRadius, rear: frontRadius }, modified: { front: frontRadius, rear: rearRadius } },
    base: { stopX: +base.run.x.toFixed(3), locks: baseLocks, frameCount: base.frames.length },
    modified: { stopX: +mod.run.x.toFixed(3), locks: modLocks, frameCount: mod.frames.length },
    shifts,
    divergenceCount: divergences.length,
    divergenceZone: zone,
    divergencePoints: divergences,
    maxChangeLocation,
  };
}

// 具体情形：固定进弯初速（直线制动段，弯道前的重刹），在给定踏板/偏置下
// 用新接口级联复算“前后制动转移时第一个锁止轮”。
export function cornerEntryCase({
  v0 = 28, // m/s ≈ 101 km/h 进弯初速
  grade = 0.06, // 进弯前 6% 下坡
  pedal = 0.9,
  bias,
  vehicleOverride = {},
} = {}) {
  const baseVehicle = slopedMarkerScenario().vehicle;
  const vehicle = { ...baseVehicle, ...vehicleOverride };
  const b = bias ?? idealFrontBias(vehicle);
  const track = {
    segments: [{ x0: -60, x1: 400, grade }],
    length: 400,
  };
  const scenario = {
    id: 'corner-entry-fixed-speed',
    name: '固定进弯初速首锁复算',
    vehicle,
    track,
    start: { x: 0, v: v0 },
    markerX: 0,
    targetZone: { x0: 1e9, x1: 1e9 + 1 },
  };
  const theta = Math.atan(grade);
  const intent = mapPedalIntent(vehicle, pedal, theta);
  const distribution = distributeBrake({
    vehicle, theta, intent, bias: b,
    prevLocked: { front: false, rear: false },
  });
  const firstCrossing = distribution.crossings[0] ?? null;
  return {
    scenario,
    v0,
    pedal,
    bias: b,
    theta,
    intent: {
      driverDecel: +intent.driverDecel.toFixed(4),
      gradeDecel: +intent.gradeDecel.toFixed(4),
      requestedForce: +intent.requestedForce.toFixed(1),
      requestedTorque: +intent.requestedTorque.toFixed(1),
    },
    firstLockAxle: firstCrossing ? firstCrossing.axle : null,
    firstCrossing,
    locked: distribution.locked,
    axles: Object.fromEntries(Object.entries(distribution.axles).map(([ax, v]) => [ax, {
      forceRequest: +v.forceRequest.toFixed(1),
      load: +v.load.toFixed(1),
      peakForce: +v.capacity.peakForce.toFixed(1),
      deliveredForce: +v.deliveredForce.toFixed(1),
      locked: v.locked,
    }])),
    stopRun: simulate(scenario, () => ({ pedal, bias: b })),
  };
}
