import { defaultVehicle, idealFrontBias, simulate, clamp01 } from './physics.js';

// 开场样例：带坡度的制动标线（平地 50m → 10% 下坡，标线立在坡上）
export function slopedMarkerScenario() {
  return {
    id: 'sloped-marker',
    name: '带坡度的制动标线',
    subtitle: '开场样例 · 同一脚踏板从平地驶向下坡',
    vehicle: defaultVehicle(),
    track: {
      segments: [
        { x0: -60, x1: 50, grade: 0 },
        { x0: 50, x1: 420, grade: 0.10 },
      ],
      length: 420,
    },
    start: { x: 0, v: 33.3 },
    markerX: 80,
    targetZone: { x0: 135, x1: 165 },
    goalText: '局内目标：过制动标线后重刹，把车停进绿色目标区',
    expectation: '同一踏板驶上坡度后，前后轴抓地会重新分配',
  };
}

// 另测：重载车下坡制动
export function heavyDownhillScenario() {
  return {
    id: 'heavy-downhill',
    name: '重载车下坡制动',
    subtitle: '另测 · 重载车下坡制动',
    vehicle: defaultVehicle({
      name: '重载车',
      mass: 8000,
      wheelbase: 4.2,
      cgToFront: 2.0,
      cgHeight: 1.1,
      muPeak: 0.9,
      muSlide: 0.63,
    }),
    track: {
      segments: [
        { x0: -60, x1: 40, grade: 0 },
        { x0: 40, x1: 460, grade: 0.14 },
      ],
      length: 460,
    },
    start: { x: 0, v: 25 },
    markerX: 70,
    targetZone: { x0: 100, x1: 130 },
    goalText: '局内目标：重载下坡，过标线后停进目标区',
    expectation: '纵向减速可从各轮力合成',
  };
}

export const SCENARIOS = [slopedMarkerScenario, heavyDownhillScenario];

// 两种偏置方案：稳定转向（前轴先抱死） vs 最短距离（双轴同到极限）
export function biasPresets(vehicle) {
  const ideal = idealFrontBias(vehicle);
  return {
    stable: {
      key: 'stable',
      name: '稳定转向',
      front: Math.min(0.95, ideal + 0.08),
      note: '前轴先抱死：方向稳定、转向失效、距离偏长',
    },
    shortest: {
      key: 'shortest',
      name: '最短距离',
      front: ideal,
      note: '前后轴同时到极限：距离最短',
    },
  };
}

// 过标线后按恒定踏板重刹的参考控制器
export function markerBrakeController(scenario, { pedal = 1, bias } = {}) {
  const b = bias ?? idealFrontBias(scenario.vehicle);
  return (s) => ({ pedal: s.x >= scenario.markerX ? pedal : 0, bias: b });
}

// 比较稳定转向与最短距离：同一踏板（重刹）分别跑一次
export function comparePresets(scenario, pedal = 1) {
  const presets = biasPresets(scenario.vehicle);
  const out = {};
  for (const key of ['stable', 'shortest']) {
    const { run } = simulate(scenario, markerBrakeController(scenario, { pedal, bias: presets[key].front }));
    out[key] = {
      preset: presets[key],
      stopX: run.x,
      locks: run.events.filter((e) => e.type === 'lock'),
      run,
    };
  }
  out.delta = out.stable.stopX - out.shortest.stopX;
  return out;
}

export function projectedStopX(frame) {
  if (!frame) return 0;
  if (frame.v < 0.3) return frame.x;
  if (frame.accel >= -0.05) return Infinity;
  return frame.x - (frame.v * frame.v) / (2 * frame.accel);
}

export function goalProgress(scenario, stopX) {
  const { x0, x1 } = scenario.targetZone;
  if (stopX >= x0 && stopX <= x1) return 1;
  const d = stopX < x0 ? x0 - stopX : stopX - x1;
  return clamp01(1 - d / 60);
}

// 按前后轴锁死位置解释得分/局面
export function explainLocks(run) {
  const locks = run.events.filter((e) => e.type === 'lock');
  const lines = [];
  const pos = (l) => `${l.axle === 'front' ? '前轴' : '后轴'}@x=${l.x.toFixed(1)}m`;
  if (locks.length === 0) {
    lines.push('全程无抱死：轮胎未越过附着极限，偏置与踏板匹配良好（或踏板仍偏保守）。');
    return lines;
  }
  const first = locks[0];
  lines.push(
    `首次抱死：${pos(first)}（当拍法向载荷 前 ${(first.loads.front / 1000).toFixed(1)} kN / ` +
    `后 ${(first.loads.rear / 1000).toFixed(1)} kN，每轮 ${(first.wheelLoads[first.axle === 'front' ? 'FL' : 'RL'] / 1000).toFixed(1)} kN）`
  );
  const both = locks.some((l) => l.axle === 'front') && locks.some((l) => l.axle === 'rear');
  if (both && locks.length > 1 && Math.abs(locks[1].t - locks[0].t) < 0.05) {
    lines.push('前后轴几乎同时抱死 → 接近理想偏置，制动距离最短（"最短距离"方案）。');
  } else if (first.axle === 'front') {
    lines.push('前轴先抱死 → 方向稳定但转向失效（"稳定转向"特征），后轮抓地未用尽，距离偏长。');
  } else {
    lines.push('后轴先抱死 → 下坡载荷前移使后轮卸载，尾部有摆动风险；应把偏置前移或收小踏板。');
  }
  lines.push(`锁死位置：${locks.map(pos).join('，')}`);
  return lines;
}

export function evaluateRun(run) {
  const s = run.scenario;
  const zone = s.targetZone;
  const stopX = run.x;
  const center = (zone.x0 + zone.x1) / 2;
  const half = (zone.x1 - zone.x0) / 2;
  let score; let verdict;
  if (run.escaped) {
    score = 0;
    verdict = '冲出赛道：制动过晚或抱死拖长了距离';
  } else if (stopX < zone.x0) {
    const miss = zone.x0 - stopX;
    score = Math.round(40 * clamp01(1 - miss / 60));
    verdict = `未到位：距目标区还差 ${miss.toFixed(1)} m（制动过早/踏板过深抱死拖长）`;
  } else if (stopX > zone.x1) {
    const over = stopX - zone.x1;
    score = Math.round(55 * clamp01(1 - over / 60));
    verdict = `冲过目标区 ${over.toFixed(1)} m（制动过晚或抱死拖长了距离）`;
  } else {
    score = Math.round(100 - 35 * Math.abs(stopX - center) / half);
    verdict = '命中目标区';
  }
  return {
    stopX,
    score,
    verdict,
    progress: goalProgress(s, stopX),
    lines: explainLocks(run),
  };
}
