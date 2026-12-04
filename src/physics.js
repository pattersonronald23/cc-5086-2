// 车辆运行层：run 状态、运动学积分、停车/完赛与事件。
// 刹车平衡的三阶段（踏板映射 / 轴荷估计 / 轮端限幅 + 分配反馈）已拆到 ./brake/*，
// 本文件只负责按固定执行顺序调用 brake/pipeline，因此调校界面（game.js 主循环）
// 与计时赛/回放（simulate）/独立调用端共用同一条求值路径。

export {
  G,
  SIM_DT,
  AXLES,
  WHEELS,
  AXLE_WHEELS,
  clamp01,
  defaultVehicle,
  maxRequestDecel,
  slopeAngleAt,
  trackHeightAt,
  axleLoads,
  idealFrontBias,
  wheelLoadsOf,
  wheelRadiiOf,
} from './brake/vehicle.js';
export { requestedTireForce } from './brake/pedal.js';
export {
  evaluateBrakeStep,
  evaluateHoldStep,
  summarizeStep,
  BRAKE_INTERFACE_VERSION,
} from './brake/pipeline.js';

import {
  G, SIM_DT, AXLES, clamp01, idealFrontBias, slopeAngleAt, wheelLoadsOf,
} from './brake/vehicle.js';
import { evaluateBrakeStep, evaluateHoldStep } from './brake/pipeline.js';
import { requestedTireForce } from './brake/pedal.js';

export function createRun(scenario) {
  return {
    scenario,
    vehicle: scenario.vehicle,
    track: scenario.track,
    t: 0,
    x: scenario.start.x,
    v: scenario.start.v,
    stopped: false,
    finished: false,
    escaped: false,
    locked: { front: false, rear: false },
    events: [],
    frame: null,
    frameCount: 0,
  };
}

function makeFrame(run, theta, pedal, bias, loads, forces, fb, locked, decel, accel, brake, torques) {
  return {
    t: run.t, x: run.x, v: run.v, theta, pedal, bias,
    loads: { front: loads.front, rear: loads.rear },
    wheelLoads: wheelLoadsOf(loads),
    forces: { front: forces.front, rear: forces.rear },
    wheelForces: { FL: forces.front / 2, FR: forces.front / 2, RL: forces.rear / 2, RR: forces.rear / 2 },
    torques: torques ?? {
      front: (brake?.torqueRequest?.front ?? 0),
      rear: (brake?.torqueRequest?.rear ?? 0),
    },
    fb, decel, accel,
    locked: { front: locked.front, rear: locked.rear },
    stopped: run.stopped, finished: run.finished, escaped: run.escaped,
    brake: brake ?? null,
  };
}

export function stepRun(run, input, dt = SIM_DT) {
  const V = run.vehicle;
  const pedal = clamp01(input.pedal ?? 0);
  const bias = clamp01(input.bias ?? idealFrontBias(V));
  const theta = slopeAngleAt(run.track, run.x);

  if (run.stopped) {
    run.locked = { front: false, rear: false };
    const holdNeed = V.mass * G * Math.sin(theta);
    const intentForce = requestedTireForce(V, theta, pedal);
    if (intentForce >= holdNeed - 1e-9) {
      const hold = evaluateHoldStep({ vehicle: V, theta, holdForce: holdNeed, bias });
      run.t += dt;
      run.frameCount += 1;
      run.frame = makeFrame(
        run, theta, pedal, bias, hold.loads, hold.forces, hold.fbTotal,
        run.locked, 0, 0, hold.trace, hold.torques,
      );
      return run.frame;
    }
    run.stopped = false; // 坡道上驻车力不足，溜车
  }

  const result = evaluateBrakeStep({ vehicle: V, theta, pedal, bias, prevLocked: run.locked });
  const fReq = result.trace.intent.requestedForce;
  const { loads, forces, locked: lockedNow } = result;

  // 首次抱死事件：保留锁止瞬间各轮法向载荷
  for (const ax of AXLES) {
    if (lockedNow[ax] && !run.locked[ax]) {
      run.events.push({
        type: 'lock', axle: ax, t: run.t, x: run.x, theta, pedal, bias,
        loads: { front: loads.front, rear: loads.rear },
        wheelLoads: wheelLoadsOf(loads),
        frameIndex: run.frameCount,
      });
    }
  }
  run.locked = { front: lockedNow.front, rear: lockedNow.rear };

  const fbTotal = result.fbTotal;
  const decel = fbTotal / V.mass; // 纵向减速 = 各轮力合成 / 质量
  const accel = G * Math.sin(theta) - decel;
  run.v += accel * dt;
  if (run.v <= 0) {
    run.v = 0;
    if (fReq >= V.mass * G * Math.sin(theta) - 1e-9) {
      run.stopped = true;
      run.events.push({ type: 'stop', t: run.t, x: run.x, frameIndex: run.frameCount });
    }
  }
  run.x += run.v * dt;
  run.t += dt;

  if (run.x >= run.track.length) { run.finished = true; run.escaped = true; }
  if (run.stopped) run.finished = true;

  run.frame = makeFrame(
    run, theta, pedal, bias, loads, forces, fbTotal, run.locked,
    decel, accel, result.trace, result.torques,
  );
  run.frameCount += 1;
  return run.frame;
}

// controller: (state) => {pedal, bias}，或直接给每拍输入数组（回放用）
export function simulate(scenario, controller, dt = SIM_DT, maxT = 60) {
  const run = createRun(scenario);
  const frames = [];
  const inputs = [];
  const maxSteps = Math.ceil(maxT / dt);
  for (let i = 0; i < maxSteps && !run.finished; i++) {
    const raw = typeof controller === 'function'
      ? controller({ t: run.t, x: run.x, v: run.v, stopped: run.stopped })
      : controller[Math.min(i, controller.length - 1)];
    const input = {
      pedal: clamp01(raw?.pedal ?? 0),
      bias: clamp01(raw?.bias ?? idealFrontBias(run.vehicle)),
    };
    inputs.push(input);
    stepRun(run, input, dt);
    frames.push(run.frame);
  }
  return { run, frames, inputs };
}
