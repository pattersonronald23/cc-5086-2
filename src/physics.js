export const G = 9.81;
export const SIM_DT = 1 / 120;

export const AXLES = ['front', 'rear'];
export const WHEELS = ['FL', 'FR', 'RL', 'RR'];
export const AXLE_WHEELS = { front: ['FL', 'FR'], rear: ['RL', 'RR'] };

export function clamp01(v) {
  return v < 0 ? 0 : v > 1 ? 1 : v;
}

export function defaultVehicle(overrides = {}) {
  return {
    name: '试验车',
    mass: 1200,
    wheelbase: 2.7,
    cgToFront: 1.15,
    cgHeight: 0.55,
    muPeak: 1.0,
    muSlide: 0.72,
    ...overrides,
  };
}

// 线控制动踏板：0..1 映射到目标减速度，上限略高于附着极限，重刹可逼出抱死
export function maxRequestDecel(vehicle) {
  return 1.15 * vehicle.muPeak * G;
}

export function slopeAngleAt(track, x) {
  let grade = track.segments[track.segments.length - 1].grade;
  for (const seg of track.segments) {
    if (x >= seg.x0 && x < seg.x1) { grade = seg.grade; break; }
  }
  return Math.atan(grade);
}

export function trackHeightAt(track, x) {
  let y = 0;
  for (const seg of track.segments) {
    if (x <= seg.x0) break;
    const to = Math.min(x, seg.x1);
    y -= seg.grade * (to - seg.x0);
    if (x <= seg.x1) break;
  }
  return y;
}

// 轴荷：tireForce 为轮胎纵向力总和（含坡道驻车分量）。
// 对质心取矩时坡度上的摩擦/制动力作用在接地面（质心下方 h），故转移量 = F*h/L。
export function axleLoads(vehicle, theta, tireForce) {
  const { mass, wheelbase: L, cgToFront: lf, cgHeight: h } = vehicle;
  const lr = L - lf;
  const wn = mass * G * Math.cos(theta);
  return {
    front: (wn * lr + tireForce * h) / L,
    rear: (wn * lf - tireForce * h) / L,
  };
}

// 双轴同时到极限的前轴偏置（与坡度无关）：(lr + μh)/L
export function idealFrontBias(vehicle) {
  const lr = vehicle.wheelbase - vehicle.cgToFront;
  return (lr + vehicle.muPeak * vehicle.cgHeight) / vehicle.wheelbase;
}

// 踏板 = 目标减速度；坡道上系统自动补偿重力分量，
// 因此同一踏板驶上坡度后所需轮胎力改变 → 前后轴抓地重新分配
export function requestedTireForce(vehicle, theta, pedal) {
  const target = clamp01(pedal) * maxRequestDecel(vehicle);
  return Math.max(0, vehicle.mass * (target + G * Math.sin(theta)));
}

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

function wheelLoadsOf(loads) {
  return { FL: loads.front / 2, FR: loads.front / 2, RL: loads.rear / 2, RR: loads.rear / 2 };
}

// 需求爬升级联求解：制动力需求从零爬升到目标值的过程中，滚动轴在需求越过
// μ_peak*N(λ) 处依次起滑锁定（λ 为爬升比例）。每个锁死组合下轮胎力是 λ 的线性
// 函数，故锁定次序可解析求得。上一拍已锁定的轴在需求低于 μ_slide*N 时恢复滚动。
function solveBraking(V, theta, demand, prevLocked) {
  const wn = V.mass * G * Math.cos(theta);
  const lf = V.cgToFront;
  const lr = V.wheelbase - lf;
  const hOverL = V.cgHeight / V.wheelbase;
  const locked = { front: !!prevLocked.front, rear: !!prevLocked.rear };

  const coefs = (set) => {
    // fb(λ) = α + βλ：锁定轴出力 μ_slide*N(fb)，滚动轴出力 λ*需求
    let A = 0;
    let B = 0;
    let C = 0;
    for (const ax of AXLES) {
      if (set[ax]) {
        A += V.muSlide * wn * (ax === 'front' ? lr : lf) / V.wheelbase;
        C += (ax === 'front' ? 1 : -1) * V.muSlide * hOverL;
      } else {
        B += demand[ax];
      }
    }
    return { alpha: A / (1 - C), beta: B / (1 - C) };
  };

  const lockCrossing = (ax, alpha, beta, lambda) => {
    const sign = ax === 'front' ? 1 : -1;
    const nbase = wn * (ax === 'front' ? lr : lf) / V.wheelbase;
    const capAt = (l) => V.muPeak * (nbase + sign * hOverL * (alpha + beta * l));
    // 爬升位置 λ 处的需求为 λ·需求
    if (lambda * demand[ax] > capAt(lambda) + 1e-9) return lambda; // 当前已越限
    if (demand[ax] <= capAt(1) + 1e-9) return null; // 爬升全程不越限
    const den = demand[ax] - V.muPeak * sign * hOverL * beta;
    if (den <= 0) return null;
    const l = (V.muPeak * (nbase + sign * hOverL * alpha)) / den;
    return Math.min(1, Math.max(lambda, l));
  };

  for (let outer = 0; outer < 4; outer++) {
    let lambda = 0;
    for (let iter = 0; iter < 6; iter++) {
      const { alpha, beta } = coefs(locked);
      let bestLambda = Infinity;
      let bestAxle = null;
      for (const ax of AXLES) {
        if (locked[ax]) continue;
        const l = lockCrossing(ax, alpha, beta, lambda);
        if (l !== null && l < bestLambda) { bestLambda = l; bestAxle = ax; }
      }
      if (!bestAxle) break;
      locked[bestAxle] = true;
      lambda = Math.min(1, Math.max(lambda, bestLambda));
    }
    const sol = finalize(V, wn, lr, hOverL, demand, locked);
    // 粘滑迟滞：上一拍锁定的轴，需求回落到 μ_slide*N 以下才恢复滚动
    let released = false;
    for (const ax of AXLES) {
      if (locked[ax] && prevLocked[ax] && demand[ax] <= V.muSlide * Math.max(0, sol.loads[ax]) + 1e-9) {
        locked[ax] = false;
        released = true;
      }
    }
    if (!released) return sol;
  }
  return finalize(V, wn, lr, hOverL, demand, locked);
}

function finalize(V, wn, lr, hOverL, demand, locked) {
  const L = V.wheelbase;
  const lf = L - lr;
  // 锁定轴的力依赖载荷，载荷依赖 fb：闭式回代
  let A = 0;
  let B = 0;
  let C = 0;
  for (const ax of AXLES) {
    if (locked[ax]) {
      A += V.muSlide * wn * (ax === 'front' ? lr : lf) / L;
      C += (ax === 'front' ? 1 : -1) * V.muSlide * hOverL;
    } else {
      B += demand[ax];
    }
  }
  const fb = (A + B) / (1 - C);
  const loads = {
    front: (wn * lr + fb * V.cgHeight) / L,
    rear: (wn * lf - fb * V.cgHeight) / L,
  };
  const forces = {
    front: locked.front ? V.muSlide * Math.max(0, loads.front) : demand.front,
    rear: locked.rear ? V.muSlide * Math.max(0, loads.rear) : demand.rear,
  };
  return { loads, forces, locked: { front: locked.front, rear: locked.rear } };
}

function makeFrame(run, theta, pedal, bias, loads, forces, fb, locked, decel, accel) {
  return {
    t: run.t, x: run.x, v: run.v, theta, pedal, bias,
    loads: { front: loads.front, rear: loads.rear },
    wheelLoads: wheelLoadsOf(loads),
    forces: { front: forces.front, rear: forces.rear },
    wheelForces: { FL: forces.front / 2, FR: forces.front / 2, RL: forces.rear / 2, RR: forces.rear / 2 },
    fb, decel, accel,
    locked: { front: locked.front, rear: locked.rear },
    stopped: run.stopped, finished: run.finished, escaped: run.escaped,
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
    if (requestedTireForce(V, theta, pedal) >= holdNeed - 1e-9) {
      const loads = axleLoads(V, theta, holdNeed);
      const forces = { front: holdNeed * bias, rear: holdNeed * (1 - bias) };
      run.t += dt;
      run.frameCount += 1;
      run.frame = makeFrame(run, theta, pedal, bias, loads, forces, holdNeed, run.locked, 0, 0);
      return run.frame;
    }
    run.stopped = false; // 坡道上驻车力不足，溜车
  }

  const fReq = requestedTireForce(V, theta, pedal);
  const demand = { front: fReq * bias, rear: fReq * (1 - bias) };
  const { loads, forces, locked: lockedNow } = solveBraking(V, theta, demand, run.locked);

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

  const fbTotal = forces.front + forces.rear;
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

  run.frame = makeFrame(run, theta, pedal, bias, loads, forces, fbTotal, run.locked, decel, accel);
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
