// 刹车平衡的共享车辆/赛道原语。
// 所有执行入口（调校界面 game.js、计时赛 simulate、独立 CLI、测试）都只从这里取
// 车辆参数与几何/载荷公式，保证单位与符号约定唯一。

export const G = 9.81;
export const SIM_DT = 1 / 120;

export const AXLES = ['front', 'rear'];
export const WHEELS = ['FL', 'FR', 'RL', 'RR'];
export const AXLE_WHEELS = { front: ['FL', 'FR'], rear: ['RL', 'RR'] };

export const DEFAULT_WHEEL_RADIUS = 0.34; // m，踏板力矩标定与默认轮半径

export function clamp01(v) {
  return v < 0 ? 0 : v > 1 ? 1 : v;
}

// wheelRadius 支持统一数值或按轴 { front, rear }（更换后轮半径的试验用）。
export function wheelRadiiOf(vehicle) {
  const r = vehicle.wheelRadius ?? DEFAULT_WHEEL_RADIUS;
  if (typeof r === 'number') return { front: r, rear: r };
  return {
    front: r.front ?? DEFAULT_WHEEL_RADIUS,
    rear: r.rear ?? DEFAULT_WHEEL_RADIUS,
  };
}

export function defaultVehicle(overrides = {}) {
  return {
    name: '试验车',
    mass: 1200, // kg
    wheelbase: 2.7, // m
    cgToFront: 1.15, // m（前轴到质心）
    cgHeight: 0.55, // m
    muPeak: 1.0, // 峰值附着系数
    muSlide: 0.72, // 抱死滑动附着系数
    wheelRadius: { front: DEFAULT_WHEEL_RADIUS, rear: DEFAULT_WHEEL_RADIUS }, // m
    ...overrides,
  };
}

// 线控制动踏板：0..1 映射到目标减速度，上限略高于附着极限，重刹可逼出抱死。
// 单位 m/s^2（踏板满行程对应的轮胎制动减速度）。
export function maxRequestDecel(vehicle) {
  return 1.15 * vehicle.muPeak * G;
}

export function slopeAngleAt(track, x) {
  let grade = track.segments[track.segments.length - 1].grade;
  for (const seg of track.segments) {
    if (x >= seg.x0 && x < seg.x1) { grade = seg.grade; break; }
  }
  // 约定：grade>0 表示高度随 x 下降（下坡），theta 取正，重力沿行进方向分量为 +G sinθ。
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

// 轴荷估计（快照）：tireForce 为轮胎纵向力总和（含坡道重力补偿分量），单位 N。
// 对质心取矩时制动力作用在接地面（质心下方 h），故转移量 = F*h/L。
// 返回前/后轴法向载荷 N；同一快照会广播给前后两个轮端限幅器。
export function axleLoads(vehicle, theta, tireForce) {
  const { mass, wheelbase: L, cgToFront: lf, cgHeight: h } = vehicle;
  const lr = L - lf;
  const wn = mass * G * Math.cos(theta);
  const fb = Math.max(0, tireForce);
  return {
    front: (wn * lr + fb * h) / L,
    rear: (wn * lf - fb * h) / L,
  };
}

export function loadSnapshot(vehicle, theta, tireForce) {
  const loads = axleLoads(vehicle, theta, tireForce);
  return {
    front: loads.front,
    rear: loads.rear,
    total: loads.front + loads.rear,
    tireForce: Math.max(0, tireForce),
  };
}

// 双轴同时到极限的前轴偏置（与坡度无关）：(lr + μh)/L。
// 偏置定义为前轴分得的制动力矩比例；默认前后轮半径相同，故也等于力比例。
export function idealFrontBias(vehicle) {
  const lr = vehicle.wheelbase - vehicle.cgToFront;
  return (lr + vehicle.muPeak * vehicle.cgHeight) / vehicle.wheelbase;
}

export function wheelLoadsOf(loads) {
  return { FL: loads.front / 2, FR: loads.front / 2, RL: loads.rear / 2, RR: loads.rear / 2 };
}
