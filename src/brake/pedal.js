// 阶段一：踏板映射（踏板意图）。
// 职责边界：只把踏板开度翻译成带单位的制动意图，不读取轴荷、不做附着限幅。
// 踏板开度 0..1 是驾驶员输入；映射标定不随后轮半径变化——
// 更换后轮半径时保留同一踏板输入，总力矩命令保持不变，变化只发生在轮端力换算。

import { G, clamp01, maxRequestDecel, wheelRadiiOf } from './vehicle.js';

/**
 * @param {object} vehicle 车辆参数
 * @param {number} pedal 踏板开度 0..1
 * @param {number} theta 坡度角 rad（正=下坡，见 vehicle.slopeAngleAt 约定）
 * @returns {PedalIntent}
 */
export function mapPedalIntent(vehicle, pedal, theta) {
  const level = clamp01(pedal ?? 0);

  // 踏板 → 驾驶员期望的净减速度（m/s^2）：满行程 = 1.15 μ_peak g，重刹可逼出抱死。
  const driverDecel = level * maxRequestDecel(vehicle);

  // 坡道重力沿行进方向的减速度分量（下坡为正，帮助加速；制动系统需补偿它，
  // 才能让同一踏板在平路与坡上给出相同的车辆净减速度）。
  const gradeDecel = G * Math.sin(theta);

  // 制动系统必须在接地面产生的总纵向力（N）= m *（驾驶员目标 + 坡道补偿）。
  const brakeDecelDemand = driverDecel + gradeDecel;
  const requestedForce = Math.max(0, vehicle.mass * brakeDecelDemand);

  // 踏板映射到车轮总制动力矩（N·m）：以标定轮半径把力需求换算为力矩命令。
  // 标定半径默认取前轴半径（默认车前后均为 0.34 m）；实验更换后轮半径不会改这里，
  // 因此“保留原踏板输入 ⇒ 同一总力矩命令”成立。
  const radii = wheelRadiiOf(vehicle);
  const calibRadius = vehicle.pedalRadius ?? radii.front;
  const requestedTorque = requestedForce * calibRadius;

  return {
    stage: 'pedal',
    pedal: level,
    theta,
    driverDecel, // m/s^2 踏板意图对应的目标净减速度
    gradeDecel, // m/s^2 坡道重力分量（需制动补偿的部分）
    brakeDecelDemand, // m/s^2 轮胎力需提供的减速度
    requestedForce, // N 总轮胎制动力需求
    requestedTorque, // N·m 总制动力矩命令
    calibRadius, // m 踏板力矩标定半径
    radii, // { front, rear } 实际轮半径
  };
}

// 兼容旧调用：踏板 + 坡度 → 总轮胎力需求（与历史 physics.requestedTireForce 同式）。
export function requestedTireForce(vehicle, theta, pedal) {
  return mapPedalIntent(vehicle, pedal, theta).requestedForce;
}
