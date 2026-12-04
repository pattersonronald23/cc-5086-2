// 刹车平衡新接口：调校界面与计时赛共用的单拍执行顺序。
//
//   1) pedal 映射      mapPedalIntent   踏板开度 → 带单位的制动意图（减速度/力/力矩）
//   2) 轴荷估计        loadSnapshot     由当前制动力估计前后轴荷快照并向两端广播
//   3) 制动分配        distributeBrake  偏置拆分总力矩，级联裁决锁止与退回/再尝试
//   4) 轮端限幅        adjudicateAxle   每轴一次 μN 限幅，输出可用力矩与未满足量
//   5) 反馈汇总        trace.totals      未满足制动量回传踏板模块（本拍结果携带）
//
// 运动学积分仍由 src/physics.js 的 stepRun 负责（v/x 积分、停车/完赛、事件），
// 但每拍的制动裁决唯一来自这里，UI 主循环与 simulate/CLI/测试走同一条路径。

import { clamp01, idealFrontBias, G, wheelRadiiOf, loadSnapshot } from './vehicle.js';
import { mapPedalIntent } from './pedal.js';
import { distributeBrake } from './distributor.js';
import { adjudicateAxle } from './wheelEnd.js';

export const BRAKE_INTERFACE_VERSION = 'brake-balance/v1';

/**
 * 单拍刹车平衡求值（纯计算，不修改 run 状态）。
 * @param {object} args
 * @param {object} args.vehicle 车辆参数（可含 wheelRadius: number|{front,rear}）
 * @param {number} args.theta 坡度角 rad
 * @param {number} args.pedal 踏板开度 0..1
 * @param {number} [args.bias] 前轴力矩分配比例；缺省取理想偏置
 * @param {{front:boolean,rear:boolean}} [args.prevLocked] 上一拍锁止状态
 * @returns {BrakeStepResult}
 */
export function evaluateBrakeStep({ vehicle, theta, pedal, bias, prevLocked = { front: false, rear: false } }) {
  const b = clamp01(bias ?? idealFrontBias(vehicle));

  // 阶段 1：踏板意图（与轮半径更换无关的标定映射）。
  const intent = mapPedalIntent(vehicle, pedal, theta);

  // 阶段 2+3+4：轴荷快照在级联中随锁止组合刷新并广播；分配器内部完成轮端限幅。
  const distribution = distributeBrake({ vehicle, theta, intent, bias: b, prevLocked });

  const loads = { ...distribution.loadSnapshot };
  delete loads.total;
  const forces = {
    front: distribution.axles.front.deliveredForce,
    rear: distribution.axles.rear.deliveredForce,
  };

  const trace = {
    schema: BRAKE_INTERFACE_VERSION,
    order: ['pedal-map', 'axle-load-snapshot', 'brake-distributor', 'wheel-end-limit', 'feedback-to-pedal'],
    intent,
    bias: b,
    loadSnapshot: distribution.loadSnapshot,
    torqueRequest: distribution.torqueRequest,
    forceDemand: distribution.forceDemand,
    axles: distribution.axles,
    crossings: distribution.crossings,
    redistributions: distribution.redistributions,
    releases: distribution.releases,
    rounds: distribution.rounds,
    feedback: distribution.feedback,
    totals: distribution.totals,
  };

  const fbTotal = forces.front + forces.rear;
  const decel = fbTotal / vehicle.mass; // 纵向减速 = 各轮力合成 / 质量（原有规则）

  return {
    loads,
    forces,
    torques: {
      front: distribution.axles.front.deliveredTorque,
      rear: distribution.axles.rear.deliveredTorque,
    },
    locked: { ...distribution.locked },
    fbTotal,
    decel,
    unmet: { ...distribution.totals },
    trace,
  };
}

/**
 * 坡道驻车保持拍：踏板/驻车所需的重力补偿力按偏置分到两轴，同样经过轮端裁决，
 * 保证画面与回放里的每一帧都来自同一接口（驻车力远小于附着包络，通常无限幅）。
 * @param {object} args
 * @param {object} args.vehicle
 * @param {number} args.theta
 * @param {number} args.holdForce 驻车所需总轮胎力 N（= m·g·sinθ）
 * @param {number} args.bias
 */
export function evaluateHoldStep({ vehicle, theta, holdForce, bias }) {
  const b = clamp01(bias ?? idealFrontBias(vehicle));
  const radii = wheelRadiiOf(vehicle);
  const torqueTotal = holdForce * radii.front;
  const intent = {
    stage: 'pedal', pedal: 0, theta,
    driverDecel: 0,
    gradeDecel: G * Math.sin(theta),
    brakeDecelDemand: holdForce / vehicle.mass,
    requestedForce: holdForce,
    requestedTorque: torqueTotal,
    calibRadius: radii.front,
    radii,
  };
  const distribution = distributeBrake({ vehicle, theta, intent, bias: b, prevLocked: { front: false, rear: false } });
  const loads = { ...distribution.loadSnapshot };
  delete loads.total;
  const forces = {
    front: distribution.axles.front.deliveredForce,
    rear: distribution.axles.rear.deliveredForce,
  };
  const trace = {
    schema: BRAKE_INTERFACE_VERSION,
    order: ['hold-demand', 'axle-load-snapshot', 'brake-distributor', 'wheel-end-limit'],
    mode: 'hold',
    intent,
    bias: b,
    loadSnapshot: distribution.loadSnapshot,
    torqueRequest: distribution.torqueRequest,
    forceDemand: distribution.forceDemand,
    axles: distribution.axles,
    crossings: distribution.crossings,
    redistributions: distribution.redistributions,
    releases: distribution.releases,
    rounds: distribution.rounds,
    feedback: distribution.feedback,
    totals: distribution.totals,
  };
  const fbTotal = forces.front + forces.rear;
  return {
    loads,
    forces,
    torques: { front: distribution.axles.front.deliveredTorque, rear: distribution.axles.rear.deliveredTorque },
    locked: { front: false, rear: false },
    fbTotal,
    decel: 0,
    unmet: { ...distribution.totals },
    trace,
  };
}

// 供独立调用端按一份输入序列复算整条局面（与 physics.simulate 的区别仅在于
// 这里返回纯制动接口记录；运动学推进请用 physics.simulate，帧上已带 trace）。
export function summarizeStep(result) {
  return {
    loads: result.loads,
    forces: result.forces,
    torques: result.torques,
    locked: result.locked,
    decel: result.decel,
    unmet: result.unmet,
    axles: Object.fromEntries(
      Object.entries(result.trace.axles).map(([ax, v]) => [
        ax,
        {
          mode: v.mode,
          radius: v.radius,
          torqueRequest: v.torqueRequest,
          forceRequest: v.forceRequest,
          load: v.load,
          peakForce: v.capacity.peakForce,
          deliveredForce: v.deliveredForce,
          deliveredTorque: v.deliveredTorque,
          unmetForce: v.unmetForce,
        },
      ]),
    ),
  };
}

// 保持 adjudicateAxle 可从管道模块直接引用（外部调用契约的一部分）。
export { adjudicateAxle, loadSnapshot };
