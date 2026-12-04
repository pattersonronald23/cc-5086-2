// 阶段二（编排）：制动分配器。
// 执行顺序：踏板意图（总力矩命令）→ 按偏置拆到前后轴力矩 → 轮端按实际轮半径
// 还原力需求 → 轴荷快照参与附着包络 → 级联爬升裁决锁止次序；
// 某轴越过峰值附着即被轮端限幅并把超限量退回，分配器在刷新后的轴荷快照下
// 让另一轴继续尝试；最后汇总各轴“可用/已输出/未满足”反馈给踏板模块。
//
// 级联的锁止次序用需求爬升 λ∈[0,1] 解析求解：每个锁止组合下轮胎力是 λ 的
// 线性函数，故首个越限轴与越限位置可闭式求得，与历史 solveBraking 数值一致。

import { AXLES, G, clamp01, wheelRadiiOf } from './vehicle.js';
import { adjudicateAxle } from './wheelEnd.js';

const EPS = 1e-9;
const MAX_OUTER = 4;
const MAX_CLIMB_ITER = 6;

// 给定锁止集合，闭式回代“锁止轴滑动力 ↔ 轴荷转移”的耦合，求总制动力 fb 与轴荷快照。
function equilibrium(vehicle, theta, forceDemand, locked) {
  const wn = vehicle.mass * G * Math.cos(theta);
  const L = vehicle.wheelbase;
  const lf = vehicle.cgToFront;
  const lr = L - lf;
  const hOverL = vehicle.cgHeight / L;

  let A = 0; // 锁止轴 μ_slide·N_base 之和
  let B = 0; // 滚动轴需求力之和
  let C = 0; // 锁止轴载荷转移系数
  for (const ax of AXLES) {
    if (locked[ax]) {
      const nbase = (wn * (ax === 'front' ? lr : lf)) / L;
      A += vehicle.muSlide * nbase;
      C += (ax === 'front' ? 1 : -1) * vehicle.muSlide * hOverL;
    } else {
      B += forceDemand[ax];
    }
  }
  const fb = (A + B) / (1 - C);
  const loads = {
    front: (wn * lr + fb * vehicle.cgHeight) / L,
    rear: (wn * lf - fb * vehicle.cgHeight) / L,
  };
  return { wn, lr, lf, hOverL, fb, loads };
}

// 当前锁止集合下 fb(λ)=alpha+beta·λ（λ 为需求爬升比例）的系数。
function climbCoefs(vehicle, theta, forceDemand, locked) {
  const wn = vehicle.mass * G * Math.cos(theta);
  const L = vehicle.wheelbase;
  const lf = vehicle.cgToFront;
  const lr = L - lf;
  const hOverL = vehicle.cgHeight / L;
  let A = 0;
  let B = 0;
  let C = 0;
  for (const ax of AXLES) {
    if (locked[ax]) {
      A += vehicle.muSlide * wn * (ax === 'front' ? lr : lf) / L;
      C += (ax === 'front' ? 1 : -1) * vehicle.muSlide * hOverL;
    } else {
      B += forceDemand[ax];
    }
  }
  return { alpha: A / (1 - C), beta: B / (1 - C) };
}

/**
 * 分配 + 轮端反馈级联求解（单拍）。
 * @param {object} args
 * @param {object} args.vehicle
 * @param {number} args.theta 坡度角 rad
 * @param {object} args.intent mapPedalIntent 的输出
 * @param {number} args.bias 前轴力矩分配比例 0..1
 * @param {{front:boolean,rear:boolean}} [args.prevLocked] 上一拍锁止状态（迟滞）
 * @returns {object} DistributionResult（含每轴裁决、退回/未满足量与级联轨迹）
 */
export function distributeBrake({ vehicle, theta, intent, bias, prevLocked = { front: false, rear: false } }) {
  const b = clamp01(bias ?? 0.7);
  const radii = intent.radii ?? wheelRadiiOf(vehicle);

  // 分配器拆分的是【总制动力矩】（N·m）：偏置 = 前轴力矩份额。
  const torqueRequest = {
    front: intent.requestedTorque * b,
    rear: intent.requestedTorque * (1 - b),
  };
  // 轮端把力矩请求按本轴实际半径还原为接地面力需求（N）。
  const forceDemand = {
    front: torqueRequest.front / radii.front,
    rear: torqueRequest.rear / radii.rear,
  };

  const prev = { front: !!prevLocked.front, rear: !!prevLocked.rear };
  const locked = { front: prev.front, rear: prev.rear };
  const crossings = [];
  const releases = [];
  let rounds = 0;
  let finalSol = null;

  const crossingFor = (ax, alpha, beta, lambdaFloor) => {
    const wn = vehicle.mass * G * Math.cos(theta);
    const L = vehicle.wheelbase;
    const lf = vehicle.cgToFront;
    const lr = L - lf;
    const hOverL = vehicle.cgHeight / L;
    const sign = ax === 'front' ? 1 : -1;
    const nbase = (wn * (ax === 'front' ? lr : lf)) / L;
    const demandAx = forceDemand[ax];
    const loadAt = (l) => nbase + sign * hOverL * (alpha + beta * l);
    const capAt = (l) => vehicle.muPeak * Math.max(0, loadAt(l));

    if (lambdaFloor * demandAx > capAt(lambdaFloor) + EPS) {
      return { lambda: lambdaFloor, load: loadAt(lambdaFloor), cap: capAt(lambdaFloor) };
    }
    if (demandAx <= capAt(1) + EPS) return null;
    const den = demandAx - vehicle.muPeak * sign * hOverL * beta;
    if (den <= 0) return null;
    const l = (vehicle.muPeak * (nbase + sign * hOverL * alpha)) / den;
    const lambda = Math.min(1, Math.max(lambdaFloor, l));
    return { lambda, load: loadAt(lambda), cap: capAt(lambda) };
  };

  for (let outer = 0; outer < MAX_OUTER; outer++) {
    rounds += 1;
    let lambda = 0;
    for (let iter = 0; iter < MAX_CLIMB_ITER; iter++) {
      const { alpha, beta } = climbCoefs(vehicle, theta, forceDemand, locked);
      let best = null;
      for (const ax of AXLES) {
        if (locked[ax]) continue;
        const hit = crossingFor(ax, alpha, beta, lambda);
        if (hit && (!best || hit.lambda < best.lambda)) best = { ax, ...hit };
      }
      if (!best) break;

      const other = best.axle === 'front' ? 'rear' : 'front';
      crossings.push({
        seq: crossings.length + 1,
        axle: best.ax,
        otherAxle: other,
        lambda: best.lambda,
        loadSnapshot: { [best.ax]: best.load },
        peakCapAtCrossing: best.cap,
        forceDemandAtCrossing: best.lambda * forceDemand[best.ax],
        returnedForce: Math.max(0, best.lambda * forceDemand[best.ax] - best.cap),
      });
      locked[best.ax] = true;
      lambda = Math.min(1, Math.max(lambda, best.lambda));
    }

    finalSol = equilibrium(vehicle, theta, forceDemand, locked);

    // 粘滑迟滞：上一拍已锁的轴，需求回落到 μ_slide·N 以下才恢复滚动。
    let releasedAny = false;
    for (const ax of AXLES) {
      if (locked[ax] && prev[ax] && forceDemand[ax] <= vehicle.muSlide * Math.max(0, finalSol.loads[ax]) + EPS) {
        locked[ax] = false;
        releases.push({
          axle: ax,
          demandForce: forceDemand[ax],
          slideCapForce: vehicle.muSlide * Math.max(0, finalSol.loads[ax]),
          load: finalSol.loads[ax],
        });
        releasedAny = true;
      }
    }
    if (!releasedAny) break;
  }

  // 终裁：每个轴只经轮端限幅一次，输出与级联平衡同式的力/力矩。
  const verdicts = {};
  for (const ax of AXLES) {
    verdicts[ax] = adjudicateAxle({
      vehicle,
      axle: ax,
      torqueRequest: torqueRequest[ax],
      load: finalSol.loads[ax],
      locked: locked[ax],
    });
  }

  const deliveredForce = verdicts.front.deliveredForce + verdicts.rear.deliveredForce;
  const deliveredTorque = verdicts.front.deliveredTorque + verdicts.rear.deliveredTorque;
  const requestedForce = forceDemand.front + forceDemand.rear;
  const requestedTorque = torqueRequest.front + torqueRequest.rear;
  const unmetForce = Math.max(0, requestedForce - deliveredForce);
  const unmetTorque = Math.max(0, requestedTorque - deliveredTorque);

  // 反馈账本：轮端把超限/未满足量退回分配器，分配器汇总后随结果返回踏板模块。
  const feedback = AXLES.map((ax) => ({
    axle: ax,
    locked: verdicts[ax].locked,
    peakExcessForce: verdicts[ax].peakExcessForce, // 越过 μ_peak·N 的量（级联中触发换轴尝试）
    unmetForce: verdicts[ax].unmetForce, // 最终未满足制动量
    unmetTorque: verdicts[ax].unmetTorque,
    deliveredForce: verdicts[ax].deliveredForce,
    deliveredTorque: verdicts[ax].deliveredTorque,
    headroomForce: Math.max(0, verdicts[ax].capacity.peakForce - verdicts[ax].deliveredForce),
  }));

  const redistributions = crossings.map((c) => ({
    seq: c.seq,
    cappedAxle: c.axle,
    attemptAxle: c.otherAxle,
    lambda: c.lambda,
    // 越限瞬间该轴请求与峰值包络之差（闭合点≈0；真正的超限余额见 feedback 账本）。
    crossingGapForce: c.returnedForce,
    note: `${c.axle === 'front' ? '前' : '后'}轴在爬升 λ=${c.lambda.toFixed(3)} 触顶，`
      + `超限量退回分配器，${c.otherAxle === 'front' ? '前' : '后'}轴按刷新轴荷快照继续尝试`,
  }));

  return {
    stage: 'distributor',
    bias: b,
    radii,
    torqueRequest, // N·m，分配器下发
    forceDemand, // N，轮端换算后的接触力需求
    loadSnapshot: { ...finalSol.loads, total: finalSol.loads.front + finalSol.loads.rear },
    locked: { front: locked.front, rear: locked.rear },
    crossings,
    redistributions,
    releases,
    rounds,
    axles: verdicts,
    feedback,
    totals: {
      requestedForce,
      requestedTorque,
      deliveredForce,
      deliveredTorque,
      unmetForce,
      unmetTorque,
      accountClosed: Math.abs(requestedForce - deliveredForce - (verdicts.front.unmetForce + verdicts.rear.unmetForce)) < 1e-6,
    },
  };
}
