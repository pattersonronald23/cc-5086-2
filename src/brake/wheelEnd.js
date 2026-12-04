// 阶段三：轮端限幅。
// 职责边界：只面对单个车轴的轮端——把分配器下发的力矩请求按实际轮半径换算成
// 接地面纵向力，用该轴收到的轴荷快照与 μ_peak/μ_slide 裁决可输出力矩、
// 抱死/滑动状态以及未满足量。它不知道踏板意图，也不做跨轴分配；
// 同一拍内每个轴只被限幅一次（distributor 保证不会重复限幅）。

import { wheelRadiiOf } from './vehicle.js';

const EPS = 1e-9;

// 车轴在给定轴荷快照下的可用附着包络（力与力矩两种单位都给出，便于外部契约核对）。
export function axleCapacity(vehicle, axle, load) {
  const radius = wheelRadiiOf(vehicle)[axle];
  const n = Math.max(0, load);
  const peakForce = vehicle.muPeak * n; // N，峰值附着
  const slideForce = vehicle.muSlide * n; // N，抱死滑动附着
  return {
    axle,
    radius, // m
    load: n, // N，轴荷快照
    peakForce, // N
    slideForce, // N
    peakTorque: peakForce * radius, // N·m
    slideTorque: slideForce * radius, // N·m
  };
}

/**
 * 单轴轮端裁决（纯函数）。
 * @param {object} args
 * @param {object} args.vehicle
 * @param {'front'|'rear'} args.axle
 * @param {number} args.torqueRequest 分配器下发的该轴力矩请求 N·m
 * @param {number} args.load 本拍广播到该轴的轴荷快照 N
 * @param {boolean} args.locked 级联求解确定的该轴锁止状态
 * @returns {AxleVerdict}
 */
export function adjudicateAxle({ vehicle, axle, torqueRequest, load, locked }) {
  const cap = axleCapacity(vehicle, axle, load);
  const forceRequest = torqueRequest / cap.radius; // T = F·r → F = T/r
  const isLocked = !!locked;

  // 滚动轴输出请求力（级联已保证其需求不越过峰值包络）；
  // 锁死轴按滑动附着输出 μ_slide·N（车轮抱死拖滑）。
  const deliveredForce = isLocked ? cap.slideForce : forceRequest;
  const deliveredTorque = deliveredForce * cap.radius;

  const excessForce = Math.max(0, forceRequest - cap.peakForce);
  const unmetForce = Math.max(0, forceRequest - deliveredForce);
  const unmetTorque = unmetForce * cap.radius;

  return {
    axle,
    mode: isLocked ? 'sliding' : 'rolling',
    radius: cap.radius,
    load: cap.load,
    torqueRequest, // N·m
    forceRequest, // N（由力矩/轮半径换算）
    capacity: cap,
    locked: isLocked,
    deliveredForce, // N，轮端实际输出的制动力（单轴，含左右两轮合计）
    deliveredTorque, // N·m，轮端实际输出制动力矩
    peakExcessForce: excessForce, // N，越过峰值附着的部分（退回分配器）
    peakExcessTorque: excessForce * cap.radius, // N·m
    unmetForce, // N，相对请求最终未满足的制动量（反馈给分配器/踏板模块）
    unmetTorque, // N·m
    utilization: cap.peakForce > 0 ? deliveredForce / cap.peakForce : 0,
  };
}

// 锁止迟滞规则：上一拍已锁的轴，只有当该轴需求回落到 μ_slide·N 以下才恢复滚动。
export function shouldReleaseLock({ vehicle, axle, forceDemand, load, prevLocked }) {
  if (!prevLocked) return false;
  const cap = axleCapacity(vehicle, axle, load);
  return forceDemand <= cap.slideForce + EPS;
}
