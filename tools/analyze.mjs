#!/usr/bin/env node
// 局面分析独立调用端：
//   node tools/analyze.mjs radius [--rear 0.28] [--json] [--out file]
//       同一条驾驶输入重跑带坡度的制动标线，对照更换后轮半径，
//       沿赛道定位前后轴锁死位置变化最大的地点。
//   node tools/analyze.mjs corner [--json]
//       固定进弯初速，复算前后制动转移时的首个锁止轮（含独立闭式复算）。
//   node tools/analyze.mjs all
//       依次执行以上全部样例（重载车下坡边界样例见 brake-report --scenario heavy-downhill）。

import { writeFile } from 'node:fs/promises';
import { slopedMarkerScenario, heavyDownhillScenario, SCENARIOS } from '../src/scenarios.js';
import {
  compareRearRadius, timeBrakeInputs, cornerEntryCase,
} from '../src/brake/analysis.js';
import {
  G, maxRequestDecel, idealFrontBias,
} from '../src/brake/vehicle.js';

function parseArgs(argv) {
  const opts = { _: [] };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a.startsWith('--')) {
      const key = a.slice(2);
      const next = argv[i + 1];
      if (next === undefined || next.startsWith('--')) opts[key] = true;
      else { opts[key] = next; i++; }
    } else opts._.push(a);
  }
  return opts;
}

const axleName = (ax) => (ax === 'front' ? '前轴' : '后轴');

// 独立闭式复算：按需求爬升顺序逐轴裁决（与新接口同级的独立实现），
// 返回首个越限轴与 λ；空集合下的首越限也可直接用单轴公式手算核对。
function independentFirstLock({ vehicle, theta, pedal, bias }) {
  const V = vehicle;
  const fReq = Math.max(0, V.mass * (pedal * maxRequestDecel(V) + G * Math.sin(theta)));
  const demand = { front: fReq * bias, rear: fReq * (1 - bias) };
  const wn = V.mass * G * Math.cos(theta);
  const L = V.wheelbase;
  const lf = V.cgToFront;
  const lr = L - lf;
  const hOverL = V.cgHeight / L;
  const locked = { front: false, rear: false };

  const coefs = () => {
    let A = 0; let B = 0; let C = 0;
    for (const ax of ['front', 'rear']) {
      if (locked[ax]) {
        A += V.muSlide * wn * (ax === 'front' ? lr : lf) / L;
        C += (ax === 'front' ? 1 : -1) * V.muSlide * hOverL;
      } else {
        B += demand[ax];
      }
    }
    return { alpha: A / (1 - C), beta: B / (1 - C) };
  };
  const crossing = (ax, alpha, beta, floor) => {
    const sign = ax === 'front' ? 1 : -1;
    const nbase = (wn * (ax === 'front' ? lr : lf)) / L;
    const capAt = (l) => V.muPeak * (nbase + sign * hOverL * (alpha + beta * l));
    const d = demand[ax];
    if (floor * d > capAt(floor) + 1e-9) return floor;
    if (d <= capAt(1) + 1e-9) return null;
    const den = d - V.muPeak * sign * hOverL * beta;
    if (den <= 0) return null;
    return Math.min(1, Math.max(floor, (V.muPeak * (nbase + sign * hOverL * alpha)) / den));
  };

  let lambda = 0;
  let first = null;
  for (let iter = 0; iter < 4; iter++) {
    const { alpha, beta } = coefs();
    let best = null;
    for (const ax of ['front', 'rear']) {
      if (locked[ax]) continue;
      const l = crossing(ax, alpha, beta, lambda);
      if (l !== null && (!best || l < best.lambda)) best = { ax, lambda: l };
    }
    if (!best) break;
    if (!first) first = best;
    locked[best.ax] = true;
    lambda = Math.min(1, Math.max(lambda, best.lambda));
  }
  return { demand, firstAxle: first?.ax ?? null, firstLambda: first?.lambda ?? null };
}

function runRadius(opts) {
  const scenario = slopedMarkerScenario();
  const ideal = idealFrontBias(scenario.vehicle);
  const rear = Number(opts['rear'] ?? 0.28);

  // 情形 B：踏板随时间加深（同一条爬升输入），半径变化可翻转首锁轴。
  const rampInputs = Array.from({ length: 1500 }, (_, i) => ({
    pedal: Math.min(1, 0.3 + i / 1200),
    bias: ideal,
  }));
  const ramp = compareRearRadius(scenario, rampInputs, { rearRadius: rear });

  // 情形 A：从起点恒定 0.75 踏板 / 0.74 偏置，制动跨越 x=50 的平路→下坡分界。
  const stepInputs = Array.from({ length: 1400 }, () => ({ pedal: 0.75, bias: 0.74 }));
  const step = compareRearRadius(scenario, stepInputs, { rearRadius: rear === 0.28 ? 0.3 : rear });

  return { ramp, step };
}

function printRadius(reports) {
  const { ramp, step } = reports;
  const line = (s = '') => console.log(s);
  line('── 后轮半径对照：同一份带坡度的制动标线输入（基准 r后=0.34m）──');
  for (const [tag, r] of [['踏板爬升情形', ramp], ['跨坡恒定踏板情形', step]]) {
    line(`\n[${tag}] 更换后轮半径 → ${r.radii.modified.rear} m`);
    line(`  基准：停于 ${r.base.stopX.toFixed(1)} m｜锁死 ${r.base.locks.map((l) => `${axleName(l.axle)}@${l.x.toFixed(1)}m`).join('，') || '无'}`);
    line(`  换轮：停于 ${r.modified.stopX.toFixed(1)} m｜锁死 ${r.modified.locks.map((l) => `${axleName(l.axle)}@${l.x.toFixed(1)}m`).join('，') || '无'}`);
    for (const sh of r.shifts) {
      if (sh.deltaX === null) {
        line(`  ${axleName(sh.axle)}：基准首锁 ${sh.baseX === null ? '无' : sh.baseX.toFixed(1) + 'm'}，换轮后 ${sh.modifiedX === null ? '无' : sh.modifiedX.toFixed(1) + 'm'}`);
      } else {
        line(`  ${axleName(sh.axle)}首锁位移 Δx=${sh.deltaX.toFixed(2)} m（${sh.baseX.toFixed(1)} → ${sh.modifiedX.toFixed(1)}）`);
      }
    }
    if (r.divergenceZone) {
      line(`  沿赛道锁止状态差异区间：x=${r.divergenceZone.x0.toFixed(1)}–${r.divergenceZone.x1.toFixed(1)} m（${r.divergenceZone.axles.map(axleName).join('/')}状态不同，共 ${r.divergenceCount} 个 0.5m 网格点）`);
    }
    line(`  变化最大地点：x≈${r.maxChangeLocation.x?.toFixed(1) ?? '—'} m —— ${r.maxChangeLocation.reason}`);
  }
}

function runCorner() {
  const cases = [
    { tag: '临界跨坡后轴先锁（0.75 踏板 / 0.74 偏置，v0=25）', args: { v0: 25, grade: 0.10, pedal: 0.75, bias: 0.74 } },
    { tag: '稳定偏置前轴先锁（1.0 踏板 / 0.86 前偏置，v0=28，6% 下坡）', args: { v0: 28, grade: 0.06, pedal: 1, bias: 0.86 } },
    { tag: '重载车下坡边界（0.72 踏板 / 理想偏置）', args: {
      v0: 25, grade: 0.14, pedal: 0.72,
      vehicleOverride: { mass: 8000, wheelbase: 4.2, cgToFront: 2.0, cgHeight: 1.1, muPeak: 0.9, muSlide: 0.63 },
    } },
  ];
  return cases.map((c) => {
    const result = cornerEntryCase(c.args);
    const oracle = independentFirstLock({
      vehicle: result.vehicle ?? result.scenario.vehicle,
      theta: result.theta,
      pedal: c.args.pedal,
      bias: result.bias,
    });
    return { tag: c.tag, args: c.args, result, oracle };
  });
}

function printCorner(cases) {
  console.log('── 固定进弯初速：前后制动转移时首个锁止轮复算 ──');
  for (const c of cases) {
    const r = c.result;
    console.log(`\n[${c.tag}]`);
    console.log(`  v0=${r.v0} m/s（${(r.v0 * 3.6).toFixed(0)} km/h）坡度=${(Math.tan(r.theta) * 100).toFixed(0)}% 踏板=${(c.args.pedal * 100).toFixed(0)}% 前偏置=${(r.bias * 100).toFixed(1)}%`);
    console.log(`  踏板意图：请求总力 ${r.intent.requestedForce} N｜总力矩 ${r.intent.requestedTorque} N·m`);
    for (const ax of ['front', 'rear']) {
      const a = r.axles[ax];
      console.log(`  ${axleName(ax)}：力需求 ${a.forceRequest} N｜轴荷 ${a.load} N｜峰值附着 ${a.peakForce} N｜输出 ${a.deliveredForce} N｜${a.locked ? '抱死滑动' : '滚动'}`);
    }
    console.log(`  新接口级联首越限：${r.firstLockAxle ? axleName(r.firstLockAxle) + `（爬升 λ=${r.firstCrossing.lambda.toFixed(4)}）` : '无轴越限'}`);
    console.log(`  独立闭式复算：首锁=${c.oracle.firstAxle ? axleName(c.oracle.firstAxle) : '无'}（λ=${c.oracle.firstLambda?.toFixed(4) ?? '—'}）`);
    console.log(`  整局重跑：停车 x=${r.stopRun.run.x.toFixed(1)} m；锁死事件 ${r.stopRun.run.events.filter((e) => e.type === 'lock').map((e) => `${axleName(e.axle)}@${e.x.toFixed(1)}m`).join('，') || '无'}`);
  }
  const heavy = heavyDownhillScenario();
  console.log(`\n边界样例场景在册：${heavy.name}（${heavy.id}），可用 brake-report --scenario heavy-downhill 复算停车距离。`);
  console.log(`在册场景：${SCENARIOS.map((f) => f().id).join(', ')}`);
}

async function main() {
  const opts = parseArgs(process.argv.slice(2));
  const command = opts._[0] ?? 'all';
  const json = !!opts.json;

  if (command === 'radius' || command === 'all') {
    const reports = runRadius(opts);
    if (json) console.log(JSON.stringify(reports, null, 2));
    else printRadius(reports);
    if (opts.out) await writeFile(opts.out, JSON.stringify(reports, null, 2));
  }
  if (command === 'corner' || command === 'all') {
    const cases = runCorner();
    if (json && command === 'corner') console.log(JSON.stringify(cases, null, 2));
    else if (!json) printCorner(cases);
    if (opts.out && command === 'corner') await writeFile(opts.out, JSON.stringify(cases, null, 2));
  }
  if (json && command === 'all' && !opts.out) {
    // all + json：radius 已输出，corner 不再重复
  }
}

main().catch((err) => { console.error(err); process.exit(1); });
