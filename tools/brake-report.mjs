#!/usr/bin/env node
// 独立调用端：不经过浏览器/图形入口，直接用共享刹车平衡接口求值一份带坡度的
// 制动标线局面。输出人类可读报告或 --json 中间值（供入口 parity 比较）。
//
// 用法：
//   node tools/brake-report.mjs                         # 带坡度制动标线，临界踏板 0.77 + 理想偏置
//   node tools/brake-report.mjs --pedal 1 --bias ideal  # 重刹对比
//   node tools/brake-report.mjs --scenario heavy-downhill --pedal 0.72
//   node tools/brake-report.mjs --inputs /tmp/inputs.json --json
//   node tools/brake-report.mjs --rear-radius 0.28 --json --out /tmp/report.json

import { readFile, writeFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';
import {
  simulate, idealFrontBias, BRAKE_INTERFACE_VERSION,
} from '../src/physics.js';
import {
  SCENARIOS, markerBrakeController, biasPresets,
} from '../src/scenarios.js';

const here = dirname(fileURLToPath(import.meta.url));
const root = join(here, '..');

function parseArgs(argv) {
  const opts = { _: [] };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a.startsWith('--')) {
      const key = a.slice(2);
      const next = argv[i + 1];
      if (next === undefined || next.startsWith('--')) { opts[key] = true; }
      else { opts[key] = next; i++; }
    } else {
      opts._.push(a);
    }
  }
  return opts;
}

function pickScenario(idOrName) {
  const factories = SCENARIOS;
  let s = null;
  if (idOrName) {
    s = factories.map((f) => f()).find((c) => c.id === idOrName || c.name === idOrName) ?? null;
  }
  if (!s) s = factories[0]();
  return s;
}

function resolveBias(value, vehicle) {
  const ideal = idealFrontBias(vehicle);
  if (value === undefined || value === 'ideal') return ideal;
  if (value === 'stable' || value === 'shortest') {
    return biasPresets(vehicle)[value].front;
  }
  const n = Number(value);
  return Number.isFinite(n) ? Math.min(1, Math.max(0, n)) : ideal;
}

function frameIntermediate(f) {
  return {
    t: +f.t.toFixed(6), x: +f.x.toFixed(6), v: +f.v.toFixed(6), theta: +f.theta.toFixed(6),
    pedal: f.pedal, bias: f.bias,
    loads: { front: +f.loads.front.toFixed(3), rear: +f.loads.rear.toFixed(3) },
    forces: { front: +f.forces.front.toFixed(3), rear: +f.forces.rear.toFixed(3) },
    torques: { front: +f.torques.front.toFixed(3), rear: +f.torques.rear.toFixed(3) },
    decel: +f.decel.toFixed(6), accel: +f.accel.toFixed(6),
    locked: { ...f.locked },
    brake: f.brake ? {
      schema: f.brake.schema,
      intent: {
        driverDecel: +f.brake.intent.driverDecel.toFixed(6),
        gradeDecel: +f.brake.intent.gradeDecel.toFixed(6),
        requestedForce: +f.brake.intent.requestedForce.toFixed(3),
        requestedTorque: +f.brake.intent.requestedTorque.toFixed(3),
        calibRadius: f.brake.intent.calibRadius,
        radii: f.brake.intent.radii,
      },
      torqueRequest: {
        front: +f.brake.torqueRequest.front.toFixed(3), rear: +f.brake.torqueRequest.rear.toFixed(3),
      },
      forceDemand: {
        front: +f.brake.forceDemand.front.toFixed(3), rear: +f.brake.forceDemand.rear.toFixed(3),
      },
      loadSnapshot: {
        front: +f.brake.loadSnapshot.front.toFixed(3), rear: +f.brake.loadSnapshot.rear.toFixed(3),
      },
      axles: Object.fromEntries(Object.entries(f.brake.axles).map(([ax, v]) => [ax, {
        mode: v.mode, radius: v.radius, locked: v.locked,
        torqueRequest: +v.torqueRequest.toFixed(3),
        forceRequest: +v.forceRequest.toFixed(3),
        load: +v.load.toFixed(3),
        peakForce: +v.capacity.peakForce.toFixed(3),
        slideForce: +v.capacity.slideForce.toFixed(3),
        deliveredForce: +v.deliveredForce.toFixed(3),
        deliveredTorque: +v.deliveredTorque.toFixed(3),
        unmetForce: +v.unmetForce.toFixed(3),
        unmetTorque: +v.unmetTorque.toFixed(3),
      }])),
      crossings: f.brake.crossings.map((c) => ({
        seq: c.seq, axle: c.axle, lambda: +c.lambda.toFixed(6),
      })),
      totals: {
        requestedForce: +f.brake.totals.requestedForce.toFixed(3),
        deliveredForce: +f.brake.totals.deliveredForce.toFixed(3),
        unmetForce: +f.brake.totals.unmetForce.toFixed(3),
        accountClosed: f.brake.totals.accountClosed,
      },
    } : null,
  };
}

async function main() {
  const opts = parseArgs(process.argv.slice(2));
  const scenario = pickScenario(opts.scenario);

  if (opts['rear-radius'] !== undefined || opts['front-radius'] !== undefined) {
    const rr = opts['rear-radius'] === undefined ? scenario.vehicle.wheelRadius.rear
      : Number(opts['rear-radius']);
    const fr = opts['front-radius'] === undefined
      ? (typeof scenario.vehicle.wheelRadius === 'object' ? scenario.vehicle.wheelRadius.front : 0.34)
      : Number(opts['front-radius']);
    scenario.vehicle = { ...scenario.vehicle, wheelRadius: { front: fr, rear: rr } };
  }

  const pedal = opts.pedal === undefined ? 0.77 : Number(opts.pedal);
  const bias = resolveBias(opts.bias ?? (opts.bias === undefined ? 'ideal' : opts.bias), scenario.vehicle);

  let inputs;
  let driverKind;
  if (opts.inputs) {
    const raw = JSON.parse(await readFile(opts.inputs, 'utf8'));
    if (!Array.isArray(raw)) throw new Error('--inputs 文件必须是 [{pedal,bias}, ...] 数组');
    inputs = raw.map((d) => ({ pedal: Number(d.pedal ?? 0), bias: Number(d.bias ?? bias) }));
    driverKind = `inputs:${opts.inputs}`;
  } else if (opts.controller === 'constant') {
    inputs = () => ({ pedal, bias });
    driverKind = 'constant';
  } else {
    inputs = markerBrakeController(scenario, { pedal, bias });
    driverKind = 'marker';
  }

  const { run, frames } = simulate(scenario, inputs);

  // 契约自检：每拍纵向减速必须等于四轮力合成；反馈账本必须闭合。
  let synthOk = true;
  let accountOk = true;
  for (const f of frames) {
    const sum = f.wheelForces.FL + f.wheelForces.FR + f.wheelForces.RL + f.wheelForces.RR;
    if (Math.abs(f.decel - sum / scenario.vehicle.mass) > 1e-9) synthOk = false;
    if (f.brake && !f.brake.totals.accountClosed) accountOk = false;
  }

  const locks = run.events.filter((e) => e.type === 'lock').map((e) => ({
    axle: e.axle, x: +e.x.toFixed(3), t: +e.t.toFixed(3), frameIndex: e.frameIndex,
    theta: +e.theta.toFixed(5),
    loads: { front: +e.loads.front.toFixed(1), rear: +e.loads.rear.toFixed(1) },
  }));
  const last = frames[frames.length - 1];

  const report = {
    tool: 'tools/brake-report.mjs',
    interface: BRAKE_INTERFACE_VERSION,
    driver: driverKind,
    options: { pedal, bias: +bias.toFixed(6) },
    scenario: { id: scenario.id, name: scenario.name, markerX: scenario.markerX ?? null },
    vehicle: {
      name: scenario.vehicle.name,
      mass: scenario.vehicle.mass,
      wheelbase: scenario.vehicle.wheelbase,
      cgToFront: scenario.vehicle.cgToFront,
      cgHeight: scenario.vehicle.cgHeight,
      muPeak: scenario.vehicle.muPeak,
      muSlide: scenario.vehicle.muSlide,
      wheelRadius: scenario.vehicle.wheelRadius,
    },
    result: {
      stopX: +run.x.toFixed(3),
      t: +run.t.toFixed(2),
      frames: frames.length,
      stopped: run.stopped,
      escaped: run.escaped,
    },
    locks,
    lastFeedback: last?.brake ? {
      requestedForce: +last.brake.totals.requestedForce.toFixed(1),
      deliveredForce: +last.brake.totals.deliveredForce.toFixed(1),
      unmetForce: +last.brake.totals.unmetForce.toFixed(1),
    } : null,
    invariants: { decelFromWheelForces: synthOk, feedbackAccountClosed: accountOk },
    frames: opts.json ? frames.map(frameIntermediate) : undefined,
  };

  if (opts.out) {
    await writeFile(opts.out, JSON.stringify(report, null, 2));
  }
  if (opts.json) {
    process.stdout.write(JSON.stringify(report, null, opts.out ? 0 : 2));
    if (opts.out) process.stdout.write(`\n报告已写入 ${opts.out}\n`);
    return;
  }

  // 人类可读报告
  const line = (s) => process.stdout.write(s + '\n');
  line(`刹车平衡报告 · ${scenario.name}（${scenario.id}）`);
  line(`接口 ${BRAKE_INTERFACE_VERSION}｜驱动 ${driverKind}｜踏板 ${(pedal * 100).toFixed(0)}%｜前偏置 ${(bias * 100).toFixed(1)}%`);
  line(`车辆 ${scenario.vehicle.name} m=${scenario.vehicle.mass}kg μ=${scenario.vehicle.muPeak}/${scenario.vehicle.muSlide}`
    + ` 轮半径 前${scenario.vehicle.wheelRadius.front ?? scenario.vehicle.wheelRadius}m/后${scenario.vehicle.wheelRadius.rear ?? scenario.vehicle.wheelRadius}m`);
  line(`停车点 x=${run.x.toFixed(2)} m（t=${run.t.toFixed(2)}s，${frames.length} 拍）`
    + `${run.escaped ? '｜冲出赛道' : run.stopped ? '｜已停住' : ''}`);
  if (locks.length === 0) {
    line('前后轴均无抱死：轮端限幅未触发（踏板/偏置在附着包络内）。');
  } else {
    for (const l of locks) {
      line(`  锁死 ${l.axle === 'front' ? '前轴' : '后轴'} @ x=${l.x.toFixed(1)} m, t=${l.t.toFixed(2)}s`
        + `｜当拍轴荷 前${(l.loads.front / 1000).toFixed(1)}kN 后${(l.loads.rear / 1000).toFixed(1)}kN`);
    }
    const first = locks[0];
    line(`首个锁止轮：${first.axle === 'front' ? '前轴（FL/FR）' : '后轴（RL/RR）'}，位置 x=${first.x.toFixed(1)} m`);
  }
  if (report.lastFeedback) {
    line(`末拍反馈账本：请求 ${report.lastFeedback.requestedForce.toFixed(0)}N｜输出 ${report.lastFeedback.deliveredForce.toFixed(0)}N`
      + `｜未满足 ${report.lastFeedback.unmetForce.toFixed(0)}N（退回踏板模块）`);
  }
  line(`契约自检：纵向减速=各轮力合成 ${synthOk ? 'OK' : 'FAIL'}｜反馈账本闭合 ${accountOk ? 'OK' : 'FAIL'}`);
  if (!synthOk || !accountOk) process.exitCode = 1;
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
