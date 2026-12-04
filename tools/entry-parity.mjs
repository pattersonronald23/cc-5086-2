// 入口 parity 验证：同一份带坡度的制动标线驾驶输入，分别从
//   A. 图形入口（stub DOM 启动 src/game.js，真实 rAF/按键主循环）
//   B. 独立调用端（进程内 physics.simulate + 新刹车接口）
//   C. 独立 CLI 进程（tools/brake-report.mjs --inputs --json，全新模块载入）
// 执行刹车平衡，逐拍比较中间值；并覆盖 CLI 重复调用与回放序列化/重新载入。
//
// 直接运行：node tools/entry-parity.mjs
// 测试复用：import { runEntryParity } from '../tools/entry-parity.mjs'

import { execFileSync } from 'node:child_process';
import { writeFile, mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

import { installDomStubs } from './headless-dom.mjs';
import { simulate } from '../src/physics.js';
import { SCENARIOS } from '../src/scenarios.js';
import { ReplayPlayer, serializeReplay, deserializeReplay } from '../src/replay.js';

const cliPath = fileURLToPath(new URL('./brake-report.mjs', import.meta.url));

function approx(a, b, tol) {
  return Number.isFinite(a) && Number.isFinite(b) && Math.abs(a - b) <= tol;
}

// 逐拍核心中间值签名（用于 A/B 同进程严格比较）。
function frameSignature(f) {
  const b = f.brake;
  return [
    f.t, f.x, f.v, f.theta, f.pedal, f.bias,
    f.loads.front, f.loads.rear,
    f.forces.front, f.forces.rear,
    f.torques.front, f.torques.rear,
    f.decel, f.accel,
    f.locked.front ? 1 : 0, f.locked.rear ? 1 : 0,
    b?.intent.requestedForce ?? null,
    b?.intent.requestedTorque ?? null,
    b?.torqueRequest.front ?? null, b?.torqueRequest.rear ?? null,
    b?.axles.front.deliveredForce ?? null, b?.axles.rear.deliveredForce ?? null,
    b?.axles.front.unmetForce ?? null, b?.axles.rear.unmetForce ?? null,
    b?.totals.unmetForce ?? null,
  ];
}

export async function runEntryParity({ verbose = true } = {}) {
  const checks = [];
  const record = (name, ok, detail = '') => {
    checks.push({ name, ok, detail });
    if (verbose) console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}${detail ? ` —— ${detail}` : ''}`);
  };

  // ---------- A. 图形入口：启动 game.js 并按确定帧序驾驶 ----------
  const dom = installDomStubs();
  const game = await import('../src/game.js');
  const session = game.bench.session;
  if (!session) throw new Error('game.js 未导出 bench.session 钩子');

  // 前 150 帧（≈300 拍）滑行到制动标线附近；随后按住 Space 100% 重刹。
  dom.stepFrames(150);
  dom.key('Space', true);
  dom.stepFrames(520);
  dom.key('Space', false);
  dom.stepFrames(60);

  const uiRun = session.run;
  const inputs = session.recorder.inputs.map((d) => ({ pedal: d.pedal, bias: d.bias }));
  record(
    '图形入口跑完带坡度制动标线局面',
    uiRun.finished && uiRun.events.some((e) => e.type === 'lock'),
    `stopX=${uiRun.x.toFixed(1)}m locks=${uiRun.events.filter((e) => e.type === 'lock').length} inputs=${inputs.length}`,
  );

  const lockTexts = dom.textsMatching(/(前锁|后锁) \d+m/);
  record('画面旗标文本可查到前后轴锁死位置', lockTexts.some((t) => /前锁/.test(t)) && lockTexts.some((t) => /后锁/.test(t)),
    [...new Set(lockTexts)].join(' / '));
  const allocTexts = dom.textsMatching(/分配 前/);
  record('画面侧栏显示新接口轮端分配/反馈中间值', allocTexts.length > 0, allocTexts[allocTexts.length - 1] ?? '');

  // 图形入口的回放（录制输入重新求值）
  session.enterReplay(false);
  const uiPlayer = session.player;
  record('图形入口可进入重播并逐拍持有新接口轨迹', !!uiPlayer && uiPlayer.frames.every((f) => f.brake?.schema),
    `replayFrames=${uiPlayer?.length}`);

  // ---------- B. 独立调用端：同一份输入在进程内走同一接口 ----------
  const scenario = session.scenario;
  const api = simulate(scenario, inputs);
  record('独立调用端停车点与图形入口一致', Math.abs(api.run.x - uiRun.x) < 1e-9,
    `api=${api.run.x.toFixed(6)} ui=${uiRun.x.toFixed(6)}`);

  let maxSigDiff = 0;
  const n = Math.min(uiPlayer.frames.length, api.frames.length);
  for (let i = 0; i < n; i++) {
    const a = frameSignature(uiPlayer.frames[i]);
    const b = frameSignature(api.frames[i]);
    for (let k = 0; k < a.length; k++) {
      if (a[k] === null || b[k] === null) { if (a[k] !== b[k]) maxSigDiff = Infinity; continue; }
      maxSigDiff = Math.max(maxSigDiff, Math.abs(a[k] - b[k]));
    }
  }
  record('图形重播 vs 独立调用：逐拍中间值一致', n === api.frames.length && maxSigDiff < 1e-9,
    `frames=${n} maxAbsDiff=${maxSigDiff.toExponential(2)}`);

  // 重复调用：同一输入再跑一次，结果必须完全确定
  const api2 = simulate(scenario, inputs);
  let repeatDiff = 0;
  for (let i = 0; i < api2.frames.length; i++) {
    repeatDiff = Math.max(repeatDiff, Math.abs(api2.frames[i].x - api.frames[i].x),
      Math.abs(api2.frames[i].brake.totals.deliveredForce - api.frames[i].brake.totals.deliveredForce));
  }
  record('独立调用重复执行结果确定（重复调用覆盖）', api2.frames.length === api.frames.length && repeatDiff < 1e-12,
    `maxDiff=${repeatDiff.toExponential(2)}`);

  // ---------- C. 独立 CLI 进程：写输入文件 → 两次调用（重复 + 全新载入） ----------
  const dir = await mkdtemp(join(tmpdir(), 'brake-parity-'));
  const inputPath = join(dir, 'inputs.json');
  await writeFile(inputPath, JSON.stringify(inputs));

  const runCli = () => execFileSync(process.execPath, [cliPath, '--inputs', inputPath, '--json'], {
    encoding: 'utf8', maxBuffer: 64 * 1024 * 1024,
  });
  const cliOut1 = runCli();
  const cliOut2 = runCli();
  record('CLI 重复调用输出逐字节一致', cliOut1 === cliOut2, `bytes=${cliOut1.length}`);

  const cliReport = JSON.parse(cliOut1);
  record('CLI 契约自检（力合成 + 反馈账本）',
    cliReport.invariants.decelFromWheelForces && cliReport.invariants.feedbackAccountClosed,
    JSON.stringify(cliReport.invariants));
  record('CLI 停车点/锁死事件与进程内一致',
    approx(cliReport.result.stopX, api.run.x, 1e-2)
    && cliReport.locks.length === api.run.events.filter((e) => e.type === 'lock').length,
    `cliStop=${cliReport.result.stopX} apiStop=${api.run.x.toFixed(3)} cliLocks=${cliReport.locks.length}`);

  // CLI 序列化中间值（3 位小数）与进程内帧比较
  let cliMaxDiff = 0;
  const cn = Math.min(cliReport.frames.length, api.frames.length);
  for (let i = 0; i < cn; i++) {
    const c = cliReport.frames[i];
    const a = api.frames[i];
    cliMaxDiff = Math.max(cliMaxDiff, Math.abs(c.x - a.x), Math.abs(c.decel - a.decel),
      Math.abs(c.loads.front - a.loads.front), Math.abs(c.loads.rear - a.loads.rear),
      Math.abs(c.brake.axles.front.deliveredForce - a.brake.axles.front.deliveredForce),
      Math.abs(c.brake.axles.rear.deliveredForce - a.brake.axles.rear.deliveredForce),
      Math.abs(c.brake.totals.unmetForce - a.brake.totals.unmetForce));
    if (c.locked.front !== a.locked.front || c.locked.rear !== a.locked.rear) cliMaxDiff = Infinity;
  }
  record('CLI 中间值 vs 新接口进程内值（含单位换算/反馈量）', cliMaxDiff < 2e-2 && cn === api.frames.length,
    `frames=${cn} maxAbsDiff=${cliMaxDiff.toExponential(2)}`);

  // ---------- 重新载入：回放序列化 → 反序列化（按场景 id 重建）→ 再播放 ----------
  const json = serializeReplay(session.replayData);
  const scenarioById = Object.fromEntries(SCENARIOS.map((f) => { const s = f(); return [s.id, s]; }));
  const restored = deserializeReplay(json, scenarioById);
  const restoredPlayer = new ReplayPlayer(restored);
  record('回放序列化后重新载入可逐步播放且锁死索引一致',
    !!restored && restoredPlayer.length === uiPlayer.length
    && JSON.stringify(restoredPlayer.lockFrameIndices) === JSON.stringify(uiPlayer.lockFrameIndices)
    && Math.abs(restoredPlayer.run.x - uiPlayer.run.x) < 1e-9,
    `restoredFrames=${restoredPlayer?.length} lockIdx=${JSON.stringify(restoredPlayer?.lockFrameIndices)}`);

  // ---------- D. 图形界面的后轮半径试验操作（[/] 键 + 画布按钮 + 侧栏读数） ----------
  const r0 = session.rearRadius;
  dom.key('BracketRight', true);
  dom.key('BracketRight', true);
  dom.stepFrames(2);
  const rAfterKeys = session.rearRadius;
  dom.key('BracketLeft', true);
  dom.stepFrames(2);
  const rAfterLeft = session.rearRadius;
  record('图形入口 [/] 按键调整后轮半径（踏板输入与总力矩命令不变）',
    Math.abs(r0 - 0.34) < 1e-9
    && Math.abs(rAfterKeys - 0.36) < 1e-9
    && Math.abs(rAfterLeft - 0.35) < 1e-9,
    `r=${r0.toFixed(3)} → 两次[ → ${rAfterKeys.toFixed(3)} → 一次] ${rAfterLeft.toFixed(3)}`);

  // 点击画布上的「后轮半径+」按钮（layoutButtons 实际排布：第二行 rplus@(656,540)）。
  const mouseDown = dom.listeners.canvas.mousedown?.[0];
  if (mouseDown) {
    mouseDown({ clientX: 656 + 24, clientY: 540 + 16, preventDefault: () => {} });
    dom.stepFrames(2);
  }
  const rAfterButton = session.rearRadius;
  record('画布「后轮半径+」按钮可驱动同一 Session 调整半径',
    typeof mouseDown === 'function' && Math.abs(rAfterButton - 0.36) < 1e-9,
    `button handler=${typeof mouseDown} r=${rAfterButton.toFixed(3)}`);

  const radiusSidebar = [...new Set(dom.textsMatching(/后轮 r=[\d.]+ m/))];
  record('画面侧栏/底栏同步显示更换后的后轮半径',
    radiusSidebar.some((t) => /后轮 r=0\.36 m/.test(t)),
    radiusSidebar.slice(-2).join(' / '));

  // 用调整后的半径重开一局图形驾驶：新 run 的每拍轨迹必须按 0.36m 实际半径裁决。
  session.resetRun();
  dom.key('Space', true);
  dom.stepFrames(12);
  dom.key('Space', false);
  const liveFrame = session.frame;
  record('半径调整后新图形对局的每帧轨迹按该轮半径做 F=T/r 换算',
    liveFrame?.brake?.schema === 'brake-balance/v1'
    && Math.abs(liveFrame.brake.axles.rear.radius - 0.36) < 1e-9
    && Math.abs(liveFrame.brake.intent.requestedTorque
      - liveFrame.brake.intent.requestedForce * liveFrame.brake.intent.calibRadius) < 1e-6,
    `rear.r=${liveFrame?.brake?.axles?.rear?.radius} calib=${liveFrame?.brake?.intent?.calibRadius}`);

  await rm(dir, { recursive: true, force: true });

  const ok = checks.every((c) => c.ok);
  if (verbose) console.log(`\nentry-parity ${ok ? '全部通过' : '存在失败'}：${checks.filter((c) => c.ok).length}/${checks.length}`);
  return { ok, checks, uiStopX: uiRun.x, apiStopX: api.run.x, lockTexts: [...new Set(lockTexts)] };
}

const isMain = process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href;
if (isMain) {
  runEntryParity().then((r) => process.exit(r.ok ? 0 : 1)).catch((err) => {
    console.error(err);
    process.exit(1);
  });
}
