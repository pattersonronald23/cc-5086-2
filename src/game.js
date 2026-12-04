import {
  SIM_DT, G, maxRequestDecel,
  slopeAngleAt, trackHeightAt, WHEELS, wheelRadiiOf,
} from './physics.js';
import {
  SCENARIOS, biasPresets, goalProgress, projectedStopX,
} from './scenarios.js';
import { BenchSession } from './bench.js';

const canvas = document.getElementById('game');
const ctx = canvas.getContext('2d');
const W = canvas.width;
const H = canvas.height;

const C = {
  bg: '#0f141a', panel: '#171d26', edge: '#2a3340',
  text: '#cfd8e3', dim: '#7d8896', accent: '#4fc3f7',
  good: '#7bd88f', warn: '#ffb454', bad: '#ff5b45',
  ground: '#3a4350', asphalt: '#232a33',
};

const SCENARIO_BY_ID = Object.fromEntries(SCENARIOS.map((f) => {
  const s = f();
  return [s.id, s];
}));

let scenarioIndex = 0;
let scenario = SCENARIOS[scenarioIndex]();
let presets = biasPresets(scenario.vehicle);

// 图形入口的会话；无头 parity 脚本通过 bench.session 读取同一份执行轨迹。
export const bench = { session: null };
const session = new BenchSession(scenario, { scenarioById: SCENARIO_BY_ID });
bench.session = session;
session.bias = presets.shortest.front;

function applyPreset(key) {
  session.bias = presets[key].front;
  session.log(`偏置 → ${presets[key].name}：前 ${(session.bias * 100).toFixed(1)}%（${presets[key].note}）`);
}

function nextScenario() {
  scenarioIndex = (scenarioIndex + 1) % SCENARIOS.length;
  scenario = SCENARIOS[scenarioIndex]();
  presets = biasPresets(scenario.vehicle);
  session.setScenario(scenario);
  session.bias = presets.shortest.front;
}

// ---------- 输入 ----------

window.addEventListener('keydown', (e) => {
  if (e.repeat) return;
  switch (e.code) {
    case 'Space': session.spaceHeld = true; e.preventDefault(); break;
    case 'ArrowLeft': session.bias = Math.max(0, session.bias - 0.01); e.preventDefault(); break;
    case 'ArrowRight': session.bias = Math.min(1, session.bias + 0.01); e.preventDefault(); break;
    case 'ArrowUp': session.pedalLevel = Math.min(1, session.pedalLevel + 0.05); e.preventDefault(); break;
    case 'ArrowDown': session.pedalLevel = Math.max(0, session.pedalLevel - 0.05); e.preventDefault(); break;
    case 'BracketLeft': session.adjustRearRadius(-0.01); e.preventDefault(); break;
    case 'BracketRight': session.adjustRearRadius(0.01); e.preventDefault(); break;
    case 'Digit1': applyPreset('stable'); break;
    case 'Digit2': applyPreset('shortest'); break;
    case 'KeyR': session.resetRun(); break;
    case 'KeyP': session.toggleReplay(); break;
    case 'Period': session.stepReplay(); break;
    case 'KeyL': session.jumpNextLock(); break;
    case 'KeyC': session.runCompare(); break;
    case 'KeyN': nextScenario(); break;
    default: break;
  }
});
window.addEventListener('keyup', (e) => {
  if (e.code === 'Space') session.spaceHeld = false;
});

const buttons = [
  { id: 'stable', label: '稳定转向[1]', action: () => applyPreset('stable') },
  { id: 'shortest', label: '最短距离[2]', action: () => applyPreset('shortest') },
  { id: 'brake', label: '重刹', action: () => { session.pedalLevel = 1; } },
  { id: 'release', label: '松开踏板', action: () => { session.pedalLevel = 0; } },
  { id: 'retry', label: '重试[R]', action: () => session.resetRun() },
  { id: 'replay', label: '重播[P]', action: () => session.toggleReplay() },
  { id: 'step', label: '步进[.]', action: () => session.stepReplay() },
  { id: 'nextlock', label: '下一锁死[L]', action: () => session.jumpNextLock() },
  { id: 'compare', label: '对比演示[C]', action: () => session.runCompare() },
  { id: 'scenario', label: '切换场景[N]', action: () => nextScenario() },
  { id: 'rminus', label: '后轮半径-', action: () => session.adjustRearRadius(-0.01) },
  { id: 'rplus', label: '后轮半径+', action: () => session.adjustRearRadius(0.01) },
];

function layoutButtons() {
  let x = 16;
  let y = 500;
  for (const b of buttons) {
    b.w = 118; b.h = 32; b.x = x; b.y = y;
    x += b.w + 10;
    if (x + b.w > 900) { x = 16; y += b.h + 8; }
  }
}
layoutButtons();

const slider = { x: 950, y: 240, w: 270, h: 14 };
let draggingSlider = false;

function canvasPos(e) {
  const r = canvas.getBoundingClientRect();
  return { x: (e.clientX - r.left) * (W / r.width), y: (e.clientY - r.top) * (H / r.height) };
}

canvas.addEventListener('mousedown', (e) => {
  const p = canvasPos(e);
  if (p.x >= slider.x && p.x <= slider.x + slider.w && Math.abs(p.y - (slider.y + slider.h / 2)) < 16) {
    draggingSlider = true;
    session.bias = Math.min(1, Math.max(0, (p.x - slider.x) / slider.w));
    return;
  }
  for (const b of buttons) {
    if (p.x >= b.x && p.x <= b.x + b.w && p.y >= b.y && p.y <= b.y + b.h) { b.action(); return; }
  }
});
window.addEventListener('mousemove', (e) => {
  if (!draggingSlider) return;
  const p = canvasPos(e);
  session.bias = Math.min(1, Math.max(0, (p.x - slider.x) / slider.w));
});
window.addEventListener('mouseup', () => { draggingSlider = false; });

// ---------- 主循环（与计时赛共用 BenchSession.tick → stepRun → evaluateBrakeStep） ----------

let acc = 0;
let last = performance.now();
function loop(now) {
  const dtReal = Math.min(0.1, (now - last) / 1000);
  last = now;
  acc += dtReal;
  while (acc >= SIM_DT) {
    acc -= SIM_DT;
    session.tick(SIM_DT);
  }
  render();
  requestAnimationFrame(loop);
}

// ---------- 渲染 ----------

function render() {
  ctx.fillStyle = C.bg;
  ctx.fillRect(0, 0, W, H);
  const frame = session.frame;
  drawHeader(frame);
  drawTrack(frame);
  drawSidebar(frame);
  drawBottom();
}

function drawHeader(frame) {
  ctx.fillStyle = C.text;
  ctx.font = 'bold 20px monospace';
  ctx.fillText(`刹车平衡 · 赛道试车台 —— ${scenario.name}`, 16, 30);
  ctx.font = '13px monospace';
  ctx.fillStyle = C.dim;
  ctx.fillText(`${scenario.subtitle}｜${scenario.goalText}`, 16, 52);
  ctx.fillStyle = C.accent;
  ctx.fillText(`预期：${scenario.expectation}`, 16, 72);

  // 局内目标进度：由刹车平衡操作改变（预计停止点 / 最终评分）
  let progress = 0;
  let label = '等待制动';
  if (session.evaluation) {
    progress = session.evaluation.progress;
    label = `得分 ${session.evaluation.score}`;
  } else if (frame) {
    const proj = projectedStopX(frame);
    if (Number.isFinite(proj)) {
      progress = goalProgress(scenario, proj);
      label = `预计停于 ${proj.toFixed(1)} m`;
    }
  }
  ctx.fillStyle = C.dim;
  ctx.fillText('目标进度', 950, 30);
  ctx.fillStyle = C.edge;
  ctx.fillRect(950, 38, 270, 12);
  ctx.fillStyle = progress >= 1 ? C.good : C.warn;
  ctx.fillRect(950, 38, 270 * Math.min(1, progress), 12);
  ctx.fillStyle = C.text;
  ctx.fillText(label, 950, 66);
}

function drawTrack(frame) {
  const carX = frame ? frame.x : scenario.start.x;
  const scale = 5;
  const camY = trackHeightAt(scenario.track, carX);
  const sx = (wx) => 150 + (wx - carX) * scale;
  const sy = (wy) => 330 - (wy - camY) * scale;

  ctx.save();
  ctx.beginPath();
  ctx.rect(0, 84, 920, 386);
  ctx.clip();

  // 地面
  ctx.beginPath();
  ctx.moveTo(sx(carX - 40), sy(trackHeightAt(scenario.track, carX - 40)));
  for (let wx = carX - 40; wx <= carX + 200; wx += 1) {
    ctx.lineTo(sx(wx), sy(trackHeightAt(scenario.track, wx)));
  }
  ctx.lineTo(sx(carX + 200), 470);
  ctx.lineTo(sx(carX - 40), 470);
  ctx.closePath();
  ctx.fillStyle = C.asphalt;
  ctx.fill();
  ctx.strokeStyle = C.ground;
  ctx.lineWidth = 2;
  ctx.beginPath();
  for (let wx = carX - 40; wx <= carX + 200; wx += 1) {
    const y = sy(trackHeightAt(scenario.track, wx));
    if (wx === carX - 40) ctx.moveTo(sx(wx), y);
    else ctx.lineTo(sx(wx), y);
  }
  ctx.stroke();

  // 坡度标注
  ctx.font = '12px monospace';
  ctx.fillStyle = C.dim;
  for (const seg of scenario.track.segments) {
    const mid = (seg.x0 + seg.x1) / 2;
    if (sx(mid) < -50 || sx(mid) > 950) continue;
    const label = seg.grade === 0 ? '平路' : `下坡 ${(seg.grade * 100).toFixed(0)}%`;
    ctx.fillText(label, sx(mid) - 20, sy(trackHeightAt(scenario.track, mid)) + 24);
  }

  // 目标区
  const z = scenario.targetZone;
  ctx.fillStyle = 'rgba(123,216,143,0.25)';
  ctx.fillRect(sx(z.x0), 84, sx(z.x1) - sx(z.x0), 386);
  ctx.fillStyle = C.good;
  ctx.fillText('目标区', sx((z.x0 + z.x1) / 2) - 18, 100);

  // 制动标线（带坡度段上的开场样例标志）
  const mx = scenario.markerX;
  const my = sy(trackHeightAt(scenario.track, mx));
  ctx.strokeStyle = C.warn;
  ctx.setLineDash([6, 4]);
  ctx.beginPath();
  ctx.moveTo(sx(mx), my);
  ctx.lineTo(sx(mx), my - 70);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = C.warn;
  ctx.fillText('制动标线', sx(mx) - 24, my - 78);

  // 前后轴锁死位置旗标：反映画面里的实际变化
  ctx.font = '11px monospace';
  for (const e of session.events) {
    if (e.type !== 'lock') continue;
    const ex = sx(e.x);
    const ey = sy(trackHeightAt(scenario.track, e.x));
    const front = e.axle === 'front';
    ctx.strokeStyle = front ? C.bad : C.warn;
    ctx.beginPath();
    ctx.moveTo(ex, ey);
    ctx.lineTo(ex, ey - 46);
    ctx.stroke();
    ctx.fillStyle = front ? C.bad : C.warn;
    ctx.beginPath();
    ctx.moveTo(ex, ey - 46);
    ctx.lineTo(ex + 16, ey - 40);
    ctx.lineTo(ex, ey - 34);
    ctx.closePath();
    ctx.fill();
    ctx.fillText(`${front ? '前锁' : '后锁'} ${e.x.toFixed(0)}m`, ex - 12, ey - 52);
  }

  // 预计停止点
  if (session.mode === 'drive' && !session.evaluation && frame) {
    const proj = projectedStopX(frame);
    if (Number.isFinite(proj)) {
      ctx.fillStyle = C.accent;
      const px = sx(proj);
      const py = sy(trackHeightAt(scenario.track, proj));
      ctx.beginPath();
      ctx.moveTo(px, py - 56);
      ctx.lineTo(px - 7, py - 68);
      ctx.lineTo(px + 7, py - 68);
      ctx.closePath();
      ctx.fill();
      ctx.fillText(`预计 ${proj.toFixed(0)}m`, px - 26, py - 74);
    }
  }

  // 对比演示停车点
  if (session.compareResult) {
    for (const [key, color, name] of [['stable', C.warn, '稳定'], ['shortest', C.good, '最短']]) {
      const x = session.compareResult[key].stopX;
      ctx.fillStyle = color;
      const py = sy(trackHeightAt(scenario.track, x));
      ctx.fillRect(sx(x) - 1.5, py - 30, 3, 30);
      ctx.fillText(`${name} ${x.toFixed(0)}m`, sx(x) - 22, py - 36);
    }
  }

  drawCar(frame, sx, sy, scale);
  ctx.restore();
}

function drawCar(frame, sx, sy, scale) {
  const x = frame ? frame.x : scenario.start.x;
  const theta = slopeAngleAt(scenario.track, x);
  const V = scenario.vehicle;
  const cx = sx(x);
  const cy = sy(trackHeightAt(scenario.track, x));
  const locked = frame ? frame.locked : { front: false, rear: false };
  const radii = wheelRadiiOf(V);

  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(theta);
  const lr = V.wheelbase - V.cgToFront;
  const rNom = 0.34 * scale;

  // 车身
  ctx.fillStyle = '#3d6d9e';
  ctx.fillRect(-(lr + 0.7) * scale, -rNom - 1.15 * scale, (V.wheelbase + 1.4) * scale, 1.0 * scale);
  ctx.fillStyle = '#4d84bd';
  ctx.fillRect(-(lr + 0.2) * scale, -rNom - 1.75 * scale, (V.wheelbase - 0.4) * scale, 0.7 * scale);

  // 车轮：抱死轮单独着色；轮半径取车辆配置（更换后轮半径后画面同步）
  for (const [ax, offset] of [['front', V.cgToFront], ['rear', -lr]]) {
    const r = radii[ax] * scale;
    ctx.beginPath();
    ctx.arc(offset * scale, -r, r, 0, Math.PI * 2);
    ctx.fillStyle = locked[ax] ? C.bad : '#15181d';
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = locked[ax] ? '#ff9a8a' : '#5a636e';
    ctx.stroke();
    if (locked[ax]) {
      ctx.fillStyle = C.bad;
      ctx.font = 'bold 11px monospace';
      ctx.fillText('锁', offset * scale - 6, -r - 8);
    }
  }
  ctx.restore();
}

function bar(x, y, w, h, frac, color) {
  ctx.fillStyle = C.edge;
  ctx.fillRect(x, y, w, h);
  ctx.fillStyle = color;
  ctx.fillRect(x, y, w * Math.min(1, Math.max(0, frac)), h);
}

function drawSidebar(frame) {
  const X = 940;
  ctx.fillStyle = C.panel;
  ctx.fillRect(930, 84, W - 930, 386);
  ctx.strokeStyle = C.edge;
  ctx.strokeRect(930, 84, W - 930, 386);

  ctx.font = '13px monospace';
  ctx.fillStyle = C.dim;
  const modeText = session.mode === 'replay' && session.player
    ? `重播 ${session.player.i + 1}/${session.player.length}${session.replayPlaying ? ' ▶' : ' ⏸'}`
    : session.evaluation ? '已结束（P 重播 / R 重试）' : '驾驶中';
  ctx.fillText(`模式：${modeText}`, X, 106);

  const v = frame ? frame.v : scenario.start.v;
  const decel = frame ? frame.decel : 0;
  const reqDecel = (frame ? frame.pedal : 0) * maxRequestDecel(scenario.vehicle);
  const theta = frame ? frame.theta : 0;
  ctx.fillStyle = C.text;
  ctx.fillText(`车速 ${(v * 3.6).toFixed(0)} km/h`, X, 128);
  ctx.fillText(`减速度 ${decel.toFixed(2)} m/s²（请求 ${reqDecel.toFixed(2)}）`, X, 148);
  ctx.fillText(`坡度 ${(Math.tan(theta) * 100).toFixed(1)}%｜后轮 r=${session.rearRadius.toFixed(2)} m`, X, 168);

  // 踏板输入（保留显示，重播时显示录制值）
  const pedal = frame ? frame.pedal : 0;
  ctx.fillStyle = C.dim;
  ctx.fillText(`踏板 ${(pedal * 100).toFixed(0)}%`, X, 194);
  bar(X, 200, 280, 12, pedal, C.accent);

  // 前后偏置滑条（偏置 = 前轴力矩份额）
  const b = frame ? frame.bias : session.bias;
  ctx.fillStyle = C.dim;
  ctx.fillText(`前后偏置（前轴力矩份额） 前 ${(b * 100).toFixed(1)}% / 后 ${((1 - b) * 100).toFixed(1)}%`, X, 232);
  bar(slider.x, slider.y, slider.w, slider.h, b, C.warn);
  ctx.fillStyle = C.text;
  ctx.beginPath();
  ctx.arc(slider.x + b * slider.w, slider.y + slider.h / 2, 8, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = C.dim;
  ctx.font = '11px monospace';
  ctx.fillText(`[1]${presets.stable.name} ${(presets.stable.front * 100).toFixed(1)}%  [2]${presets.shortest.name} ${(presets.shortest.front * 100).toFixed(1)}%`, X, 276);

  // 法向载荷（轴荷估计快照，广播给两端轮端限幅）
  const loads = frame ? frame.loads : { front: 0, rear: 0 };
  const wn = scenario.vehicle.mass * G;
  ctx.font = '13px monospace';
  ctx.fillStyle = C.dim;
  ctx.fillText(`前轴载荷 ${(loads.front / 1000).toFixed(1)} kN`, X, 306);
  bar(X, 312, 280, 12, loads.front / wn, C.good);
  ctx.fillText(`后轴载荷 ${(loads.rear / 1000).toFixed(1)} kN`, X, 336);
  bar(X, 342, 280, 12, loads.rear / wn, C.good);

  // 四轮状态：抱死轮单独着色
  const locked = frame ? frame.locked : { front: false, rear: false };
  ctx.fillStyle = C.dim;
  ctx.fillText('轮状态', X, 372);
  WHEELS.forEach((wh, i) => {
    const ax = wh[0] === 'F' ? 'front' : 'rear';
    ctx.beginPath();
    ctx.arc(X + 70 + i * 34, 368, 10, 0, Math.PI * 2);
    ctx.fillStyle = locked[ax] ? C.bad : '#2f8f5b';
    ctx.fill();
    ctx.fillStyle = '#0c0f13';
    ctx.font = 'bold 9px monospace';
    ctx.fillText(wh, X + 70 + i * 34 - 6, 371);
  });
  ctx.font = '13px monospace';

  // 锁死事件（重播中把首次抱死轮轴对回当拍法向载荷）
  ctx.fillStyle = C.dim;
  ctx.fillText('锁死事件', X, 396);
  const locks = session.events.filter((e) => e.type === 'lock');
  ctx.font = '11px monospace';
  locks.slice(-3).forEach((e, i) => {
    ctx.fillStyle = e.axle === 'front' ? C.bad : C.warn;
    ctx.fillText(
      `${e.axle === 'front' ? '前轴' : '后轴'}@${e.x.toFixed(1)}m 前${(e.loads.front / 1000).toFixed(1)}/后${(e.loads.rear / 1000).toFixed(1)}kN`,
      X, 412 + i * 14
    );
  });

  // 新接口的轮端反馈：每轴输出/请求力与退回踏板的未满足量
  ctx.font = '10px monospace';
  if (frame?.brake?.axles) {
    const af = frame.brake.axles.front;
    const ar = frame.brake.axles.rear;
    ctx.fillStyle = C.text;
    ctx.fillText(
      `分配 前 ${(af.deliveredForce / 1000).toFixed(1)}/${(af.forceRequest / 1000).toFixed(1)}kN${af.locked ? '[锁]' : ''}`
      + ` 后 ${(ar.deliveredForce / 1000).toFixed(1)}/${(ar.forceRequest / 1000).toFixed(1)}kN${ar.locked ? '[锁]' : ''}`,
      X, 452,
    );
    if (session.mode === 'replay' && session.player) {
      const info = session.player.firstLockInfo();
      if (info && info.loads) {
        ctx.fillStyle = C.accent;
        ctx.fillText(`首锁回查：${info.event.axle === 'front' ? '前轴' : '后轴'} 前${(info.loads.front / 1000).toFixed(1)}/后${(info.loads.rear / 1000).toFixed(1)}kN`, X, 466);
      }
    } else {
      const unmet = frame.brake.totals.unmetForce;
      ctx.fillStyle = unmet > 50 ? C.warn : C.dim;
      ctx.fillText(`轮端反馈：未满足制动 ${(unmet / 1000).toFixed(2)} kN 已退回分配器/踏板`, X, 466);
    }
  }
  ctx.font = '13px monospace';
}

function drawBottom() {
  ctx.fillStyle = C.panel;
  ctx.fillRect(0, 480, W, H - 480);
  ctx.strokeStyle = C.edge;
  ctx.beginPath();
  ctx.moveTo(0, 480);
  ctx.lineTo(W, 480);
  ctx.stroke();

  for (const b of buttons) {
    ctx.fillStyle = '#222b38';
    ctx.fillRect(b.x, b.y, b.w, b.h);
    ctx.strokeStyle = C.edge;
    ctx.strokeRect(b.x, b.y, b.w, b.h);
    ctx.fillStyle = C.text;
    ctx.font = '12px monospace';
    ctx.fillText(b.label, b.x + 8, b.y + 21);
  }

  ctx.fillStyle = C.dim;
  ctx.font = '12px monospace';
  ctx.fillText('←/→ 调偏置 · ↑/↓ 调踏板 · Space 重刹 · [/] 后轮半径 · R 重试 · P 重播 · . 步进 · L 下一锁死 · C 对比 · N 场景', 16, 600);
  ctx.fillText(`当前：踏板 ${(session.spaceHeld ? 1 : session.pedalLevel) * 100 | 0}%｜偏置 前 ${(session.bias * 100).toFixed(1)}%｜后轮 r=${session.rearRadius.toFixed(2)}m｜${scenario.name}`, 16, 620);

  if (session.evaluation) {
    ctx.fillStyle = C.good;
    ctx.font = 'bold 14px monospace';
    ctx.fillText(`得分 ${session.evaluation.score}｜${session.evaluation.verdict}`, 16, 646);
  }

  // 事件日志
  ctx.font = '11px monospace';
  const shown = session.logs.slice(-9);
  shown.forEach((line, i) => {
    ctx.fillStyle = i === shown.length - 1 ? C.text : C.dim;
    ctx.fillText(line, 16, 672 + i * 15);
  });
}

requestAnimationFrame(loop);
