import {
  SIM_DT, G, createRun, stepRun, idealFrontBias, maxRequestDecel,
  slopeAngleAt, trackHeightAt, WHEELS,
} from './physics.js';
import {
  SCENARIOS, biasPresets, evaluateRun, comparePresets, goalProgress, projectedStopX,
} from './scenarios.js';
import { Recorder, ReplayPlayer, serializeReplay, deserializeReplay } from './replay.js';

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
let bias = presets.shortest.front;
let pedalLevel = 0;
let spaceHeld = false;

let run;
let recorder;
let evaluation = null;
let replayData = null;
let player = null;
let mode = 'drive'; // 'drive' | 'replay'
let replayPlaying = false;
let compareResult = null;
let logs = [];

const storageKey = (id) => `brake-balance:replay:${id}`;

function log(msg) {
  logs.push(msg);
  if (logs.length > 40) logs.shift();
}

function resetRun() {
  run = createRun(scenario);
  recorder = new Recorder(scenario);
  evaluation = null;
  compareResult = null;
  player = null;
  mode = 'drive';
  replayPlaying = false;
  log(`—— ${scenario.name}：${scenario.goalText}`);
}

function finishRun() {
  evaluation = evaluateRun(run);
  replayData = recorder.finish(run);
  try { localStorage.setItem(storageKey(scenario.id), serializeReplay(replayData)); } catch { /* 无存储环境 */ }
  log(`停车点 x=${run.x.toFixed(1)} m｜${evaluation.verdict}｜得分 ${evaluation.score}`);
  for (const line of evaluation.lines) log(line);
}

function loadSavedReplay() {
  try {
    const raw = localStorage.getItem(storageKey(scenario.id));
    if (!raw) return null;
    return deserializeReplay(raw, SCENARIO_BY_ID);
  } catch {
    return null;
  }
}

function enterReplay(autoplay) {
  const data = replayData ?? loadSavedReplay();
  if (!data) { log('暂无回放：先完成一次制动，关键操作会自动存作回放。'); return; }
  replayData = data;
  player = new ReplayPlayer(data);
  mode = 'replay';
  replayPlaying = autoplay;
  log(`进入重播（${player.length} 拍）：. 步进，L 跳到下一锁死，R 重试。`);
}

function toggleReplay() {
  if (mode === 'replay') { replayPlaying = !replayPlaying; return; }
  enterReplay(true);
}

function stepReplay() {
  if (mode !== 'replay') { enterReplay(false); return; }
  replayPlaying = false;
  player.step(1);
}

function jumpNextLock() {
  if (mode !== 'replay') { enterReplay(false); return; }
  replayPlaying = false;
  player.nextLock();
}

function applyPreset(key) {
  bias = presets[key].front;
  log(`偏置 → ${presets[key].name}：前 ${(bias * 100).toFixed(1)}%（${presets[key].note}）`);
}

function runCompare() {
  compareResult = comparePresets(scenario, 1);
  const s = compareResult.stable;
  const d = compareResult.shortest;
  const firstLock = (r) => (r.locks[0] ? `${r.locks[0].axle === 'front' ? '前' : '后'}轴先锁@${r.locks[0].x.toFixed(1)}m` : '无抱死');
  log(`对比演示（过标线同踩 100% 重刹）：`);
  log(`  稳定转向 前${(s.preset.front * 100).toFixed(1)}% → 停于 ${s.stopX.toFixed(1)} m（${firstLock(s)}）`);
  log(`  最短距离 前${(d.preset.front * 100).toFixed(1)}% → 停于 ${d.stopX.toFixed(1)} m（${firstLock(d)}）`);
  log(`  结论：最短距离方案少滑 ${compareResult.delta.toFixed(1)} m。`);
}

function nextScenario() {
  scenarioIndex = (scenarioIndex + 1) % SCENARIOS.length;
  scenario = SCENARIOS[scenarioIndex]();
  presets = biasPresets(scenario.vehicle);
  bias = presets.shortest.front;
  pedalLevel = 0;
  replayData = null;
  resetRun();
}

function currentInput() {
  return { pedal: spaceHeld ? 1 : pedalLevel, bias };
}

// ---------- 输入 ----------

window.addEventListener('keydown', (e) => {
  if (e.repeat) return;
  switch (e.code) {
    case 'Space': spaceHeld = true; e.preventDefault(); break;
    case 'ArrowLeft': bias = Math.max(0, bias - 0.01); e.preventDefault(); break;
    case 'ArrowRight': bias = Math.min(1, bias + 0.01); e.preventDefault(); break;
    case 'ArrowUp': pedalLevel = Math.min(1, pedalLevel + 0.05); e.preventDefault(); break;
    case 'ArrowDown': pedalLevel = Math.max(0, pedalLevel - 0.05); e.preventDefault(); break;
    case 'Digit1': applyPreset('stable'); break;
    case 'Digit2': applyPreset('shortest'); break;
    case 'KeyR': resetRun(); break;
    case 'KeyP': toggleReplay(); break;
    case 'Period': stepReplay(); break;
    case 'KeyL': jumpNextLock(); break;
    case 'KeyC': runCompare(); break;
    case 'KeyN': nextScenario(); break;
    default: break;
  }
});
window.addEventListener('keyup', (e) => {
  if (e.code === 'Space') spaceHeld = false;
});

const buttons = [
  { id: 'stable', label: '稳定转向[1]', action: () => applyPreset('stable') },
  { id: 'shortest', label: '最短距离[2]', action: () => applyPreset('shortest') },
  { id: 'brake', label: '重刹', action: () => { pedalLevel = 1; } },
  { id: 'release', label: '松开踏板', action: () => { pedalLevel = 0; } },
  { id: 'retry', label: '重试[R]', action: () => resetRun() },
  { id: 'replay', label: '重播[P]', action: () => toggleReplay() },
  { id: 'step', label: '步进[.]', action: () => stepReplay() },
  { id: 'nextlock', label: '下一锁死[L]', action: () => jumpNextLock() },
  { id: 'compare', label: '对比演示[C]', action: () => runCompare() },
  { id: 'scenario', label: '切换场景[N]', action: () => nextScenario() },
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

const slider = { x: 950, y: 252, w: 270, h: 14 };
let draggingSlider = false;

function canvasPos(e) {
  const r = canvas.getBoundingClientRect();
  return { x: (e.clientX - r.left) * (W / r.width), y: (e.clientY - r.top) * (H / r.height) };
}

canvas.addEventListener('mousedown', (e) => {
  const p = canvasPos(e);
  if (p.x >= slider.x && p.x <= slider.x + slider.w && Math.abs(p.y - (slider.y + slider.h / 2)) < 16) {
    draggingSlider = true;
    bias = Math.min(1, Math.max(0, (p.x - slider.x) / slider.w));
    return;
  }
  for (const b of buttons) {
    if (p.x >= b.x && p.x <= b.x + b.w && p.y >= b.y && p.y <= b.y + b.h) { b.action(); return; }
  }
});
window.addEventListener('mousemove', (e) => {
  if (!draggingSlider) return;
  const p = canvasPos(e);
  bias = Math.min(1, Math.max(0, (p.x - slider.x) / slider.w));
});
window.addEventListener('mouseup', () => { draggingSlider = false; });

// ---------- 主循环 ----------

let acc = 0;
let last = performance.now();
function loop(now) {
  const dtReal = Math.min(0.1, (now - last) / 1000);
  last = now;
  acc += dtReal;
  while (acc >= SIM_DT) {
    acc -= SIM_DT;
    if (mode === 'drive') {
      if (!run.finished) {
        const inp = currentInput();
        recorder.push(inp);
        stepRun(run, inp, SIM_DT);
        if (run.finished) finishRun();
      }
    } else if (mode === 'replay' && replayPlaying && player) {
      if (player.i < player.length - 1) player.step(1);
      else replayPlaying = false;
    }
  }
  render();
  requestAnimationFrame(loop);
}

// ---------- 渲染 ----------

function viewFrame() {
  return mode === 'replay' && player ? player.frame : run.frame;
}

function viewEvents() {
  return mode === 'replay' && player ? player.run.events : run.events;
}

function render() {
  ctx.fillStyle = C.bg;
  ctx.fillRect(0, 0, W, H);
  const frame = viewFrame();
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
  if (evaluation) {
    progress = evaluation.progress;
    label = `得分 ${evaluation.score}`;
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
  for (const e of viewEvents()) {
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
  if (mode === 'drive' && !evaluation && frame) {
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
  if (compareResult) {
    for (const [key, color, name] of [['stable', C.warn, '稳定'], ['shortest', C.good, '最短']]) {
      const x = compareResult[key].stopX;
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

  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(theta);
  const lr = V.wheelbase - V.cgToFront;
  const r = 0.34 * scale;

  // 车身
  ctx.fillStyle = '#3d6d9e';
  ctx.fillRect(-(lr + 0.7) * scale, -r - 1.15 * scale, (V.wheelbase + 1.4) * scale, 1.0 * scale);
  ctx.fillStyle = '#4d84bd';
  ctx.fillRect(-(lr + 0.2) * scale, -r - 1.75 * scale, (V.wheelbase - 0.4) * scale, 0.7 * scale);

  // 车轮：抱死轮单独着色
  for (const [ax, offset] of [['front', V.cgToFront], ['rear', -lr]]) {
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
  const modeText = mode === 'replay' && player
    ? `重播 ${player.i + 1}/${player.length}${replayPlaying ? ' ▶' : ' ⏸'}`
    : evaluation ? '已结束（P 重播 / R 重试）' : '驾驶中';
  ctx.fillText(`模式：${modeText}`, X, 106);

  const v = frame ? frame.v : scenario.start.v;
  const decel = frame ? frame.decel : 0;
  const reqDecel = (frame ? frame.pedal : 0) * maxRequestDecel(scenario.vehicle);
  const theta = frame ? frame.theta : 0;
  ctx.fillStyle = C.text;
  ctx.fillText(`车速 ${(v * 3.6).toFixed(0)} km/h`, X, 128);
  ctx.fillText(`减速度 ${decel.toFixed(2)} m/s²（请求 ${reqDecel.toFixed(2)}）`, X, 148);
  ctx.fillText(`坡度 ${(Math.tan(theta) * 100).toFixed(1)}%`, X, 168);

  // 踏板输入（保留显示，重播时显示录制值）
  const pedal = frame ? frame.pedal : 0;
  ctx.fillStyle = C.dim;
  ctx.fillText(`踏板 ${(pedal * 100).toFixed(0)}%`, X, 196);
  bar(X, 202, 280, 14, pedal, C.accent);

  // 前后偏置滑条
  const b = frame ? frame.bias : bias;
  ctx.fillStyle = C.dim;
  ctx.fillText(`前后偏置 前 ${(b * 100).toFixed(1)}% / 后 ${((1 - b) * 100).toFixed(1)}%`, X, 240);
  bar(slider.x, slider.y, slider.w, slider.h, b, C.warn);
  ctx.fillStyle = C.text;
  ctx.beginPath();
  ctx.arc(slider.x + b * slider.w, slider.y + slider.h / 2, 8, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = C.dim;
  ctx.font = '11px monospace';
  ctx.fillText(`[1]${presets.stable.name} ${(presets.stable.front * 100).toFixed(1)}%  [2]${presets.shortest.name} ${(presets.shortest.front * 100).toFixed(1)}%`, X, 288);

  // 法向载荷（依载荷转移分配纵向抓地）
  const loads = frame ? frame.loads : { front: 0, rear: 0 };
  const wn = scenario.vehicle.mass * G;
  ctx.font = '13px monospace';
  ctx.fillStyle = C.dim;
  ctx.fillText(`前轴载荷 ${(loads.front / 1000).toFixed(1)} kN`, X, 316);
  bar(X, 322, 280, 12, loads.front / wn, C.good);
  ctx.fillText(`后轴载荷 ${(loads.rear / 1000).toFixed(1)} kN`, X, 348);
  bar(X, 354, 280, 12, loads.rear / wn, C.good);

  // 四轮状态：抱死轮单独着色
  const locked = frame ? frame.locked : { front: false, rear: false };
  ctx.fillStyle = C.dim;
  ctx.fillText('轮状态', X, 388);
  WHEELS.forEach((wh, i) => {
    const ax = wh[0] === 'F' ? 'front' : 'rear';
    ctx.beginPath();
    ctx.arc(X + 70 + i * 34, 384, 10, 0, Math.PI * 2);
    ctx.fillStyle = locked[ax] ? C.bad : '#2f8f5b';
    ctx.fill();
    ctx.fillStyle = '#0c0f13';
    ctx.font = 'bold 9px monospace';
    ctx.fillText(wh, X + 70 + i * 34 - 6, 387);
  });
  ctx.font = '13px monospace';

  // 锁死事件（重播中把首次抱死轮轴对回当拍法向载荷）
  ctx.fillStyle = C.dim;
  ctx.fillText('锁死事件', X, 416);
  const locks = viewEvents().filter((e) => e.type === 'lock');
  ctx.font = '11px monospace';
  locks.slice(-3).forEach((e, i) => {
    ctx.fillStyle = e.axle === 'front' ? C.bad : C.warn;
    ctx.fillText(
      `${e.axle === 'front' ? '前轴' : '后轴'}@${e.x.toFixed(1)}m 前${(e.loads.front / 1000).toFixed(1)}/后${(e.loads.rear / 1000).toFixed(1)}kN`,
      X, 434 + i * 16
    );
  });
  if (mode === 'replay' && player) {
    const info = player.firstLockInfo();
    if (info && info.loads) {
      ctx.fillStyle = C.accent;
      ctx.fillText(`首锁回查：${info.event.axle === 'front' ? '前轴' : '后轴'} 当拍 前${(info.loads.front / 1000).toFixed(1)}/后${(info.loads.rear / 1000).toFixed(1)}kN`, X, 434 + 3 * 16);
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
  ctx.fillText('←/→ 调偏置 · ↑/↓ 调踏板 · Space 重刹 · R 重试 · P 重播 · . 步进 · L 下一锁死 · C 对比 · N 场景', 16, 600);
  ctx.fillText(`当前：踏板 ${(spaceHeld ? 1 : pedalLevel) * 100 | 0}%｜偏置 前 ${(bias * 100).toFixed(1)}%｜${scenario.name}`, 16, 620);

  if (evaluation) {
    ctx.fillStyle = C.good;
    ctx.font = 'bold 14px monospace';
    ctx.fillText(`得分 ${evaluation.score}｜${evaluation.verdict}`, 16, 646);
  }

  // 事件日志
  ctx.font = '11px monospace';
  const shown = logs.slice(-9);
  shown.forEach((line, i) => {
    ctx.fillStyle = i === shown.length - 1 ? C.text : C.dim;
    ctx.fillText(line, 16, 672 + i * 15);
  });
}

resetRun();
requestAnimationFrame(loop);
