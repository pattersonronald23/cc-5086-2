#!/usr/bin/env node
// 一键验收闸门：
//   1. npm test                 全部 node:test 契约（含新刹车接口测试与双入口 parity 测试）
//   2. node tools/smoke.mjs    图形入口无头冒烟（真实主循环/按键/渲染桩，保存回放）
//   3. node tools/entry-parity.mjs  图形入口 vs 进程内独立调用 vs CLI 子进程逐拍 parity
//   4. node tools/analyze.mjs all    后轮半径对照 / 固定进弯初速首锁复算 / 重载边界
//   5. brake-report             带坡度制动标线报告（契约自检）
//   6. brake-report heavy      重载车下坡边界样例（0.72 踏板，理想偏置）
// 任一步失败即退出非零。直接运行：node tools/verify.mjs（或 npm run verify）

import { spawnSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';

const root = join(dirname(fileURLToPath(import.meta.url)), '..');
const node = process.execPath;

const stages = [
  { name: '单元/契约测试 npm test', cmd: 'npm', args: ['test'] },
  { name: '图形入口无头冒烟 smoke', cmd: node, args: ['tools/smoke.mjs'] },
  { name: '双入口 parity（图形/API/CLI + 重载）', cmd: node, args: ['tools/entry-parity.mjs'] },
  { name: '半径实验与进弯首锁复算 analyze all', cmd: node, args: ['tools/analyze.mjs', 'all'] },
  { name: '带坡度制动标线报告（含契约自检）', cmd: node, args: ['tools/brake-report.mjs'] },
  { name: '重载车下坡边界样例报告', cmd: node, args: ['tools/brake-report.mjs', '--scenario', 'heavy-downhill', '--pedal', '0.72', '--bias', 'ideal'] },
];

let failed = null;
for (let i = 0; i < stages.length; i++) {
  const s = stages[i];
  console.log(`\n════════════════════════════════════════════════════════════`);
  console.log(`[${i + 1}/${stages.length}] ${s.name}`);
  console.log(`════════════════════════════════════════════════════════════`);
  const r = spawnSync(s.cmd, s.args, { cwd: root, stdio: 'inherit', env: process.env });
  if (r.error) {
    failed = { stage: s.name, error: r.error.message };
    break;
  }
  if (r.status !== 0) {
    failed = { stage: s.name, status: r.status ?? r.signal };
    break;
  }
}

console.log(`\n────────────────────────────────────────────────────────────`);
if (failed) {
  console.error(`VERIFY 失败：${failed.stage}${failed.status !== undefined ? `（退出码 ${failed.status}）` : `（${failed.error}）`}`);
  process.exit(1);
}
console.log(`VERIFY 全部通过：${stages.length}/${stages.length} 个阶段绿。`);
