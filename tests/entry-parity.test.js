import test from 'node:test';
import assert from 'node:assert/strict';
import { runEntryParity } from '../tools/entry-parity.mjs';

// 把图形入口（stub DOM + 真实主循环）、进程内独立调用、CLI 子进程、
// 重复调用与回放重载的 12 项 parity 检查纳入 npm test 契约。

test('双入口 parity：图形流程 vs 独立调用 vs CLI，含重复调用与回放重载', async () => {
  const result = await runEntryParity({ verbose: false });
  const failed = result.checks.filter((c) => !c.ok);
  assert.equal(failed.length, 0, `parity 失败项：${failed.map((c) => `${c.name}(${c.detail})`).join('；')}`);
  assert.ok(result.ok);
  assert.ok(result.uiStopX > 100, `图形入口停车点应在标线之后（实际 ${result.uiStopX}）`);
  assert.ok(result.lockTexts.some((t) => /前锁/.test(t)), '画面记录前轴锁死位置文本');
  assert.ok(result.lockTexts.some((t) => /后锁/.test(t)), '画面记录后轴锁死位置文本');
});
