// 无头冒烟：stub DOM/Canvas，驱动 game.js 主循环与按键，验证 UI 逻辑不抛异常
const noop = () => {};
const ctxStub = new Proxy({}, {
  get: (t, k) => (k in t ? t[k] : noop),
  set: (t, k, v) => { t[k] = v; return true; },
});

const listeners = { window: {}, canvas: {} };
const canvasStub = {
  width: 1240,
  height: 800,
  getContext: () => ctxStub,
  addEventListener: (type, fn) => { (listeners.canvas[type] ??= []).push(fn); },
  getBoundingClientRect: () => ({ left: 0, top: 0, width: 1240, height: 800 }),
};

let rafCallback = null;
const store = new Map();

globalThis.document = { getElementById: () => canvasStub };
globalThis.window = globalThis;
globalThis.addEventListener = (type, fn) => { (listeners.window[type] ??= []).push(fn); };
globalThis.requestAnimationFrame = (fn) => { rafCallback = fn; };
globalThis.localStorage = {
  getItem: (k) => (store.has(k) ? store.get(k) : null),
  setItem: (k, v) => store.set(k, String(v)),
};

const now = { t: 0 };
globalThis.performance = { now: () => now.t };

await import('../src/game.js');

const key = (code, down = true) => {
  for (const fn of listeners.window[down ? 'keydown' : 'keyup'] ?? []) fn({ code, repeat: false, preventDefault: noop });
};
const frames = (n) => {
  for (let i = 0; i < n; i++) {
    now.t += 1000 / 60;
    const cb = rafCallback;
    rafCallback = null;
    cb(now.t);
    if (!rafCallback) throw new Error('主循环未续帧');
  }
};

frames(30); // 启动即进入赛道试车台（驾驶中）
key('ArrowUp'); key('ArrowUp'); key('ArrowUp'); // 踏板 15%
frames(120);
key('Digit1'); // 稳定转向
key('ArrowRight'); // 微调偏置
frames(60);
key('Space'); // 重刹
frames(240);
key('Space', false);
frames(600); // 跑到结束并自动存回放
key('KeyP'); // 重播
frames(120);
key('Period'); // 步进
key('KeyL'); // 跳到锁死
frames(10);
key('KeyR'); // 重试（重试入口）
frames(60);
key('KeyC'); // 对比演示
frames(30);
key('KeyN'); // 切换场景 → 重载车下坡制动
frames(120);
key('Digit2'); // 最短距离
key('Space');
frames(600);
key('Space', false);
key('KeyP');
frames(60);

const saved = [...store.keys()].filter((k) => k.startsWith('brake-balance:replay:'));
if (saved.length === 0) throw new Error('回放未保存');
console.log('smoke OK，已存回放：', saved.join(', '));
