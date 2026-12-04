// 无头 DOM/Canvas 桩：在 Node 里启动 src/game.js 图形入口并驱动主循环/按键，
// 同时记录 fillText 文本，供入口 parity 脚本与 node:test 复用。
// 用法：
//   const dom = installDomStubs();
//   const game = await import('../src/game.js');
//   dom.stepFrames(150); dom.key('Space'); dom.stepFrames(500);
//   game.bench.session.run ...

export function installDomStubs() {
  const noop = () => {};
  const fillTexts = [];
  const recorded = new Set(['fillText']);

  const ctxTarget = {
    fillText(text, x, y) { fillTexts.push({ text: String(text), x, y }); },
  };
  const ctxStub = new Proxy(ctxTarget, {
    get(t, prop) {
      if (prop in t) return t[prop];
      if (typeof prop === 'symbol') return undefined;
      return noop;
    },
    set(t, prop, value) { t[prop] = value; return true; },
  });

  const listeners = { window: {}, canvas: {} };
  const canvasStub = {
    width: 1240,
    height: 800,
    getContext: () => ctxStub,
    addEventListener: (type, fn) => { (listeners.canvas[type] ??= []).push(fn); },
    getBoundingClientRect: () => ({ left: 0, top: 0, width: 1240, height: 800 }),
  };

  const store = new Map();
  const now = { t: 0 };
  let rafCallback = null;

  globalThis.document = { getElementById: () => canvasStub };
  globalThis.window = globalThis;
  globalThis.addEventListener = (type, fn) => { (listeners.window[type] ??= []).push(fn); };
  globalThis.requestAnimationFrame = (fn) => { rafCallback = fn; return 1; };
  globalThis.cancelAnimationFrame = noop;
  globalThis.performance = { now: () => now.t };
  globalThis.localStorage = {
    getItem: (k) => (store.has(k) ? store.get(k) : null),
    setItem: (k, v) => store.set(k, String(v)),
    removeItem: (k) => store.delete(k),
  };

  function key(code, down = true) {
    for (const fn of listeners.window[down ? 'keydown' : 'keyup'] ?? []) {
      fn({ code, repeat: false, preventDefault: noop });
    }
  }

  function stepFrames(n) {
    for (let i = 0; i < n; i++) {
      now.t += 1000 / 60;
      const cb = rafCallback;
      rafCallback = null;
      if (!cb) throw new Error('主循环未续帧：game.js 未请求下一帧');
      cb(now.t);
      if (!rafCallback) throw new Error('主循环回调后未重新调度');
    }
  }

  function textsMatching(re) {
    return fillTexts.filter((f) => re.test(f.text)).map((f) => f.text);
  }

  return {
    listeners, canvas: canvasStub, ctx: ctxStub, fillTexts, textsMatching,
    store, now, key, stepFrames,
    get rafCallback() { return rafCallback; },
  };
}
