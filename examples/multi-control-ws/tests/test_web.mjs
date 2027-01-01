// 웹 관제 · RTS 패널 (artifacts/viz/web/multi_control_ws.js) 을 진짜 Chrome 에서, host 만 흉내 내어: 단추 하나에 명령 하나, 탭을 떠나거나 돌아올 때는 아무것도 나가지 않는다.
//   node tests/test_web.mjs [multi_control_ws.js]
import assert from 'node:assert/strict';
import { fileURLToPath } from 'node:url';
import { playPage } from '../../../libs/srf-viz/tests/web/play_page.mjs';

const js = process.argv[2] ?? fileURLToPath(new URL('../artifacts/viz/web/multi_control_ws.js', import.meta.url));

// 브라우저 안에서 돈다. sent = 나간 명령 (묻기만 하는 fleet/status 는 asked 로 센다)
const PAGE = async () => {
  const sent = [];
  let asked = 0;
  const host = { window, callService: async (method, params) => {
    if (method === 'fleet/status') { asked += 1; return { robots: [] }; }
    sent.push([method, params]);
    return { ok: true };
  } };
  const { menu } = (await import('/panel.js')).default.fleet(host), fleet = menu.factory(host), got = {};
  document.body.append(fleet);
  const step = async (name, run) => { sent.length = asked = 0; await run(); await wait(700); got[name] = { sent: [...sent], asked: asked > 0 }; };
  await step('shown', () => menu.connected(host, fleet));
  fleet.querySelector('.policy').value = 'keep';
  fleet.querySelector('.handoff').value = '7';
  for (const button of ['show-plan', 'start', 'home', 'stop']) await step(button, () => fleet.querySelector('.' + button).click());
  await step('left', () => menu.disconnected(host, fleet));
  await step('back', () => menu.connected(host, fleet));
  return got;
};
// RTS: 지도 (1 m = 100 px, 위가 +y) 위의 두 로봇을 골라 보내고 멈춘다. 꺼져 있으면 아무것도 나가지 않는다
const RTS = async () => {
  const sent = [], heard = {}, origins = ['a#1', 'b#2'], poses = { 'a#1': { x: 1, y: 1, yaw: 0 }, 'b#2': { x: 2, y: 1, yaw: 0 } };
  let tool, drawing = '', star = '';
  const scene = document.body.appendChild(document.createElement('srf-viz-map-scene')), canvas = scene.appendChild(document.createElement('canvas'));
  Object.assign(canvas.style, { position: 'fixed', left: 0, top: 0, width: '400px', height: '400px' });
  const host = {
    window, settings: { rts: false }, references: told(), toast: () => {}, appLabel: (tag) => tag, reference: () => star, setReference: (tag) => { star = tag; },
    addMapTool: (one) => { tool = one; }, subscribe: (name, run) => { heard[name] = run; }, drawingApp: () => ({ origin: drawing }), robotPose: () => poses[drawing],
    callService: async (method, params, { app } = {}) => { if (!method.endsWith('/status')) sent.push([method, params, app]); return method.endsWith('/status') ? {} : { ok: true, placed: 1, map: true }; },
  };
  const plugins = (await import('/panel.js')).default, { overlays, menu, api } = plugins.rts(host), at = (x, y) => ({ clientX: x * 100, clientY: 400 - y * 100 });
  const view = { scale: 100, worldToScreen: (x, y) => ({ x: x * 100, y: 400 - y * 100 }), screenToWorld: (x, y) => ({ x: x / 100, y: (400 - y) / 100 }) };
  for (const origin of origins) heard['srf/apps']({ data: JSON.stringify({ app: origin }) }, origin);
  for (drawing of origins) overlays[0].draw2d(canvas.getContext('2d'), view);
  const right = (from, to = from, shiftKey = false) => { for (const [type, spot] of [['pointerdown', from], ['pointermove', to], ['pointerup', to]]) canvas.dispatchEvent(new PointerEvent(type, { ...at(...spot), button: 2, shiftKey, bubbles: true })); };
  const left = (from, to, shiftKey = false) => { tool.down({ x: from[0], y: from[1] }, { shiftKey }); tool.up({ x: to[0], y: to[1] }); };
  const key = (value) => window.dispatchEvent(new KeyboardEvent('keydown', { key: value, bubbles: true }));
  const got = {}, step = async (name, run) => { sent.length = 0; run(); await wait(50); got[name] = JSON.parse(JSON.stringify(sent)); };
  await step('off', () => { right([3, 3]); key('Escape'); });
  host.settings.rts = true;
  await step('nothing chosen', () => { right([3, 3]); key('s'); });
  left([1, 1], [1, 1]);
  await step('one', () => right([3, 3]));
  got.star = star;
  left([0.5, 0.5], [2.5, 1.5]);
  await step('box, a direction', () => right([3, 2], [3, 3]));
  await step('s', () => key('s'));
  await step('escape', () => key('Escape'));
  for (const one of [menu, plugins.group(Object.assign(host, { plugin: () => ({ api }) })).menu]) {
    const panel = one.factory(host);
    document.body.append(panel);
    one.connected(host, panel);
    await wait(700);
    got[panel.localName] = panel.querySelector('.chosen').textContent;
  }
  return got;
};
const page = await playPage({ '/panel.js': js });
const got = await page.evaluate('(' + PAGE + ')()');
const rts = await page.evaluate('(' + RTS + ')()');
await page.close();
const chosen = { policy: 'keep', handoff: 7 };
assert.deepEqual(got, {
  shown: { sent: [], asked: true },
  'show-plan': { sent: [['fleet/plan', chosen]], asked: true },
  start: { sent: [['fleet/run', chosen]], asked: true },
  home: { sent: [['fleet/home', {}]], asked: true },
  stop: { sent: [['fleet/stop', {}]], asked: true },
  left: { sent: [], asked: false },
  back: { sent: [], asked: true },
});
const a = { app: 'a#1', x: 1, y: 1, yaw: 0 }, b = { app: 'b#2', x: 2, y: 1, yaw: 0 };
assert.deepEqual(rts, {
  off: [], 'nothing chosen': [], star: 'a#1',
  one: [['rts/go', { append: false, gather: { x: 3, y: 3, yaw: null }, robots: [a] }, '']],
  'box, a direction': [['rts/go', { append: false, gather: { x: 3, y: 2, yaw: Math.PI / 2 }, robots: [a, b] }, '']],
  s: [['rts/stop', { apps: ['a#1', 'b#2'] }, '']],
  escape: [['rts/stop_all', {}, '']],
  'multi-control-ws-rts': 'multi-control-ws.rts.chosen_right_click_the_map', 'multi-control-ws-group': 'multi-control-ws.group.chosen_in_rts',
});
console.log('ok');
