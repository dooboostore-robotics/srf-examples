// 웹 관제 패널 (artifacts/viz/web/multi_control_ws.js) 을 진짜 Chrome 에서, host 만 흉내 내어: 단추 하나에 명령 하나, 탭을 떠나거나 돌아올 때는 아무것도 나가지 않는다.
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
    if (method === 'fleet/status') { asked += 1; return { robots: [{ key: 'A', name: 'pak', state: 'waiting', traffic: { at: 'nw' } }, { key: 'B', name: 'pa23', state: 'waiting', traffic: null }, { key: 'C', name: 'sikpi', state: 'ready', traffic: { at: 'home3' } }] }; }
    sent.push([method, params]);
    return { ok: true };
  } };
  const { menu } = (await import('/panel.js')).default.fleet(host), fleet = menu.factory(host), got = {};
  document.body.append(fleet);
  const step = async (name, run) => { sent.length = asked = 0; await run(); await wait(700); got[name] = { sent: [...sent], asked: asked > 0 }; };
  await step('shown', () => menu.connected(host, fleet));
  got.lost = [...fleet.querySelectorAll('.robots .lost')].map((row) => row.cells[0].textContent);  // 붉은 테두리
  fleet.querySelector('.policy').value = 'keep';
  fleet.querySelector('.handoff').value = '7';
  window.confirm = () => true;
  for (const button of ['show-plan', 'start', 'home', 'stop', 'clear']) await step(button, () => fleet.querySelector('.' + button).click());
  await step('left', () => menu.disconnected(host, fleet));
  await step('back', () => menu.connected(host, fleet));
  return got;
};
const page = await playPage({ '/panel.js': js });
const got = await page.evaluate('(' + PAGE + ')()');
await page.close();
const chosen = { policy: 'keep', handoff: 7 };
assert.deepEqual(got, {
  shown: { sent: [], asked: true },
  lost: ['A pak'],
  'show-plan': { sent: [['fleet/plan', chosen]], asked: true },
  start: { sent: [['fleet/run', chosen]], asked: true },
  home: { sent: [['fleet/home', {}]], asked: true },
  stop: { sent: [['fleet/stop', {}]], asked: true },
  clear: { sent: [['fleet/clear', { robot: 'pak' }]], asked: true },
  left: { sent: [], asked: false },
  back: { sent: [], asked: true },
});
console.log('ok');
