import { element, button, buttonRow } from './util.js';

// RTS 조작 (2D 지도, 여러 로봇): 위쪽 "RTS" 버튼으로 켠다. 목표는 viz 중앙 서버의 RtsNode (viz/nodes/rts) 가 로봇마다 navigate_to_pose 로 보낸다.
//   왼쪽 클릭 = 로봇 고르기 (빈 곳 = 풀기) · 왼쪽 끌기 = 상자 안 로봇 · Shift = 더하기 · 빼기
//   오른쪽 클릭 = 고른 로봇들이 그리로 (지금 상대 배치를 지킨다 — 1 m 넘게 흩어져 있으면 0.5 m 간격으로 모은다) · 오른쪽 끌기 = 도착 방향 · Shift+오른쪽 = 경유지 이어 붙이기
//   S = 고른 로봇 정지 (RTS 목표를 거둔다) · Esc = 전체 정지 (RTS 목표 모두 + Fleet 미션) · Shift+숫자 = 무리 저장 · 숫자 = 무리 고르기
//   켜져 있는 동안 왼쪽 끌기는 상자 고르기라, 지도 옮기기는 가운데 버튼 끌기 (휠 = 확대).
//   지도 좌표는 로봇들이 같은 지도 (Fleet 의 공유 지도) 위에 있다고 본다 — 로봇마다 다른 지도면 같은 점이 다른 곳이다.
const SELF = 'viz';
const LIVE_MS = 5000;           // srf/apps 소식이 이만큼 없으면 끊긴 로봇 (srf-viz Apps 탭과 같다)
const PICK_PX = 14;             // 클릭이 로봇에서 이만큼 (화면 px) 안이면 그 로봇
const PICK_M = 0.25;            // … 또는 이만큼 (m) 안
const DRAG_PX = 5;              // 이보다 덜 끌면 클릭
const AIM_M = 0.15;             // 오른쪽 끌기가 이보다 길면 도착 방향
const SPREAD_M = 1.0;           // 고른 로봇들이 이보다 넓게 흩어져 있으면 모은다
const SPACING_M = 0.5;          // 모을 때 간격
const SELECT = '#ffd84a';
const ROUTE = '#5ad1ff';

const STYLE = `
.rts .muted { color: var(--muted); font-size: 12px; line-height: 1.5; }
.rts .bad { color: var(--danger, #e66); font-size: 12px; }
.rts ul { margin: 4px 0; padding-left: 16px; font-size: 12px; }
`;

export function init(host) {
  const style = document.createElement('style');
  style.textContent = STYLE;
  document.head.append(style);

  const enabled = () => host.settings.rts === true;
  const selected = new Set();        // 고른 로봇 꼬리표 "이름(id)"
  const poses = new Map();           // 꼬리표 → { x, y, yaw } (지도 좌표, 이 화면에 그린 로봇만)
  const heard = new Map();           // 꼬리표 → 마지막 srf/apps 시각
  const groups = new Map();          // 숫자 → 꼬리표 Set
  let status = {};                   // rts/status: 꼬리표 → { state, why, queue }
  let info = null;                   // 마지막 2D 그리기 정보 (screenToWorld · scale)
  let box = null;                    // 왼쪽 끌기 { a, b, shift }
  let aim = null;                    // 오른쪽 끌기 { a, b, shift }

  host.onTopic('srf/apps', (message, origin) => {
    let app;
    try { app = JSON.parse(message.data); } catch { return; }
    if (app?.app && app.app !== SELF && origin) heard.set(origin, Date.now());
  }, { allOrigins: true });
  const live = (tag) => Date.now() - (heard.get(tag) || 0) < LIVE_MS && poses.has(tag);
  const label = (tag) => host.robotLabel(tag) || tag;

  // ---- 오른쪽 패널: 쓰는 법 · 고른 로봇 · 버튼 ----
  const body = host.addPanel('RTS 조작 (여러 로봇)', { allRobots: true });
  const root = element('div', 'rts');
  body.append(root);
  root.append(element('div', 'muted',
    '2D 지도 위쪽 "RTS" 를 켠다. 왼쪽 클릭 · 끌기 = 고르기 (Shift 더하기) · 오른쪽 클릭 = 이동 (끌기 = 방향, Shift = 경유지) · ' +
    'S = 고른 로봇 정지 · Esc = 전체 정지 · Shift+숫자 = 무리 저장, 숫자 = 고르기 · 지도 옮기기 = 가운데 버튼 끌기'));
  const picked = element('div', 'muted');
  const notes = element('ul');
  const message = element('div', 'muted');
  const actions = buttonRow(root);
  root.append(picked, notes, message);
  const say = (text, bad = false) => { message.textContent = text; message.className = bad ? 'bad' : 'muted'; };
  button(actions, '고른 로봇 정지 (S)', () => stopSelected());
  button(actions, '전체 정지 (Esc)', () => stopAll());
  // 2D 지도는 대상 (맨 위 대상 고르기) 인 로봇만 그린다 — 안 보이는 로봇은 누를 수 없으니, 붙은 로봇을 모두 대상에 넣는다
  button(actions, '로봇 모두 보이기', () => host.selectAllTargets()).title = '붙은 로봇을 모두 대상 (맨 위 대상 고르기) 에 넣는다 — 2D 지도는 대상만 그린다. Teleop (WASD) 도 대상 모두에게 간다';

  function render() {
    picked.textContent = selected.size ? `고른 로봇 ${selected.size} 대: ${[...selected].map(label).join(', ')}` : '고른 로봇 없음';
    notes.replaceChildren();
    for (const [tag, s] of Object.entries(status)) {
      if (!s?.state || s.state === 'done' || !heard.has(tag)) continue;  // 다시 붙은 로봇의 옛 꼬리표 (App id 가 바뀐다) 는 보이지 않는다
      const text = { going: `가는 중 (남은 곳 ${s.queue?.length || 0})`, failed: '실패', stopped: '멈춤', taken: 'Fleet 미션이 넘겨받음' }[s.state] || s.state;
      const item = element('li', s.state === 'failed' ? 'bad' : '', `${label(tag)}: ${text}${s.why ? ` — ${s.why}` : ''}`);
      notes.append(item);
    }
  }
  setInterval(async () => {
    if (!enabled()) return;
    for (const tag of [...selected]) if (!heard.has(tag)) selected.delete(tag);
    try { status = (await host.rpc('rts/status', {}, 3000, '')) || {}; } catch { /* 다음 번 */ }
    render();
  }, 500);

  // ---- 고르기 ----
  const near = (world) => {
    const reach = Math.max(PICK_M, PICK_PX / (info?.scale || 50));
    let best = null, bestDistance = reach;
    for (const [tag, pose] of poses) {
      const distance = Math.hypot(pose.x - world.x, pose.y - world.y);
      if (distance <= bestDistance && live(tag)) best = tag, bestDistance = distance;
    }
    return best;
  };
  function pick(a, b, shift) {
    const pixels = Math.hypot(a.x - b.x, a.y - b.y) * (info?.scale || 50);
    const hits = [];
    if (pixels < DRAG_PX) {
      const tag = near(b);
      if (tag) hits.push(tag);
    } else {
      const [x0, x1] = [Math.min(a.x, b.x), Math.max(a.x, b.x)];
      const [y0, y1] = [Math.min(a.y, b.y), Math.max(a.y, b.y)];
      for (const [tag, pose] of poses) if (live(tag) && pose.x >= x0 && pose.x <= x1 && pose.y >= y0 && pose.y <= y1) hits.push(tag);
    }
    if (!shift) selected.clear();
    for (const tag of hits) {
      if (shift && pixels < DRAG_PX && selected.has(tag)) selected.delete(tag);  // Shift+클릭 = 빼기
      else selected.add(tag);
    }
    render();
  }
  host.addMapTool({
    active: enabled,
    down(world, event) { box = { a: world, b: world, shift: event.shiftKey }; },
    move(world) { if (box) box.b = world; },
    up(world) { if (box) { box.b = world; pick(box.a, box.b, box.shift); } box = null; },
    cancel() { box = null; },
  });

  // ---- 오른쪽 클릭 · 끌기 = 이동 ----
  //   shortcut: 코어는 왼쪽 버튼만 지도 도구에 넘기고 다른 버튼은 지도 옮기기로 쓴다. RTS 가 켜져 있으면 오른쪽 버튼을 캔버스의 캡처 단계에서 먼저 받는다
  //   (코어를 고치지 않는 방법 — 코어에 오른쪽 버튼 도구가 생기면 그리로 옮긴다)
  //   캔버스 (#scene) 는 로봇 뷰를 열 때 문서에 붙는다 (init 때는 아직 없을 수 있다) — window 캡처에서 대상이 그 캔버스인지 본다
  const sceneOf = (event) => (event.target instanceof HTMLCanvasElement && event.target.id === 'scene' ? event.target : null);
  let scene = null;
  const worldOf = (event) => {
    if (!info || !scene) return null;
    const rect = scene.getBoundingClientRect();
    return info.screenToWorld(event.clientX - rect.left, event.clientY - rect.top);
  };
  window.addEventListener('contextmenu', (event) => { if (enabled() && sceneOf(event)) event.preventDefault(); }, { capture: true });
  window.addEventListener('pointerdown', (event) => {
    if (event.button !== 2 || !enabled() || !sceneOf(event)) return;
    scene = sceneOf(event);
    const world = worldOf(event);
    if (!world) return;
    event.preventDefault();
    event.stopImmediatePropagation();
    aim = { a: world, b: world, shift: event.shiftKey };
  }, { capture: true });
  window.addEventListener('pointermove', (event) => {
    if (!aim) return;
    const world = worldOf(event);
    if (world) aim.b = world;
  }, { capture: true });
  window.addEventListener('pointerup', (event) => {
    if (!aim || event.button !== 2) return;
    const done = aim;
    aim = null;
    void send(done);
  }, { capture: true });  // 캡처: 코어의 캔버스 pointerup 이 전파를 멈춰도 받는다

  // 고른 로봇마다 도착 자세: 무리의 가운데를 찍은 점으로 옮긴다 (상대 배치 그대로). 넓게 흩어져 있으면 SPACING_M 격자로 모은다.
  //   경유지 (Shift) 는 지금 자리 대신 줄의 마지막 점에서 잰다
  function plan(command) {
    const robots = [...selected].filter(live);
    if (!robots.length) return [];
    const from = robots.map((tag) => {
      const queue = command.shift ? status[tag]?.queue : null;
      return queue?.length ? queue[queue.length - 1] : poses.get(tag);
    });
    const cx = from.reduce((sum, p) => sum + p.x, 0) / from.length;
    const cy = from.reduce((sum, p) => sum + p.y, 0) / from.length;
    let offsets = from.map((p) => ({ x: p.x - cx, y: p.y - cy }));
    if (Math.max(...offsets.map((o) => Math.hypot(o.x, o.y))) > SPREAD_M) {
      const columns = Math.ceil(Math.sqrt(robots.length));
      const rows = Math.ceil(robots.length / columns);
      const slots = [];
      for (let i = 0; i < robots.length; ++i) {
        slots.push({ x: ((i % columns) - (columns - 1) / 2) * SPACING_M, y: ((rows - 1) / 2 - Math.floor(i / columns)) * SPACING_M });
      }
      const order = offsets.map((o, i) => ({ o, i })).sort((p, q) => (q.o.y - p.o.y) || (p.o.x - q.o.x));  // 위 줄부터 왼쪽부터 — 지금 배치와 비슷한 칸
      const next = new Array(robots.length);
      order.forEach(({ i }, k) => { next[i] = slots[k]; });
      offsets = next;
    }
    const length = Math.hypot(command.b.x - command.a.x, command.b.y - command.a.y);
    const yaw = length > AIM_M ? Math.atan2(command.b.y - command.a.y, command.b.x - command.a.x) : null;
    return robots.map((tag, i) => {
      const x = command.a.x + offsets[i].x, y = command.a.y + offsets[i].y;
      return { tag, x, y, yaw: yaw ?? Math.atan2(y - from[i].y, x - from[i].x) };  // 방향을 안 정했으면 오는 방향 그대로
    });
  }
  async function send(command) {
    const goals = plan(command);
    if (!goals.length) { say('고른 로봇이 없다 (끊긴 로봇은 뺀다)', true); return; }
    try {
      const reply = await host.rpc('rts/go', { append: command.shift, robots: goals.map((g) => ({ app: g.tag, poses: [{ x: g.x, y: g.y, yaw: g.yaw }] })) }, 10000, '');
      const refused = Object.entries(reply?.refused || {});
      if (refused.length) say(refused.map(([tag, why]) => `${label(tag)}: ${why}`).join(' · '), true);
      else say(`${goals.length} 대에 ${command.shift ? '경유지 붙임' : '이동'} (${goals[0].x.toFixed(2)}, ${goals[0].y.toFixed(2)} 둘레)`);
    } catch (error) {
      say(`보내기 실패: ${error.message}`, true);
    }
  }
  async function stopSelected() {
    if (!selected.size) { say('고른 로봇이 없다', true); return; }
    await host.rpc('rts/stop', { apps: [...selected] }, 5000, '').catch((error) => say(`정지 실패: ${error.message}`, true));
    say(`고른 로봇 ${selected.size} 대 정지 (RTS 목표를 거뒀다)`);
  }
  async function stopAll() {
    const reply = await host.rpc('rts/stop_all', {}, 5000, '').catch((error) => { say(`전체 정지 실패: ${error.message}`, true); return null; });
    if (reply) say(`전체 정지 — RTS 목표 모두${reply.fleet ? ' · Fleet 미션' : ''} (Navigation 패널 목표는 그 패널의 취소로)`);
    host.toast?.('전체 정지');
  }

  // ---- 키: S · Esc · 숫자 (RTS 가 켜져 있을 때만. S 는 고른 로봇이 있을 때만 — 없으면 코어 teleop 의 뒤로) ----
  window.addEventListener('keydown', (event) => {
    if (!enabled() || event.ctrlKey || event.metaKey || event.altKey) return;
    const target = event.target;
    if (target instanceof HTMLInputElement || target instanceof HTMLSelectElement || target instanceof HTMLTextAreaElement) return;
    const modal = document.getElementById('topic-modal');
    if (event.key === 'Escape' && !(modal && !modal.hidden)) { void stopAll(); return; }  // 토픽 창이 떠 있으면 Esc 는 창 닫기 (코어)
    if (event.key.toLowerCase() === 's' && selected.size) {
      event.preventDefault();
      event.stopImmediatePropagation();  // 코어 teleop 의 S (뒤로) 로 가지 않게
      if (!event.repeat) void stopSelected();
      return;
    }
    const digit = /^Digit([1-9])$/.exec(event.code);
    if (!digit) return;
    // shortcut: 무리 저장은 Shift+숫자 (RTS 게임의 Ctrl+숫자는 브라우저가 탭 옮기기로 먼저 가져간다)
    if (event.shiftKey) {
      groups.set(digit[1], new Set(selected));
      say(`무리 ${digit[1]} 저장 (${selected.size} 대)`);
    } else if (groups.has(digit[1])) {
      selected.clear();
      for (const tag of groups.get(digit[1])) if (heard.has(tag)) selected.add(tag);
      say(`무리 ${digit[1]} 고름 (${selected.size} 대)`);
    }
    render();
  }, { capture: true });

  // ---- 그리기: 로봇마다 (자세 받기 · 고른 표시 · 남은 경유지) ----
  const arrow = (ctx, p, yaw, color) => {
    const s = info.worldToScreen(p.x, p.y);
    const e = info.worldToScreen(p.x + 0.25 * Math.cos(yaw), p.y + 0.25 * Math.sin(yaw));
    ctx.strokeStyle = color, ctx.lineWidth = 2;
    ctx.beginPath(), ctx.moveTo(s.x, s.y), ctx.lineTo(e.x, e.y), ctx.stroke();
    ctx.beginPath(), ctx.arc(s.x, s.y, 4, 0, Math.PI * 2), ctx.stroke();
  };
  host.addOverlay({
    key: 'rts',
    label: 'RTS 조작 (고르기 · 오른쪽 클릭 이동)',
    tool: 'RTS',
    visible: false,
    order: 90,
    draw2d(ctx, drawInfo) {
      info = drawInfo;
      const robot = host.drawingRobot();
      const pose = host.robotPose();
      if (!robot || !pose) return;
      poses.set(robot.origin, pose);
      const at = info.worldToScreen(pose.x, pose.y);
      const queue = status[robot.origin]?.queue || [];
      if (queue.length) {
        ctx.save();
        ctx.setLineDash([6, 4]);
        ctx.strokeStyle = ROUTE, ctx.lineWidth = 1.5;
        ctx.beginPath(), ctx.moveTo(at.x, at.y);
        for (const p of queue) { const s = info.worldToScreen(p.x, p.y); ctx.lineTo(s.x, s.y); }
        ctx.stroke();
        ctx.restore();
        for (const p of queue) arrow(ctx, p, p.yaw, ROUTE);
      }
      if (selected.has(robot.origin)) {
        ctx.strokeStyle = SELECT, ctx.lineWidth = 2.5;
        ctx.beginPath(), ctx.arc(at.x, at.y, Math.max(12, 0.24 * info.scale), 0, Math.PI * 2), ctx.stroke();
      }
    },
  });
  // 한 번만: 고르기 상자 · 오른쪽 끌기 동안 도착 그림자
  host.addOverlay({
    once: true,
    order: 91,
    draw2d(ctx, drawInfo) {
      if (!enabled()) return;
      info = drawInfo;
      for (const tag of [...poses.keys()]) if (!heard.has(tag)) poses.delete(tag);
      if (box) {
        const a = info.worldToScreen(box.a.x, box.a.y), b = info.worldToScreen(box.b.x, box.b.y);
        ctx.strokeStyle = SELECT, ctx.lineWidth = 1, ctx.fillStyle = 'rgba(255, 216, 74, 0.08)';
        ctx.fillRect(a.x, a.y, b.x - a.x, b.y - a.y), ctx.strokeRect(a.x, a.y, b.x - a.x, b.y - a.y);
      }
      if (aim) {
        ctx.save();
        ctx.globalAlpha = 0.6;
        for (const goal of plan(aim)) arrow(ctx, goal, goal.yaw, SELECT);
        ctx.restore();
      }
    },
  });
}
