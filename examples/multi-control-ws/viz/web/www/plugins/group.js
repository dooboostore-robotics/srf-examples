import { element, button, buttonRow } from './util.js';

// 무리 (부대) 탭: 번호 1~9 마다 로봇 이름 목록. viz 중앙 서버의 GroupNode (viz/nodes/group) 가 가지고 토픽 "group" 으로 알린다 (화면이 여럿이어도 같다).
//   넣기: RTS 에서 고른 로봇을 번호에 (RTS 의 Shift+숫자와 같다). 고르기: 그 무리를 RTS 에서 고른다 (숫자 키와 같다) → Navigation 의 기준 ★ · [이동] 이 따라간다.
//   고르기 · 정지는 RTS (rts.js) 가 한다: window 이벤트 rts-select · rts-stop 을 보낸다. 지금 고른 로봇은 rts.js 의 rts-selection 으로 받는다.
//   이름으로 둔다 — 로봇이 다시 켜져 App id 가 바뀌어도 같은 무리. 끊긴 로봇은 붉게 보이고 고르기 · 정지에서 빠진다.
const SELF = 'viz';
const LIVE_MS = 5000;  // srf/apps 소식이 이만큼 없으면 끊긴 로봇 (rts.js 와 같다)

const STYLE = `
.group table { width: 100%; border-collapse: collapse; font-size: 12px; margin: 6px 0; }
.group th, .group td { text-align: left; padding: 2px 4px; border-bottom: 1px solid var(--line); vertical-align: middle; }
.group th { color: var(--muted); font-weight: 500; }
.group .muted { color: var(--muted); font-size: 12px; line-height: 1.5; }
.group .bad { color: var(--danger, #e66); }
.group .controls { display: flex; gap: 6px; align-items: center; flex-wrap: wrap; margin: 4px 0; }
.group select { font: inherit; padding: 2px 4px; }
.group td button { padding: 1px 6px; margin-right: 4px; }
`;

const nameOf = (tag) => (tag.includes('(') ? tag.slice(0, tag.indexOf('(')) : tag);

export function init(host) {
  const style = document.createElement('style');
  style.textContent = STYLE;
  document.head.append(style);

  const body = host.addPanel('Group · 무리 (부대)', { allRobots: true });
  const root = element('div', 'group');
  body.append(root);
  root.append(element('div', 'muted',
    'RTS 에서 고른 로봇을 번호에 넣는다 (RTS 의 Shift+숫자와 같다). [고르기] 또는 숫자 키 = 그 무리를 RTS 에서 고른다 — ' +
    'Navigation 의 기준 ★ 과 [이동] 이 따라온다. 이동은 지도 오른쪽 클릭. 무리는 viz 가 토픽 group 으로 알린다 (화면이 여럿이어도 같다).'));

  let selection = [];  // RTS 에서 고른 로봇 이름
  let groups = {};     // 번호 → 이름들 (group/status)
  const heard = new Map();  // 이름 → 마지막 srf/apps 시각
  const live = (name) => Date.now() - (heard.get(name) || 0) < LIVE_MS;

  host.onTopic('srf/apps', (message, origin) => {
    let app;
    try { app = JSON.parse(message.data); } catch { return; }
    if (app?.app && app.app !== SELF && origin) heard.set(nameOf(origin), Date.now());
  }, { allOrigins: true });

  const current = element('div', 'muted');
  const controls = element('div', 'controls');
  const number = element('select');
  for (let id = 1; id <= 9; ++id) {
    const option = element('option', '', `무리 ${id}`);
    option.value = String(id);
    number.append(option);
  }
  controls.append(number);
  const saveButton = button(controls, '고른 로봇을 이 번호에 넣기', () => save(number.value, selection));
  const message = element('div', 'muted');
  const table = element('table');
  root.append(current, controls, message, table);
  const say = (text, bad = false) => { message.textContent = text; message.className = bad ? 'bad' : 'muted'; };

  window.addEventListener('rts-selection', (event) => { selection = event.detail || []; render(); });

  async function save(id, names) {
    const reply = await host.rpc('group/save', { id: Number(id), robots: names }, 5000, '').catch((error) => ({ error: error.message }));
    if (!reply?.ok) { say(reply?.error || '넣지 못했다', true); return; }
    say(names.length ? `무리 ${id} = ${names.join(', ')}` : `무리 ${id} 비움`);
    await refresh();
  }

  function render() {
    current.textContent = selection.length ? `RTS 에서 고른 로봇: ${selection.join(', ')}` : 'RTS 에서 고른 로봇 없음 (2D 지도 위쪽 RTS 를 켜고 로봇을 고른다)';
    saveButton.disabled = selection.length === 0;
    table.replaceChildren();
    const head = element('tr');
    for (const text of ['번호', '로봇', '']) head.append(element('th', '', text));
    table.append(head);
    const ids = Object.keys(groups).sort((a, b) => Number(a) - Number(b));
    if (!ids.length) {
      const tr = element('tr');
      const td = element('td', 'muted', '무리가 없다');
      td.colSpan = 3;
      tr.append(td);
      table.append(tr);
    }
    for (const id of ids) {
      const names = groups[id] || [];
      const tr = element('tr');
      tr.append(element('td', '', id));
      const members = element('td');
      names.forEach((name, i) => {
        if (i) members.append(document.createTextNode(', '));
        const span = element('span', live(name) ? '' : 'bad', name + (live(name) ? '' : ' (끊김)'));
        members.append(span);
      });
      tr.append(members);
      const actions = element('td');
      button(actions, '고르기', () => window.dispatchEvent(new CustomEvent('rts-select', { detail: { names, what: `무리 ${id}` } })));
      button(actions, '정지', () => window.dispatchEvent(new CustomEvent('rts-stop', { detail: { names, what: `무리 ${id}` } })));
      button(actions, '비우기', () => save(id, []));
      tr.append(actions);
      table.append(tr);
    }
  }

  async function refresh() {
    try {
      const reply = await host.rpc('group/status', {}, 3000, '');
      if (reply && typeof reply === 'object' && !reply.error) groups = reply;
    } catch {
      // viz 가 다시 붙는 중
    }
    render();
  }
  refresh();
  setInterval(refresh, 1000);
  window.addEventListener('robot-aliases', render);
}
