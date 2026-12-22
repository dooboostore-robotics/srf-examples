import { element, button, buttonRow } from './util.js';

// 미션 패널 (viz 중앙 서버의 배차 · 교통 관제 — viz/nodes/dispatcher · traffic_scheduler): lessons 21 의 재배정 미션.
//   로봇이 붙으면 배차가 공유 지도 (artifacts/viz/maps) 를 넣고 출발점에서 localization 을 켠다 → 준비.
//   계획: keep (J17 을 처음 담당이 그대로) · reassign (가장 빨리 끝낼 로봇, 담당이 바뀌면 인계 초를 더한다). 시작하면 주문마다 정한 시각에 보낸다.
//   교통: 로봇마다 그래프 경로를 정점 하나씩 — 다음 정점 · 공용 구간 (C · E · D · W) 을 다른 로봇이 쓰면 기다린다.
//   미션 중에 로봇이 끊기면 그 로봇의 닿지 않은 주문을 다른 로봇에게 넘긴다 (주문 표: "받은 로봇 ← 끊긴 로봇", 받을 로봇을 기다리면 그 까닭).
const STYLE = `
.fleet table { width: 100%; border-collapse: collapse; font-size: 12px; margin: 6px 0; }
.fleet th, .fleet td { text-align: left; padding: 2px 4px; border-bottom: 1px solid var(--line); vertical-align: top; }
.fleet th { color: var(--muted); font-weight: 500; }
.fleet .ok { color: var(--ok, #4c9); }
.fleet .bad { color: var(--danger, #e66); }
.fleet .wait { color: var(--warn, #db4); }
.fleet tr.lost { outline: 2px solid var(--danger, #e66); outline-offset: -2px; }
/* 붙어 있다가 끊긴 로봇 (5 초 넘게 소식이 없다) 은 화면 곳곳에서도 붉은 테두리 — Apps 카드 · 대상 고르기 목록 · 2D / 3D 로봇 표 · 왼쪽 로봇 목록.
   srf-viz 코어와 Apps 플러그인이 그리는 끊김 표시 (.dot.off · .target-dot.off · .apps-card.stale) 를 :has 로 골라 칠한다 (srf-viz 는 건드리지 않는다) */
.apps-card.stale { border: 2px solid var(--danger, #e66); }
.target-row:has(> .target-dot.off) { outline: 2px solid var(--danger, #e66); outline-offset: -2px; border-radius: 4px; }
.view-robot:has(.dot.off) { outline: 2px solid var(--danger, #e66); outline-offset: -2px; }
.robot-panel > summary:has(> .dot.off) { outline: 2px solid var(--danger, #e66); outline-offset: -2px; border-radius: 4px; }
.fleet .muted { color: var(--muted); font-size: 12px; }
.fleet .controls { display: flex; gap: 6px; align-items: center; flex-wrap: wrap; margin: 4px 0; }
.fleet select, .fleet input { font: inherit; padding: 2px 4px; }
.fleet input { width: 56px; }
`;

const STATE = { waiting: '연결 대기', map: '지도 배포 중', ready: '준비', error: '오류' };

export function init(host) {
  const style = document.createElement('style');
  style.textContent = STYLE;
  document.head.append(style);

  const body = host.addPanel('Fleet · 미션 (관제)', { allRobots: true });
  const root = element('div', 'fleet');
  body.append(root);

  const controls = element('div', 'controls');
  const policy = element('select');
  for (const [value, text] of [['reassign', 'reassign (재배정)'], ['keep', 'keep (기존 유지)']]) {
    const option = element('option', '', text);
    option.value = value;
    policy.append(option);
  }
  const handoff = element('input');
  handoff.type = 'number';
  handoff.min = '0';
  handoff.max = '60';
  handoff.value = '3';
  controls.append(policy, element('span', 'muted', '인계'), handoff, element('span', 'muted', '초'));
  root.append(controls);
  const actions = buttonRow(root);
  const message = element('div', 'muted');
  const robotsTable = element('table');
  const planTitle = element('div', 'muted');
  const planTable = element('table');
  const runLine = element('div');
  const handNotes = element('div', 'muted');
  root.append(message, element('div', 'muted', '로봇'), robotsTable, planTitle, planTable, handNotes, runLine);

  const params = () => ({ policy: policy.value, handoff: Number(handoff.value) || 0 });
  const say = (text, bad = false) => {
    message.textContent = text;
    message.className = bad ? 'bad' : 'muted';
  };
  button(actions, '계획 보기', async () => {
    const plan = await host.rpc('fleet/plan', params());
    if (plan?.error) say(plan.error, true);
    else showPlan(plan, null), say(`계획: ${plan.policy} · 인계 ${plan.handoff} 초 — J17 담당 ${plan.owner}`);
  });
  button(actions, '시작', async () => {
    const reply = await host.rpc('fleet/run', params());
    say(reply?.ok ? '미션 시작' : (reply?.error || '시작 못 함'), !reply?.ok);
  });
  button(actions, '홈으로', async () => {  // 붙은 로봇마다 자기 출발점으로 (미션 중에는 먼저 정지)
    const reply = await host.rpc('fleet/home', {});
    say(reply?.ok ? '모두 자기 홈으로 보냈다' : (reply?.error || '보내지 못함'), !reply?.ok);
  });
  button(actions, '정지', async () => {
    await host.rpc('fleet/stop', {});
    say('정지 (남은 주문을 버리고 주행을 멈췄다)');
  });

  function cell(row, text, className = '') {
    const td = element('td', className, text);
    row.append(td);
    return td;
  }
  function header(table, names) {
    table.replaceChildren();
    const tr = element('tr');
    for (const name of names) tr.append(element('th', '', name));
    table.append(tr);
  }

  function showRobots(robots) {
    header(robotsTable, ['로봇', '준비', '정점 → 다음', '맡은 주문', '교통', '']);
    for (const robot of robots || []) {
      const t = robot.traffic || {};
      const tr = element('tr', robot.lost ? 'lost' : '');  // 붙어 있다가 끊긴 로봇: 붉은 테두리 (로봇은 받은 주행 목표를 스스로 거둔다 — bt_navigator cancel_on_sender_loss)
      cell(tr, `${robot.key} ${robot.name}`);
      cell(tr, robot.cleared ? '끊김 · 치움' : robot.lost ? '연결 끊김' : STATE[robot.state] || robot.state, robot.state === 'ready' ? 'ok' : robot.state === 'error' || robot.lost ? 'bad' : 'wait').title = robot.detail || '';
      cell(tr, t.at ? `${t.at}${t.heading ? ` → ${t.heading}` : ''}` : '-');
      cell(tr, t.order ? `${t.order} → ${t.goal}` : '-');
      cell(tr, t.waiting || (t.mutexes?.length ? `공용 ${t.mutexes.join(' ')}` : ''), t.waiting ? 'wait' : 'muted');
      const last = cell(tr, '');
      // 치움 (자리 풀기): 끊긴 로봇을 사람이 경기장에서 치웠을 때만 — 그 자리에 아직 있으면 다른 로봇이 지나가다 부딪힌다
      if (robot.lost && !robot.cleared) {
        const clear = element('button', '', '치움 (자리 풀기)');
        clear.title = '끊긴 로봇을 치웠으면 누른다: 막아 둔 자리를 풀어 다른 로봇이 지나가고, 맡은 주문은 다른 로봇이 받는다';
        clear.addEventListener('click', async () => {
          if (!window.confirm(`${robot.name} 을 경기장에서 치웠나요?\n\n막아 둔 자리를 풀어 다른 로봇이 그 자리를 지나갑니다 — 로봇이 아직 그 자리에 있으면 부딪힙니다.\n다시 붙으면 출발점 (${robot.home}) 에 둔 것으로 봅니다.`)) return;
          const reply = await host.rpc('fleet/clear', { robot: robot.name });
          say(reply?.ok ? `${robot.name} 치움 — 자리를 풀었다 (주문은 다른 로봇이 받는다)` : (reply?.error || '치우지 못함'), !reply?.ok);
        });
        last.append(clear);
      }
      robotsTable.append(tr);
    }
  }

  function showPlan(plan, run) {
    if (!plan) {
      planTitle.textContent = '';
      planTable.replaceChildren();
      return;
    }
    planTitle.textContent = `계획 ${plan.policy} · 인계 ${plan.handoff} 초 · J17 담당 ${plan.owner} · 마지막 예상 +${Number(plan.predicted_last).toFixed(1)} 초`;
    header(planTable, ['주문', '로봇', '목적지', '보냄 (계획 · 실제)', '도착 (예상 · 실제)']);
    for (const job of plan.jobs || []) {
      const tr = element('tr');
      cell(tr, job.order);
      const handed = run?.handed?.[job.order];
      const pending = run?.pending?.[job.order];
      if (pending !== undefined) cell(tr, `${job.robot} (끊김 — 받을 로봇 기다림)`, 'bad').title = pending;
      else if (handed) cell(tr, `${handed.to} ← ${handed.from}`, 'wait').title = `연결 끊긴 ${handed.from} 대신 +${Number(handed.at).toFixed(1)} 초에 넘겨받음`;
      else cell(tr, job.robot);
      cell(tr, job.goal);
      const sent = run?.sent?.[job.order];
      const arrived = run?.arrived?.[job.order];
      cell(tr, `+${job.release} · ${sent !== undefined ? `+${Number(sent).toFixed(1)}` : '-'}`);
      cell(tr, `+${Number(job.predicted).toFixed(1)} · ${arrived !== undefined ? `+${Number(arrived).toFixed(1)}` : '-'}`, arrived !== undefined ? 'ok' : '');
      planTable.append(tr);
    }
    const notes = [];
    for (const [order, why] of Object.entries(run?.pending || {})) notes.push(`${order}: 받을 로봇 기다림 — ${why}`);
    for (const [order, h] of Object.entries(run?.handed || {})) notes.push(`${order}: 연결 끊긴 ${h.from} 대신 ${h.to} 이 받음 (+${Number(h.at).toFixed(1)} 초)`);
    handNotes.textContent = notes.join(' · ');
    handNotes.className = Object.keys(run?.pending || {}).length ? 'bad' : 'muted';
  }

  async function refresh() {
    try {
      const status = await host.rpc('fleet/status', {});
      if (status?.error) {
        say(status.error, true);
        return;
      }
      showRobots(status.robots);
      const run = status.run;
      if (run) {
        showPlan(run.plan, run);
        const times = Object.values(run.arrived || {});
        runLine.textContent = run.finished
          ? (times.length === (run.plan.jobs || []).length
            ? `끝: 마지막 완료 +${Math.max(...times).toFixed(1)} 초 · 편차 ${(Math.max(...times) - Math.min(...times)).toFixed(1)} 초 — 기록 ${run.folder}`
            : '멈춤')
          : `진행 +${Number(run.elapsed).toFixed(1)} 초 · 도착 ${times.length}/${(run.plan.jobs || []).length}`;
      }
    } catch {
      // viz 가 다시 붙는 중
    }
  }
  refresh();
  setInterval(refresh, 500);
}
