import { tr } from '../i18n.js';
import { element, button, buttonRow } from './util.js';

// 미션 패널 (viz 중앙 서버의 배차 · 교통 관제 — viz/nodes/dispatcher · traffic_scheduler): lessons 21 의 재배정 미션.
//   로봇이 붙으면 배차가 공유 지도 (artifacts/viz/maps) 를 넣고 출발점에서 localization 을 켠다 → 준비.
//   계획: keep (J17 을 처음 담당이 그대로) · reassign (가장 빨리 끝낼 로봇, 담당이 바뀌면 인계 초를 더한다). 시작하면 주문마다 정한 시각에 보낸다.
//   교통: 로봇마다 그래프 경로를 정점 하나씩 — 다음 정점 · 공용 구간 (C · E · D · W) 을 다른 로봇이 쓰면 기다린다.
const STYLE = `
.fleet table { width: 100%; border-collapse: collapse; font-size: 12px; margin: 6px 0; }
.fleet th, .fleet td { text-align: left; padding: 2px 4px; border-bottom: 1px solid var(--line); vertical-align: top; }
.fleet th { color: var(--muted); font-weight: 500; }
.fleet .ok { color: var(--ok, #4c9); }
.fleet .bad { color: var(--danger, #e66); }
.fleet .wait { color: var(--warn, #db4); }
.fleet .muted { color: var(--muted); font-size: 12px; }
.fleet .controls { display: flex; gap: 6px; align-items: center; flex-wrap: wrap; margin: 4px 0; }
.fleet select, .fleet input { font: inherit; padding: 2px 4px; }
.fleet input { width: 56px; }
`;

const STATE = { waiting: tr('not connected'), map: tr('sending the map'), ready: tr('ready'), error: tr('error') };
// 노드가 주는 까닭은 영어 "글: 값" 이다: 글만 번역한다
const told = (text) => { const at = text.indexOf(': '); return at < 0 ? tr(text) : tr(text.slice(0, at)) + text.slice(at); };

export function init(host) {
  const style = document.createElement('style');
  style.textContent = STYLE;
  document.head.append(style);

  const body = host.addPanel(tr('Fleet · mission'), { allRobots: true });
  const root = element('div', 'fleet');
  body.append(root);

  const controls = element('div', 'controls');
  const policy = element('select');
  for (const [value, text] of [['reassign', tr('Reassign')], ['keep', tr('Keep the robot')]]) {
    const option = element('option', '', text);
    option.value = value;
    policy.append(option);
  }
  const handoff = element('input');
  handoff.type = 'number';
  handoff.min = '0';
  handoff.max = '60';
  handoff.value = '3';
  controls.append(policy, element('span', 'muted', tr('Handover (s)')), handoff);
  root.append(controls);
  const actions = buttonRow(root);
  const message = element('div', 'muted');
  const robotsTable = element('table');
  const planTitle = element('div', 'muted');
  const planTable = element('table');
  const runLine = element('div');
  root.append(message, element('div', 'muted', tr('Robots')), robotsTable, planTitle, planTable, runLine);

  const params = () => ({ policy: policy.value, handoff: Number(handoff.value) || 0 });
  const say = (text, bad = false) => {
    message.textContent = text;
    message.className = bad ? 'bad' : 'muted';
  };
  button(actions, tr('Show the plan'), async () => {
    const plan = await host.rpc('fleet/plan', params());
    if (plan?.error) say(told(plan.error), true);
    else showPlan(plan, null), say(tr('Plan: %s · handover %s s · J17: %s', plan.policy, plan.handoff, plan.owner));
  });
  button(actions, tr('Start the mission'), async () => {
    const reply = await host.rpc('fleet/run', params());
    say(reply?.ok ? tr('Mission started') : reply?.error ? told(reply.error) : tr('Not started'), !reply?.ok);
  });
  button(actions, tr('Go home'), async () => {  // 붙은 로봇마다 자기 출발점으로 (미션 중에는 먼저 정지)
    const reply = await host.rpc('fleet/home', {});
    say(reply?.ok ? tr('All robots are on the way home') : reply?.error ? told(reply.error) : tr('Not sent home'), !reply?.ok);
  });
  button(actions, tr('Stop'), async () => {
    await host.rpc('fleet/stop', {});
    say(tr('Stopped. The orders left are dropped'));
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
    header(robotsTable, [tr('Robot'), tr('State'), tr('Vertex → next'), tr('Order'), tr('Traffic')]);
    for (const robot of robots || []) {
      const t = robot.traffic || {};
      const tr = element('tr');
      cell(tr, `${robot.key} ${robot.name}`);
      cell(tr, STATE[robot.state] || robot.state, robot.state === 'ready' ? 'ok' : robot.state === 'error' ? 'bad' : 'wait').title = told(robot.detail || '');
      cell(tr, t.at ? `${t.at}${t.heading ? ` → ${t.heading}` : ''}` : '-');
      cell(tr, t.order ? `${t.order} → ${t.goal}` : '-');
      cell(tr, t.waiting ? told(t.waiting) : t.mutexes?.length ? tr('shared: %s', t.mutexes.join(' ')) : '', t.waiting ? 'wait' : 'muted');
      robotsTable.append(tr);
    }
  }

  function showPlan(plan, run) {
    if (!plan) {
      planTitle.textContent = '';
      planTable.replaceChildren();
      return;
    }
    planTitle.textContent = tr('Plan: %s · handover %s s · J17: %s · last arrival expected +%s s', plan.policy, plan.handoff, plan.owner, Number(plan.predicted_last).toFixed(1));
    header(planTable, [tr('Order'), tr('Robot'), tr('Destination'), tr('Sent (plan · real)'), tr('Arrived (expected · real)')]);
    for (const job of plan.jobs || []) {
      const tr = element('tr');
      cell(tr, job.order);
      cell(tr, job.robot);
      cell(tr, job.goal);
      const sent = run?.sent?.[job.order];
      const arrived = run?.arrived?.[job.order];
      cell(tr, `+${job.release} · ${sent !== undefined ? `+${Number(sent).toFixed(1)}` : '-'}`);
      cell(tr, `+${Number(job.predicted).toFixed(1)} · ${arrived !== undefined ? `+${Number(arrived).toFixed(1)}` : '-'}`, arrived !== undefined ? 'ok' : '');
      planTable.append(tr);
    }
  }

  async function refresh() {
    try {
      const status = await host.rpc('fleet/status', {});
      if (status?.error) {
        say(told(status.error), true);
        return;
      }
      showRobots(status.robots);
      const run = status.run;
      if (run) {
        showPlan(run.plan, run);
        const times = Object.values(run.arrived || {});
        runLine.textContent = run.finished
          ? (times.length === (run.plan.jobs || []).length
            ? tr('Done: last arrival +%s s · spread %s s · record %s', Math.max(...times).toFixed(1), (Math.max(...times) - Math.min(...times)).toFixed(1), run.folder)
            : tr('Stopped'))
          : tr('Running +%s s · arrived %s/%s', Number(run.elapsed).toFixed(1), times.length, (run.plan.jobs || []).length);
      }
    } catch {
      // viz 가 다시 붙는 중
    }
  }
  refresh();
  setInterval(refresh, 500);
}
