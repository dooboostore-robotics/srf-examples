import { say, t, tr } from '../i18n.js';
import { button, buttonRow, row, select, setLevel } from './util.js';

// 분리수거 패널: mission_manager 노드 (engine/nodes/mission/mission_manager_node.hpp)
//   명령 셋: 분리수거 · 중지 · 중지하고 처음 위치로. 브라우저는 srf action 을 직접 못 부르므로 viz-web RPC (recycle/start|stop) 를 거친다

const STATE = { idle: [t('rl_recycling.common.idle'), ''], running: [t('rl_recycling.recycle.running'), 'warn'], done: [t('rl_recycling.common.done'), 'ok'], failed: [t('rl_recycling.common.failed'), 'bad'], stopped: [t('rl_recycling.common.stopped'), 'warn'] };

export function init(host) {
  const body = host.addPanel(t('rl_recycling.recycle.recycling'));
  const tidy = (node) => { node.style.whiteSpace = 'nowrap'; node.style.flex = '1 0 auto'; return node; };
  const controls = buttonRow(body);
  say(tidy(button(controls, t('rl_recycling.recycle.recycling'), () => start('분리수거해'), 'primary')), t('rl_recycling.recycle.nearest_first_drive_up_check'), 'title');
  say(tidy(button(controls, t('rl_recycling.common.stop'), async () => {
    try {
      const result = await host.rpc('recycle/stop', {});
      setLevel(reply, result.success ? t('rl_recycling.recycle.asked_it_to_stop') : t('rl_recycling.common.stop_2', result.message), result.success ? 'warn' : 'bad');
    } catch (error) {
      setLevel(reply, t('rl_recycling.recycle.rpc_failed', error.message), 'bad');
    }
  }, 'danger')), t('rl_recycling.recycle.stops_the_mission_the_robot'), 'title');
  say(tidy(button(controls, t('rl_recycling.recycle.stop_and_go_back_to'), () => start('중지하고 처음위치로'))), t('rl_recycling.recycle.stops_the_mission_and_drives'), 'title');

  // 미션 정책 (configs/policy/mission/*.yaml — 로봇이 recycle/policies 로 알려 준다): 명령 문장에 " policy=이름" 을 붙인다. 주행 · 집기의 학습한 정책은 rl.js
  const policyRow = row(body, t('rl_recycling.recycle.mission_policy'));
  policyRow.textContent = '';
  const policySelect = select(policyRow);
  say(policySelect, t('rl_recycling.recycle.the_mission_settings_file_for'), 'title');
  let loaded = false;
  const loadPolicies = async () => {
    try {
      const r = await host.rpc('recycle/policies', {});
      if (!Array.isArray(r.policies)) return;
      policySelect.replaceChildren(...r.policies.map((p) => say(new Option('', p.name), t((tr) => `${p.name}${p.name === r.default ? ` · ${tr('rl_recycling.recycle.default')}` : ''}`))));
      policySelect.value = r.default;
      loaded = true;
    } catch { /* 로봇이 아직 안 붙었다 — 다음에 다시 */ }
  };
  setInterval(() => { if (!loaded) loadPolicies(); }, 3000);
  loadPolicies();
  const reply = row(body, t('rl_recycling.recycle.reply'));
  const stateRow = row(body, t('rl_recycling.recycle.status'));
  const waitRow = row(body, t('rl_recycling.common.blocked'));
  const detailRow = row(body, t('rl_recycling.recycle.details'));

  async function start(command) {
    const text = `${command}${policySelect.value ? ` policy=${policySelect.value}` : ''}`;
    setLevel(reply, t('rl_recycling.common.sending', text), 'warn');
    try {
      const result = await host.rpc('recycle/start', { text });
      setLevel(reply, result.accepted ? t('rl_recycling.recycle.accepted', text) : t('rl_recycling.common.refused', result.error || t('rl_recycling.common.unknown')), result.accepted ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply, t('rl_recycling.recycle.rpc_failed', error.message), 'bad');
    }
  }

  // 붙은 앱이 둘이라 (로봇 · object-detector) 먼저 온 쪽이 대상이 된다. 아무도 고르지 않았으면 미션을 가진 앱을 고른다
  host.onTopic('recycle/status', (message, origin) => {
    if (!origin || host.router.getSearchParams().getAll('targets').length) return;
    host.setReference(origin);
    for (const other of host.targets()) if (other !== origin) host.setTarget(other, false);
  }, { allOrigins: true });
  // 상태는 바뀔 때만 온다 → 살아 있는지는 그 로봇이 1 초마다 내는 diagnostics 로 안다
  let last = null, heard = 0;
  const show = () => {
    if (last === null) return;
    const silent = performance.now() - heard;
    if (silent > 5000) {
      setLevel(stateRow, t('rl_recycling.common.lost_no_news_for_s', Math.round(silent / 1000)), 'bad');
      setLevel(waitRow, '-');
      setLevel(detailRow, '-');
      return;
    }
    const s = last;
    const [text, level] = STATE[s.state] || [s.state, ''];
    const phase = s.phase ? ` · [${s.phase}${s.target ? ` ${s.target}` : ''}]` : '';  // 탐색 · 대상 이동 · lockon · 줍기 · bin 이동 · place · 귀환
    setLevel(stateRow, `${text}${s.command ? ` · ${s.command}` : ''}${phase}`, level);
    // waiting: 상자 같은 것이 앞을 막아 비키기를 기다린다 (치우지 않는다)
    if (typeof s.waiting !== 'boolean') setLevel(waitRow, '-');
    else setLevel(waitRow, s.waiting ? t((tr) => `${tr('rl_recycling.recycle.waiting')}${s.waiting_reason ? ` · ${s.waiting_reason}` : ''}`) : t('rl_recycling.common.none'), s.waiting ? 'warn' : 'ok');
    setLevel(detailRow, s.detail || '-');
  };
  host.onTopic('recycle/status', (message) => {
    try { last = JSON.parse(message.data); } catch { return; }
    heard = performance.now();
    show();
  });
  host.onTopic('diagnostics', () => { heard = performance.now(); });
  window.addEventListener('app-reference', () => {
    last = null;
    for (const node of [stateRow, waitRow, detailRow]) setLevel(node, '-');
  });
  setInterval(show, 1000);
}
