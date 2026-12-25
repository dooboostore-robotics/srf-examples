import { button, buttonRow, row, select, setLevel } from './util.js';

// 분리수거 패널: mission_manager 노드 (engine/nodes/mission/mission_manager_node.hpp)
//   명령 셋: 분리수거 · 중지 · 중지하고 처음 위치로. 브라우저는 srf action 을 직접 못 부르므로 viz-web RPC (recycle/start|stop) 를 거친다

const STATE = { idle: ['대기', ''], running: ['진행 중', 'warn'], done: ['끝', 'ok'], failed: ['실패', 'bad'], stopped: ['중지됨', 'warn'] };

export function init(host) {
  const body = host.addPanel('분리수거');
  const tidy = (node) => { node.style.whiteSpace = 'nowrap'; node.style.flex = '1 0 auto'; return node; };
  const controls = buttonRow(body);
  tidy(button(controls, '분리수거', () => start('분리수거해'), 'primary')).title = '가까운 것부터 다가가 → 종류 확인 → 집기 → 종류별 회수통에 넣기 (캔 · 페트 · 종이 하나씩)';
  tidy(button(controls, '중지', async () => {
    try {
      const result = await host.rpc('recycle/stop', {});
      setLevel(reply, result.success ? '중지 요청' : `중지: ${result.message}`, result.success ? 'warn' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }, 'danger')).title = '하던 미션 중지 (그 자리에 선다)';
  tidy(button(controls, '중지하고 처음 위치로', () => start('중지하고 처음위치로'))).title = '하던 미션을 멈추고 출발 자리 (robot_home) 로';

  // 미션 정책 (configs/policy/mission/*.yaml — 로봇이 recycle/policies 로 알려 준다): 명령 문장에 " policy=이름" 을 붙인다. 주행 · 집기의 학습한 정책은 rl.js
  const policyRow = row(body, '미션 정책');
  policyRow.textContent = '';
  const policySelect = select(policyRow);
  policySelect.title = '분리수거 명령에 쓸 미션 설정 파일 (configs/policy/mission/<이름>.yaml). 학습한 정책이 아니다';
  let loaded = false;
  const loadPolicies = async () => {
    try {
      const r = await host.rpc('recycle/policies', {});
      if (!Array.isArray(r.policies)) return;
      policySelect.replaceChildren(...r.policies.map((p) => new Option(`${p.name}${p.name === r.default ? ' · 시작 정책' : ''}`, p.name)));
      policySelect.value = r.default;
      loaded = true;
    } catch { /* 로봇이 아직 안 붙었다 — 다음에 다시 */ }
  };
  setInterval(() => { if (!loaded) loadPolicies(); }, 3000);
  loadPolicies();
  const reply = row(body, '응답');
  const stateRow = row(body, '상태');
  const waitRow = row(body, '막힘');
  const detailRow = row(body, '설명');

  async function start(command) {
    const text = `${command}${policySelect.value ? ` policy=${policySelect.value}` : ''}`;
    setLevel(reply, `보내는 중: ${text}`, 'warn');
    try {
      const result = await host.rpc('recycle/start', { text });
      setLevel(reply, result.accepted ? `접수: ${text}` : `거부: ${result.error || '알 수 없음'}`, result.accepted ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }

  // 붙은 앱이 둘이라 (로봇 · object-detector) 먼저 온 쪽이 대상이 된다. 아무도 고르지 않았으면 미션을 가진 앱을 고른다
  host.onTopic('recycle/status', (message, origin) => {
    if (!origin || host.urlState.list('targets').length) return;
    host.setFocusRobot(origin);
    for (const other of host.targets()) if (other !== origin) host.setTarget(other, false);
  }, { allOrigins: true });
  // 상태는 바뀔 때만 온다 → 살아 있는지는 그 로봇이 1 초마다 내는 diagnostics 로 안다
  let last = null, heard = 0;
  const show = () => {
    if (last === null) return;
    const silent = performance.now() - heard;
    if (silent > 5000) {
      setLevel(stateRow, `끊김 · ${Math.round(silent / 1000)} 초째 소식 없음`, 'bad');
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
    else setLevel(waitRow, s.waiting ? `기다리는 중${s.waiting_reason ? ` · ${s.waiting_reason}` : ''}` : '없음', s.waiting ? 'warn' : 'ok');
    setLevel(detailRow, s.detail || '-');
  };
  host.onTopic('recycle/status', (message) => {
    try { last = JSON.parse(message.data); } catch { return; }
    heard = performance.now();
    show();
  });
  host.onTopic('diagnostics', () => { heard = performance.now(); });
  window.addEventListener('robot-focus', () => {
    last = null;
    for (const node of [stateRow, waitRow, detailRow]) setLevel(node, '-');
  });
  setInterval(show, 1000);
}
