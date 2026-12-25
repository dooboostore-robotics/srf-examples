import { button, buttonRow, row, setLevel } from './util.js';

// 학습한 정책 패널: 주행 (controllers/rl_nav_controller) · 집기 (nodes/rl_pick_node) 가 1 초마다 내는 diagnostics 를 그대로 보인다.
//   버튼 글은 누른 것이 아니라 로봇이 알려 준 enable 을 따른다
const NAV = 'rl_controller_server', PICK = 'rl_pick';
const STALE_MS = 5000;

const values = (status) => new Map((status.values || []).map((entry) => [entry.key, entry.value]));
// 정책 폴더 → 보일 이름: 학습은 <시각>/policy 에 내보내므로 뒤의 두 칸
const modelName = (folder) => folder.split('/').filter(Boolean).slice(-2).join('/');

// 앞뒤 진단 두 장으로 지금 누가 모는지: steps = 정책이 돈 번, handovers = 켜져 있는데 RPP 로 넘긴 틱. → [글, 수준]
export function navState(status, before) {
  const now = values(status), old = before ? values(before) : now;
  const grew = (key) => Number(now.get(key)) > Number(old.get(key));
  if (now.get('enable') !== 'true') return ['꺼짐 — 기본 컨트롤러 (RPP) 가 몬다', ''];
  if (grew('handovers')) return [`기본 컨트롤러 (RPP) 가 모는 중 · ${status.level > 0 ? status.message.replace(/^RPP: /, '') : now.get('last_handover') || '까닭 모름'}`, 'warn'];
  if (grew('steps')) return ['정책이 모는 중', 'ok'];
  // 미션이 직접 바퀴를 굴릴 때 (둘러보기 · 다가서기) 도 여기다: 로봇이 섰다고 말하지 않는다
  return status.level > 0 ? [`길을 따라가는 중이 아니다 · 켜졌지만 ${status.message}`, 'warn'] : ['길을 따라가는 중이 아니다 · 켜짐 (따라가면 정책이 몬다)', 'ok'];
}

export function init(host) {
  const body = host.addPanel('학습 정책 (RL)');
  const nav = { state: row(body, '주행'), model: row(body, '주행 모델'), handover: row(body, '넘겨준 횟수') };
  const pick = { state: row(body, '집기'), count: row(body, '집기 횟수') };
  nav.handover.title = '정책이 켜져 있는데 기본 컨트롤러 (RPP) 로 넘긴 횟수 (앱을 켠 뒤부터)';
  const buttons = buttonRow(body);
  const switchOf = (label, node, name) => {  // enable 파라미터 하나를 켜고 끄는 버튼
    const it = { on: null };
    it.node = button(buttons, label, async () => {
      if (it.on === null) return;
      const next = !it.on;
      try {
        const response = await host.setParameters(node, { [name]: next });
        const failed = response.results?.find((item) => !item.successful);
        host.toast(failed ? `${label} ${next ? '켜기' : '끄기'} 실패: ${failed.reason}` : `${label} ${next ? '켜기' : '끄기'} 요청`);
      } catch (error) {
        host.toast(`${label} ${next ? '켜기' : '끄기'} 실패: ${error.message}`);
      }
    });
    it.show = (on) => {
      it.on = on;
      it.node.textContent = on === null ? label : `${label} ${on ? '끄기' : '켜기'}`;
      it.node.className = on ? 'danger' : 'primary';
      it.node.disabled = on === null;
    };
    it.show(null);
    return it;
  };
  const navSwitch = switchOf('주행 정책', NAV, 'FollowPath.enable');
  const pickSwitch = switchOf('집기', PICK, 'enable');

  let folder = null;  // FollowPath.policy_folder — 진단에는 실렸는지만 온다
  const readFolder = async () => {
    try {
      folder = (await host.getParameters(NAV, ['FollowPath.policy_folder'])).values?.['FollowPath.policy_folder'] ?? null;
    } catch { folder = null; }
  };
  let navLast = null, pickLast = null;  // { status, at }
  const fresh = (last) => last !== null && performance.now() - last.at < STALE_MS;
  const showNav = (before) => {
    if (!fresh(navLast)) {
      setLevel(nav.state, `소식 없음 (${NAV})`);
      setLevel(nav.model, '-');
      setLevel(nav.handover, '-');
      return navSwitch.show(null);
    }
    const v = values(navLast.status);
    if (before !== undefined) setLevel(nav.state, ...navState(navLast.status, before));
    const loaded = v.get('policy') === 'loaded';
    setLevel(nav.model, folder ? `${modelName(folder)} · ${loaded ? '실림' : '안 실림'}` : folder === '' ? '정책 폴더를 안 골랐다' : '-', loaded ? 'ok' : v.get('enable') === 'true' ? 'warn' : '');
    nav.model.title = folder || '';
    const events = v.get('handover_events');
    setLevel(nav.handover, `${events === undefined ? '' : `${events} 번 · `}${v.get('handovers')} 틱${v.get('last_handover') ? ` · 마지막: ${v.get('last_handover')}` : ''}`, Number(v.get('handovers')) > 0 ? 'warn' : '');
    navSwitch.show(v.get('enable') === 'true');
  };
  const showPick = () => {
    if (!fresh(pickLast)) {
      setLevel(pick.state, `소식 없음 (${PICK})`);
      setLevel(pick.count, '-');
      return pickSwitch.show(null);
    }
    const v = values(pickLast.status), on = v.get('enable') === 'true';
    setLevel(pick.state, pickLast.status.message || '-', pickLast.status.level > 0 ? 'warn' : on ? 'ok' : '');
    setLevel(pick.count, `${v.get('attempts')} 번 · 실패 ${v.get('failed')}`, Number(v.get('failed')) > 0 ? 'warn' : '');
    pickSwitch.show(on);
  };
  host.onTopic('diagnostics', (message) => {
    for (const status of message.status || []) {
      if (status.name.startsWith(`${NAV}: `)) {
        const before = fresh(navLast) ? navLast.status : null;
        navLast = { status, at: performance.now() };
        if (folder === null || !before) void readFolder();
        showNav(before);
      } else if (status.name.startsWith(`${PICK}: `)) {
        pickLast = { status, at: performance.now() };
        showPick();
      }
    }
  });
  const reset = () => { navLast = pickLast = folder = null; showNav(); showPick(); };
  window.addEventListener('robot-focus', reset);
  setInterval(() => { if (!fresh(navLast)) showNav(); if (!fresh(pickLast)) showPick(); }, 1000);
  setInterval(() => { if (fresh(navLast)) void readFolder(); }, 5000);  // 실행 중에 폴더를 바꿀 수 있다
  reset();

  // 검출: object-detector 앱이 3 초마다 서버의 /health 를 재어 object_detector/status 로 낸다. 브라우저는 서버에 직접 붙지 않는다
  const detect = host.addPanel('검출 서버');
  const app = row(detect, '검출 앱'), server = row(detect, '서버'), model = row(detect, '모델'), rate = row(detect, '검출'), last = row(detect, '오류');
  let seen = null;  // { s, at }
  const showDetect = () => {
    if (seen === null || performance.now() - seen.at > 10000) {
      setLevel(app, seen === null ? '소식 없음 (object-detector 앱이 안 붙었다)' : `끊김 · ${Math.round((performance.now() - seen.at) / 1000)} 초째 소식 없음`, 'bad');
      for (const node of [server, model, rate, last]) setLevel(node, '-');
      return;
    }
    const s = seen.s, h = s.server;
    setLevel(app, '붙음', 'ok');
    const address = String(h?.url || s.chosen || '-').replace(/^https?:\/\//, '');
    if (!h) setLevel(server, `${address} · 아직 안 쟀다`);
    else setLevel(server, h.ok ? `살아 있다 · ${address} · ${Math.round(h.ms)} ms` : `안 닿는다 · ${address} (${h.error || '?'})`, h.ok ? 'ok' : 'bad');
    setLevel(model, s.model || '안 골랐다', s.model ? '' : 'bad');
    const hz = Number(s.rate?.realsense) || 0, ms = Number(s.round_ms?.realsense) || 0;
    setLevel(rate, s.watching ? `켜짐 · ${hz.toFixed(1)} Hz · ${Math.round(ms)} ms` : '쉬는 중 (미션이 켠다)', s.watching ? 'ok' : '');
    setLevel(last, s.error || '없음', s.error ? 'bad' : '');
  };
  // 내는 쪽이 로봇이 아니라 object-detector 앱이라 보는 로봇으로 거르지 않는다
  host.onTopic('object_detector/status', (message) => {
    try { seen = { s: JSON.parse(message.data), at: performance.now() }; } catch { return; }
    showDetect();
  }, { allOrigins: true });
  setInterval(showDetect, 1000);
  showDetect();
}
