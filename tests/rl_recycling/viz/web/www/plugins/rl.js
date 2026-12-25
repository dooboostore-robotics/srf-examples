import { say, t } from '../i18n.js';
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
  if (now.get('enable') !== 'true') return [t('rl_recycling.rl.off_the_default_controller_rpp'), ''];
  if (grew('handovers')) return [t((tr) => `${tr('rl_recycling.rl.the_default_controller_rpp_drives')} · ${status.level > 0 ? status.message.replace(/^RPP: /, '') : now.get('last_handover') || tr('rl_recycling.rl.no_reason_given')}`), 'warn'];
  if (grew('steps')) return [t('rl_recycling.rl.the_policy_drives'), 'ok'];
  // 미션이 직접 바퀴를 굴릴 때 (둘러보기 · 다가서기) 도 여기다: 로봇이 섰다고 말하지 않는다
  return status.level > 0 ? [t('rl_recycling.rl.not_following_a_path_on', status.message), 'warn'] : [t('rl_recycling.rl.not_following_a_path_on_2'), 'ok'];
}

export function init(host) {
  const body = host.addPanel(t('rl_recycling.rl.learned_policy_rl'));
  const nav = { state: row(body, t('rl_recycling.rl.driving')), model: row(body, t('rl_recycling.rl.driving_model')), handover: row(body, t('rl_recycling.rl.handovers')) };
  const pick = { state: row(body, t('rl_recycling.rl.picking')), count: row(body, t('rl_recycling.rl.picks')) };
  say(nav.handover, t('rl_recycling.rl.how_often_the_policy_was'), 'title');
  const buttons = buttonRow(body);
  const switchOf = (label, node, name) => {  // enable 파라미터 하나를 켜고 끄는 버튼
    const it = { on: null };
    it.node = button(buttons, label, async () => {
      if (it.on === null) return;
      const next = !it.on;
      try {
        const response = await host.setParameters(node, { [name]: next });
        const failed = response.results?.find((item) => !item.successful);
        host.toast(failed ? t('rl_recycling.rl.not_changed', label, failed.reason) : next ? t('rl_recycling.rl.asked_to_turn_on', label) : t('rl_recycling.rl.asked_to_turn_off', label));
      } catch (error) {
        host.toast(t('rl_recycling.rl.not_changed', label, error.message));
      }
    });
    it.show = (on) => {
      it.on = on;
      say(it.node, on === null ? label : t((tr) => `${tr(label)}: ${on ? tr('rl_recycling.rl.turn_off') : tr('rl_recycling.rl.turn_on')}`));
      it.node.className = on ? 'danger' : 'primary';
      it.node.disabled = on === null;
    };
    it.show(null);
    return it;
  };
  const navSwitch = switchOf(t('rl_recycling.rl.driving_policy'), NAV, 'FollowPath.enable');
  const pickSwitch = switchOf(t('rl_recycling.rl.picking'), PICK, 'enable');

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
      setLevel(nav.state, t((tr) => `${tr('rl_recycling.rl.no_news')} (${NAV})`));
      setLevel(nav.model, '-');
      setLevel(nav.handover, '-');
      return navSwitch.show(null);
    }
    const v = values(navLast.status);
    if (before !== undefined) setLevel(nav.state, ...navState(navLast.status, before));
    const loaded = v.get('policy') === 'loaded';
    setLevel(nav.model, folder ? t((tr) => `${modelName(folder)} · ${loaded ? tr('rl_recycling.rl.loaded') : tr('rl_recycling.rl.not_loaded')}`) : folder === '' ? t('rl_recycling.rl.no_policy_folder_chosen') : '-', loaded ? 'ok' : v.get('enable') === 'true' ? 'warn' : '');
    nav.model.title = folder || '';
    const events = v.get('handover_events');
    setLevel(nav.handover, t((tr) => `${events === undefined ? '' : `${tr('rl_recycling.rl.times', events)} · `}${tr('rl_recycling.rl.ticks', v.get('handovers'))}${v.get('last_handover') ? ` · ${tr('rl_recycling.rl.last', v.get('last_handover'))}` : ''}`), Number(v.get('handovers')) > 0 ? 'warn' : '');
    navSwitch.show(v.get('enable') === 'true');
  };
  const showPick = () => {
    if (!fresh(pickLast)) {
      setLevel(pick.state, t((tr) => `${tr('rl_recycling.rl.no_news')} (${PICK})`));
      setLevel(pick.count, '-');
      return pickSwitch.show(null);
    }
    const v = values(pickLast.status), on = v.get('enable') === 'true';
    setLevel(pick.state, pickLast.status.message || '-', pickLast.status.level > 0 ? 'warn' : on ? 'ok' : '');
    setLevel(pick.count, t('rl_recycling.rl.times_failed', v.get('attempts'), v.get('failed')), Number(v.get('failed')) > 0 ? 'warn' : '');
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
  window.addEventListener('app-reference', reset);
  setInterval(() => { if (!fresh(navLast)) showNav(); if (!fresh(pickLast)) showPick(); }, 1000);
  setInterval(() => { if (fresh(navLast)) void readFolder(); }, 5000);  // 실행 중에 폴더를 바꿀 수 있다
  reset();

  // 검출: object-detector 앱이 3 초마다 서버의 /health 를 재어 object_detector/status 로 낸다. 브라우저는 서버에 직접 붙지 않는다
  const detect = host.addPanel(t('rl_recycling.rl.detection_server'));
  const app = row(detect, t('rl_recycling.rl.detector_app')), server = row(detect, t('rl_recycling.rl.server')), model = row(detect, t('rl_recycling.rl.model')), rate = row(detect, t('rl_recycling.rl.detection')), last = row(detect, t('rl_recycling.rl.error'));
  let seen = null;  // { s, at }
  const showDetect = () => {
    if (seen === null || performance.now() - seen.at > 10000) {
      setLevel(app, seen === null ? t((tr) => `${tr('rl_recycling.rl.no_news')} (${tr('rl_recycling.rl.the_object_detector_app_is')})`) : t('rl_recycling.common.lost_no_news_for_s', Math.round((performance.now() - seen.at) / 1000)), 'bad');
      for (const node of [server, model, rate, last]) setLevel(node, '-');
      return;
    }
    const s = seen.s, h = s.server;
    setLevel(app, t('rl_recycling.rl.connected'), 'ok');
    const address = String(h?.url || s.chosen || '-').replace(/^https?:\/\//, '');
    if (!h) setLevel(server, t((tr) => `${address} · ${tr('rl_recycling.rl.not_measured_yet')}`));
    else setLevel(server, h.ok ? t((tr) => `${tr('rl_recycling.rl.alive')} · ${address} · ${Math.round(h.ms)} ms`) : t((tr) => `${tr('rl_recycling.rl.cannot_be_reached')} · ${address} (${h.error || '?'})`), h.ok ? 'ok' : 'bad');
    setLevel(model, s.model || t('rl_recycling.rl.none_chosen'), s.model ? '' : 'bad');
    const hz = Number(s.rate?.realsense) || 0, ms = Number(s.round_ms?.realsense) || 0;
    setLevel(rate, s.watching ? t((tr) => `${tr('rl_recycling.rl.on')} · ${hz.toFixed(1)} Hz · ${Math.round(ms)} ms`) : t('rl_recycling.rl.resting_the_mission_turns_it'), s.watching ? 'ok' : '');
    setLevel(last, s.error || t('rl_recycling.common.none'), s.error ? 'bad' : '');
  };
  // 내는 쪽이 로봇이 아니라 object-detector 앱이라 보는 로봇으로 거르지 않는다
  host.onTopic('object_detector/status', (message) => {
    try { seen = { s: JSON.parse(message.data), at: performance.now() }; } catch { return; }
    showDetect();
  }, { allOrigins: true });
  setInterval(showDetect, 1000);
  showDetect();
}
