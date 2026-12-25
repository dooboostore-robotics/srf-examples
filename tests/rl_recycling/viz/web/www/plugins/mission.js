import { say, t, tr } from '../i18n.js';
import { element, setLevel } from './util.js';

// 미션 (전략 2v, documents/strategy-2v.md)
//   오른쪽 '미션' 패널: 아직 비워 둔다.
//   가운데 '미션 마커' 탭: 지도 위에 경기장 설정을 찍어 지도의 markers.yaml 에 저장한다 (map_marker 노드 것을 그대로 쓴다).
//     회수통 영역 (구역)   bin_<태그>           kind bin      tag · category        — 두 모서리 클릭
//     회수통 앞 자리 (마커) bin_<태그>_approach  kind approach role=bin_approach · tag · category — Nav2 로 갈 목표 자세 (자리 → 바라볼 쪽)
//     로봇 출발점 (마커)    robot_home           kind home     role=start — 지도를 불러올 때 이 자리를 initialpose 로 (srf map_catalog)
//     셀 · 게이트 (구역 box)  cell_N · gate_N     — 셀 테두리는 costmap 벽, 게이트와 겹친 곳만 열린다 (셀 사이는 게이트로만)
//   경로는 따로 없다: 셀 순서 (셀 properties.order) 대로 셀 가운데를 지나면 벽·게이트 때문에 Nav2 는 게이트로만 간다.

const BINS = [
  { tag: 30, category: 'can', label: t('rl_recycling.mission.can') },
  { tag: 31, category: 'pet', label: t('rl_recycling.mission.pet_bottle') },
  { tag: 32, category: 'paper', label: t('rl_recycling.mission.paper_carton') },
];
const BIN_HEIGHT = 0.25;  // 상자 높이 (m) — 표시·3D 용
const zoneName = (bin) => `bin_${bin.tag}`;
const POSES = [
  ...BINS.map((bin) => ({
    key: `a${bin.tag}`, label: t('rl_recycling.mission.in_front_of_the_bin', bin.label), name: `bin_${bin.tag}_approach`, kind: 'approach', color: '#ff8c42', nav: true,
    properties: { role: 'bin_approach', tag: String(bin.tag), category: bin.category },
    find: (markers) => markers.find((m) => m.name === `bin_${bin.tag}_approach`),
  })),
  {
    key: 'start', label: t('rl_recycling.mission.robot_start'), name: 'robot_home', kind: 'home', color: '#5cc8ff', nav: true,
    properties: { role: 'start' },
    find: (markers) => markers.find((m) => m.properties?.role === 'start'),  // map_catalog 는 이름이 아니라 role=start 로 찾는다
  },
];
// 셀 (구역 box, 두 모서리) · 게이트 (구역 path, 두 점 = 선): 게이트는 "이 선을 따라 지나라" — nav_cell_planner 가 두 점을 웨이포인트로 찍는다
const AREAS = {
  cell: { kind: 'cell', label: t('rl_recycling.mission.cell'), stroke: 'rgba(120, 170, 255, 0.95)', fill: 'rgba(120, 170, 255, 0.06)' },
  gate: { kind: 'gate', label: t('rl_recycling.mission.gate'), stroke: 'rgba(255, 209, 102, 0.95)', fill: 'rgba(255, 209, 102, 0.35)' },
};
const TARGET = { label: t('rl_recycling.mission.cell_goal') };
// 목표 찍기 (저장하지 않는다)
const yawOf = (q) => Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
const deg = (rad) => ((rad * 180) / Math.PI).toFixed(0);

function btn(parent, label, onClick, className = '') {
  const node = element('button', className, label);
  node.type = 'button';
  node.style.whiteSpace = 'nowrap';
  node.addEventListener('click', onClick);
  parent.append(node);
  return node;
}

export function init(host) {
  // 미션 패널: 스킬 (사용자 2026-12-10 — 모든 기능은 스킬). mission_manager 가 skills/status 로 스킬 목록 · 상태 · 자원을 알린다
  //   ① 지금 상태: 스킬마다 한 줄 (상태 불 · 진행 글 · 결과 펼치기 · [중지]) + 자원 (누가 팔 · 바퀴를 쥐었나)
  //   ② 실행: 엔진이 알려 준 스킬마다 버튼 (새 스킬은 viz 수정 없이 생긴다) — 사용중이면 눌린 모양, 자원이 겹치면 흐리게 + 툴팁 이유. 자세 스킬은 자세마다
  //   시작은 recycle/start {skill, …} · 스킬 하나 중지는 skills/stop · [모두 중지] 는 recycle/stop
  const panel = host.addPanel(t('rl_recycling.mission.mission'));
  const steps = element('div');
  steps.style.cssText = 'display:flex;flex-direction:column;gap:6px;padding:6px;min-width:0';  // .panel .body 는 grid — min-width:0 없으면 긴 글 폭만큼 패널 밖으로 넓어진다
  const heading = (text) => { const h = element('div', 'muted', text); h.style.cssText = 'font-size:11px;letter-spacing:0.04em;margin-top:4px'; return h; };
  const stateBox = element('div');
  stateBox.style.cssText = 'display:flex;flex-direction:column;gap:4px';
  const resources = element('div', 'muted', t('rl_recycling.mission.resources'));
  resources.style.fontSize = '11px';
  const runBox = element('div');
  runBox.style.cssText = 'display:flex;flex-direction:column;gap:6px';
  const stepStatus = element('div');
  steps.append(heading(t('rl_recycling.mission.skills_state_now')), stateBox, resources, heading(t('rl_recycling.mission.run_a_skill')), runBox, stepStatus);
  panel.append(steps);
  const STATE_TEXT = { 대기: t('rl_recycling.common.idle'), 사용중: t('rl_recycling.mission.in_use'), 완료: t('rl_recycling.common.done'), 실패: t('rl_recycling.common.failed'), 중지: t('rl_recycling.common.stopped') };  // 스킬이 보내는 상태 → 화면 글
  const LAMP = { 대기: '#5b6473', 사용중: '#4ade80', 완료: '#5cc8ff', 실패: '#ff6b6b', 중지: '#ffb84d' };
  let skills = new Map();  // 이름 → 마지막 skills/status 의 스킬
  const start = async (goal, label) => {
    setLevel(stepStatus, t('rl_recycling.common.sending', label), 'warn');
    const r = await host.rpc('recycle/start', goal).catch((error) => ({ accepted: false, error: error.message }));
    setLevel(stepStatus, r.accepted ? t('rl_recycling.mission.started', label) : t('rl_recycling.common.refused', skills.get(goal.skill)?.blocked || r.error || t('rl_recycling.common.unknown')), r.accepted ? 'ok' : 'bad');
  };
  const stop = async (skill) => {
    const r = await host.rpc('skills/stop', { skill: skill.name }).catch((error) => ({ ok: false, message: error.message }));
    setLevel(stepStatus, r.message || t('rl_recycling.common.stop'), r.ok ? 'warn' : 'bad');
  };
  const rows = new Map();     // 스킬 이름 → 상태 줄 (한 번 만들고 고친다 — 1 초마다 새로 그리면 누르던 버튼이 사라진다)
  const buttons = new Map();  // 버튼 키 → 실행 버튼
  const stateRow = (skill) => {
    if (rows.has(skill.name)) return rows.get(skill.name);
    const row = element('div');
    row.style.cssText = 'display:flex;flex-direction:column;gap:2px;border-left:3px solid #253042;padding-left:6px';
    const line = element('div');
    line.style.cssText = 'display:flex;align-items:flex-start;gap:6px';
    const lamp = element('span');
    lamp.style.cssText = 'display:inline-block;width:10px;height:10px;border-radius:50%;flex:none;margin-top:5px';
    const text = element('span');
    text.style.cssText = 'flex:1;min-width:0;overflow-wrap:anywhere';  // 긴 진행 글은 줄바꿈 — [결과] [중지] 가 패널 밖으로 밀리지 않게
    const result = element('pre');
    result.style.cssText = 'display:none;margin:0;font-size:11px;white-space:pre-wrap;max-height:160px;overflow:auto';
    const more = btn(line, t('rl_recycling.mission.result'), () => { result.style.display = result.style.display === 'none' ? 'block' : 'none'; });
    const halt = btn(line, t('rl_recycling.common.stop'), () => void stop(skills.get(skill.name)), 'danger');
    line.prepend(lamp, text);
    row.append(line, result);
    stateBox.append(row);
    const r = { row, lamp, text, result, more, halt };
    rows.set(skill.name, r);
    return r;
  };
  // 이동 스킬 목표: "x, y[, yaw°]" 또는 지도 마커 이름 (목록에서 고른다). 비우면 미션-마커 탭 [목표 찍기] 자리
  const gotoInput = element('input');
  say(gotoInput, t('rl_recycling.mission.x_y_yaw_or_a'), 'placeholder');
  say(gotoInput, t('rl_recycling.mission.goal_of_the_drive_skill'), 'title');
  gotoInput.style.width = '150px';
  gotoInput.setAttribute('list', 'mission-goto-markers');
  const gotoList = document.createElement('datalist');
  gotoList.id = 'mission-goto-markers';
  gotoInput.addEventListener('focus', () => gotoList.replaceChildren(...markers.map((m) => Object.assign(document.createElement('option'), { value: m.name }))));
  const gotoGoal = () => {
    const text = gotoInput.value.trim();
    if (!text && cellTarget) return { skill: 'goto', ...cellTarget };
    const n = text.split(/[\s,]+/).map(Number);
    if (n.length >= 2 && n.length <= 3 && n.every(Number.isFinite)) return { skill: 'goto', x: n[0], y: n[1], ...(n.length === 3 ? { yaw: n[2] * Math.PI / 180 } : {}) };
    if (markers.some((m) => m.name === text)) return { skill: 'goto', marker: text };
    setLevel(stepStatus, t('rl_recycling.mission.drive_type_x_y_or'), 'bad');
    return null;
  };
  // 실행 버튼 묶음 (사용자 2026-12-10 "카테고리 좀 나눠라") — 스킬 이름 → 묶음. 표에 없는 새 스킬은 "기타"
  const GROUPS = [[t('rl_recycling.mission.tasks'), ['recycle']], [t('rl_recycling.mission.recycling_steps'), ['place']], [t('rl_recycling.mission.arm'), ['track', 'drive_track', 'grip_check']], [t('rl_recycling.mission.arm_poses'), ['pose']], [t('rl_recycling.mission.arm_actions'), ['look_around', 'action', 'reorder_depth', 'pick_depth', 'bin_place']], [t('rl_recycling.mission.driving'), ['goto', 'home', 'approach', 'approach_fine', 'bin_approach', 'bin_close']], [t('rl_recycling.mission.perception'), ['remember']], [t('rl_recycling.mission.other'), []]];
  const groupBoxes = new Map();
  const groupOf = (skill) => {
    const name = (GROUPS.find(([, names]) => names.includes(skill)) || GROUPS[GROUPS.length - 1])[0];
    if (!groupBoxes.has(name)) {
      const row = element('div');
      row.style.cssText = 'display:flex;align-items:flex-start;gap:6px';
      const label = element('div', 'muted', name);
      label.style.cssText = 'flex:none;width:84px;font-size:11px;padding-top:6px';  // 가장 긴 "manipulator 자세" 가 한 줄에 들게
      const box = element('div');
      box.style.cssText = 'display:flex;flex-wrap:wrap;gap:6px;flex:1;min-width:0';
      row.append(label, box);
      groupBoxes.set(name, { row, box });
      // 묶음 순서는 GROUPS 순서 (엔진이 스킬을 알려 주는 순서와 상관없이)
      const order = GROUPS.map(([n]) => n);
      const next = [...groupBoxes.entries()].filter(([n]) => order.indexOf(n) > order.indexOf(name)).sort(([a], [b]) => order.indexOf(a) - order.indexOf(b))[0];
      runBox.insertBefore(row, next ? next[1].row : null);
    }
    return groupBoxes.get(name).box;
  };
  const runButton = (key, label, goal) => {
    if (buttons.has(key)) return buttons.get(key);
    const b = btn(groupOf(key.split(':')[0]), label, () => { const g = typeof goal === 'function' ? goal() : goal; if (g) void start(g, label); }, 'primary');
    if (key === 'goto') b.after(gotoInput, gotoList);
    buttons.set(key, b);
    return b;
  };
  // 버튼에 마우스를 올리면 보이는 한 줄 설명 (헷갈리기 쉬운 인식 스킬)
  const HINT = {
  };
  const render = (s) => {
    skills = new Map((s.skills || []).map((k) => [k.name, k]));
    for (const k of s.skills || []) {
      const r = stateRow(k);
      r.lamp.style.background = LAMP[k.state] || '#5b6473';
      const took = k.state === '사용중' && Number.isFinite(s.now - k.since) ? ` ${Math.max(0, s.now - k.since).toFixed(0)} s` : '';
      r.text.textContent = `${k.title} · ${STATE_TEXT[k.state] || k.state}${took}${k.detail ? ` — ${k.detail}` : ''}`;
      say(r.text, t((tr) => `${k.name} · ${tr('rl_recycling.mission.uses', (k.uses || []).join(' · ') || tr('rl_recycling.mission.nothing'))}${k.continuous ? ` · ${tr('rl_recycling.mission.keeps_running')}` : ''}${k.detail ? `\n${k.detail}` : ''}`), 'title');
      const hasResult = k.result && Object.keys(k.result).length > 0;
      r.more.style.display = hasResult ? '' : 'none';
      if (hasResult) r.result.textContent = JSON.stringify(k.result, null, 2);
      r.halt.style.display = k.state === '사용중' ? '' : 'none';
      // 실행 버튼: 자세 스킬은 자세마다 (엔진이 알려 준 poses)
      const goals = k.name === 'pose'
        ? (s.poses || []).map((p) => [`pose:${p.name}`, p.title, { skill: 'pose', name: p.name }])  // 자세 묶음 안이라 "자세 ·" 는 뺀다
        : k.name === 'action'
          ? (s.actions || []).map((a) => [`action:${a.name}`, a.title, { skill: 'action', name: a.name }])  // 팔 행동 (manipulator.json actions)
          : [[k.name, k.title, k.name === 'goto' ? gotoGoal : { skill: k.name }],];
      if (k.name === 'pose' || k.name === 'action')  // 엔진 목록 (manipulator.json) 에서 빠진 자세 · 행동은 버튼도 뺀다
        for (const [key, b] of buttons)
          if (key.startsWith(`${k.name}:`) && !goals.some(([g]) => g === key)) { b.remove(); buttons.delete(key); }
      for (const [key, label, goal] of goals) {
        const b = runButton(key, label, goal);
        const busy = k.state === '사용중';
        b.style.boxShadow = busy ? 'inset 0 2px 6px rgba(0,0,0,0.6)' : '';
        b.style.filter = busy ? 'brightness(0.8)' : '';
        b.style.opacity = !busy && k.blocked ? '0.45' : '';
        say(b, busy ? t('rl_recycling.mission.in_use_stop_it_with', k.title) : k.blocked ? t('rl_recycling.mission.cannot_be_used', k.blocked) : t((tr) => `${k.title} (${(k.uses || []).join(' · ') || tr('rl_recycling.mission.uses_nothing')})${HINT[k.name] ? `\n${HINT[k.name]}` : ''}`), 'title');
      }
    }
    const held = Object.entries(s.resources || {});
    say(resources, t('rl_recycling.mission.resources_2', held.length ? held.map(([r, who]) => `${r} ← ${who}`).join(' · ') : t('rl_recycling.mission.all_free')));
  };
  btn(steps, t('rl_recycling.mission.stop_all'), async () => {
    const r = await host.rpc('recycle/stop', {}).catch((error) => ({ success: false, message: error.message }));
    setLevel(stepStatus, r.success ? t('rl_recycling.mission.asked_all_to_stop') : t('rl_recycling.common.stop_2', r.message), r.success ? 'warn' : 'bad');
  }, 'danger');
  host.registerTopic({ name: 'skills/status', kind: 2, qos: 'latched', source: t('rl_recycling.mission.mission') }).catch(() => {});
  host.onTopic('skills/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    render(s);
  }, { kind: 2, qos: 'latched' });

  const view = host.addView({ id: 'mission_marker', title: t('rl_recycling.mission.mission_markers') });
  // 탭 패널 자체에 display 를 주면 (인라인) 다른 탭에서도 보인다 → 안에 감싸는 상자를 둔다
  // 지도 (왼쪽, 남는 폭 전부) | 오른쪽 사이드바 (고정 폭, 따로 스크롤) — 지도를 가리지 않는다
  const root = element('div');
  root.style.cssText = 'display:flex;width:100%;height:100%;overflow:hidden;';
  view.panel.append(root);
  const mapBox = element('div');
  mapBox.style.cssText = 'position:relative;flex:1;min-width:0;';
  root.append(mapBox);
  const canvas = document.createElement('canvas');
  canvas.style.cssText = 'position:absolute;inset:0;width:100%;height:100%;display:block;cursor:grab;touch-action:none;';
  mapBox.append(canvas);
  const side = element('div');
  side.style.cssText = 'width:440px;flex:none;display:flex;flex-direction:column;border-left:1px solid #253042;background:#10151d;font-size:12px;';
  root.append(side);

  const css = (node, text) => { node.style.cssText += ';' + text; return node; };
  const section = (parent, title) => {
    const h = css(element('div', 'muted', title), 'font-size:11px;letter-spacing:0.04em;text-transform:uppercase;margin:12px 0 6px;');
    parent.append(h);
    return h;
  };
  const group = (parent) => { const g = css(element('div'), 'display:flex;flex-wrap:wrap;gap:6px;'); parent.append(g); return g; };

  // 위: 늘 보이는 도구 (스크롤 안 됨)
  const tools = css(element('div'), 'padding:10px 12px;border-bottom:1px solid #253042;');
  side.append(tools);
  const top = group(tools);
  btn(top, t('rl_recycling.mission.save_to_the_map'), async () => {
    const result = await host.rpc('markers/save', {}).catch((error) => ({ ok: false, error }));
    setLevel(status, result.ok ? t('rl_recycling.mission.saved_markers_yaml_of_the') : t('rl_recycling.mission.not_saved_load_a_map'), result.ok ? 'ok' : 'bad');
  }, 'primary');
  btn(top, t('rl_recycling.mission.fit_the_map'), () => { fit(); draw(); });
  btn(top, t('rl_recycling.mission.cancel'), () => stopPick(t('rl_recycling.mission.cancel')));
  section(tools, t('rl_recycling.mission.cells_gates'));
  const draw1 = group(tools);
  say(css(btn(draw1, t('rl_recycling.mission.cell_2'), () => startPick({ area: AREAS.cell })), `border-left:4px solid ${AREAS.cell.stroke};`), t('rl_recycling.mission.a_box_click_two_corners'), 'title');
  say(css(btn(draw1, t('rl_recycling.mission.gate_2'), () => startPick({ area: AREAS.gate })), `border-left:4px solid ${AREAS.gate.stroke};`), t('rl_recycling.mission.a_line_click_a_point'), 'title');
  section(tools, t('rl_recycling.mission.search_route_the_places_it'));
  const searchBar = group(tools);
  say(css(btn(searchBar, t('rl_recycling.mission.search_point'), () => startPick({ search: true })), 'border-left:4px solid #c38bff;'), t('rl_recycling.mission.click_the_place_then_where'), 'title');
  btn(searchBar, t('rl_recycling.mission.remove_the_last'), () => { const last = searchPoints().at(-1); if (last) void removeNames([last.name], last.name); });
  btn(searchBar, t('rl_recycling.mission.remove_all'), () => { const all = searchPoints().map((m) => m.name); if (all.length) void removeNames(all, t('rl_recycling.mission.search_route')); });
  say(btn(searchBar, t('rl_recycling.mission.show_the_route'), () => { showLayers('search_path', 'search_wp', 'search'); void goOrder(true); }), t('rl_recycling.mission.the_search_points_in_order'), 'title');
  say(btn(searchBar, t('rl_recycling.mission.drive_the_route'), () => goOrder(false), 'primary'), t('rl_recycling.mission.from_where_the_robot_is'), 'title');
  section(tools, t('rl_recycling.mission.driving_test_nav2'));
  const cellMove = group(tools);
  btn(cellMove, t('rl_recycling.common.stop'), () => { void host.rpc('nav/cancel').catch(() => {}); void host.rpc('nav_cell/cancel', {}).catch(() => {}); setLevel(status, t('rl_recycling.mission.nav2_stopped')); }, 'danger');
  say(btn(cellMove, t('rl_recycling.mission.set_a_goal'), () => startPick({ pose: TARGET })), t('rl_recycling.mission.click_the_place_on_the'), 'title');
  say(btn(cellMove, t('rl_recycling.mission.drive_the_cell_path'), () => goCells(), 'primary'), t('rl_recycling.mission.to_the_goal_the_middles'), 'title');
  say(btn(cellMove, t('rl_recycling.mission.path_to_a_goal'), () => startPick({ preview: true })), t('rl_recycling.mission.click_the_start_where_to'), 'title');
  say(btn(cellMove, t('rl_recycling.mission.delete'), () => { goalPreview = null; cellPlan = null; hiddenPlan = host.latest('plan'); draw(); }), t('rl_recycling.mission.clears_the_drawn_path_to'), 'title');
  const status = css(element('div', 'muted', t('rl_recycling.mission.choose_an_item_click_the')), 'margin-top:10px;line-height:1.4;');
  tools.append(status);
  // 범례: 지도 위 색이 무엇인지 — 누르면 그 층을 켜고 끈다 (주소의 mission_layers=-cell,… = 끈 층)
  const off = () => host.router.getSearchParams().getAll('mission_layers');
  const on = (layer) => !off().includes('-' + layer);
  const turn = (layer, value) => host.router.replaceUpsertSearchParam({ mission_layers: [...off().filter((item) => item !== '-' + layer), ...(value ? [] : ['-' + layer])] });
  const legendPaint = new Map();
  const showLayers = (...layers) => {  // 예상 경로를 직접 요청하면 그 층은 켠다 (꺼 둔 걸 잊으면 안 보인다)
    for (const layer of layers) { turn(layer, true); legendPaint.get(layer)?.(); }
  };
  const legend = css(element('div'), 'display:flex;flex-wrap:wrap;gap:4px 12px;margin-top:8px;font-size:11px;');
  for (const [layer, color, label, look] of [
    ['cell', AREAS.cell.stroke, t('rl_recycling.mission.cell'), 'box'], ['gate', AREAS.gate.stroke, t('rl_recycling.mission.gate'), 'line'], ['bin', 'rgba(92, 200, 120, 0.95)', t('rl_recycling.mission.bin'), 'box'],
    ['approach', '#ff8c42', t('rl_recycling.mission.in_front_of_a_bin'), 'arrow'], ['start', '#5cc8ff', t('rl_recycling.mission.robot_start'), 'arrow'], ['search', '#c38bff', t('rl_recycling.mission.search_point_2'), 'arrow'],
    ['search_path', 'rgba(80, 220, 140, 0.95)', t('rl_recycling.mission.expected_search_route_around_the'), 'line'], ['search_wp', '#ff7ab6', t('rl_recycling.mission.search_waypoints_search_points_and'), 'arrow'],
    ['goal_path', 'rgba(34, 211, 238, 0.95)', t('rl_recycling.mission.expected_path_to_a_goal'), 'line'], ['goal_wp', '#a5f3fc', t('rl_recycling.mission.goal_waypoints_both_ends_of'), 'arrow'],
    ['blocked', '#ff4d4d', t('rl_recycling.mission.blocked_part'), 'dash'], ['plan', '#ff3d00', t('rl_recycling.mission.last_nav2_path'), 'line'], [null, '#ffb02e', t('rl_recycling.mission.being_set'), 'dash'],
  ]) {
    const item = css(element('span', 'muted'), 'display:inline-flex;align-items:center;gap:5px;white-space:nowrap;');
    if (layer) {
      css(item, 'cursor:pointer;user-select:none;');
      say(item, t('rl_recycling.mission.press_to_show_or_hide'), 'title');
      const paint = () => { item.style.opacity = on(layer) ? '1' : '0.35'; item.style.textDecoration = on(layer) ? '' : 'line-through'; };
      item.addEventListener('click', () => {
        turn(layer, !on(layer));
        paint();
        draw();
      });
      paint();
      legendPaint.set(layer, paint);
    }
    const sw = css(element('span'), look === 'box' ? `width:12px;height:9px;border:2px solid ${color};`
      : look === 'dash' ? `width:16px;border-top:2px dashed ${color};`
      : look === 'arrow' ? `width:9px;height:9px;border-radius:50%;background:${color};box-shadow:7px 0 0 -3px ${color};margin-right:6px;`
      : `width:16px;height:3px;background:${color};`);
    item.append(sw, element('span', '', label));
    legend.append(item);
  }
  tools.append(legend);

  // 아래: 목록 (스크롤)
  const list = css(element('div'), 'flex:1;min-height:0;overflow-y:auto;padding:0 12px 12px;');
  side.append(list);
  // 한 줄 = [항목 버튼] 이름 (저장되는 name) · 자리 / 둘째 줄 kind·tag·category — [×]
  const row = (parent, label, title, onPick, onRemove, color) => {  // color: 지도 위 색 (왼쪽 띠)
    const r = css(element('div'), 'display:grid;grid-template-columns:110px 1fr auto;column-gap:8px;align-items:center;padding:5px 0;border-bottom:1px solid #1a2230;');
    if (color) css(r, `border-left:4px solid ${color};padding-left:6px;`);
    parent.append(r);
    let pick = null;
    if (label) {
      pick = btn(r, label, onPick);
      say(pick, title, 'title');
      css(pick, 'width:100%;text-align:left;overflow:hidden;text-overflow:ellipsis;');
    } else {
      r.style.gridTemplateColumns = '1fr auto';
    }
    const text = css(element('div'), 'min-width:0;');
    const line1 = css(element('div'), 'display:flex;justify-content:space-between;gap:8px;font-family:ui-monospace,monospace;');
    const name = css(element('span', 'muted', '-'), 'white-space:nowrap;flex:none;');
    const where = css(element('span', 'muted', ''), 'white-space:nowrap;overflow:hidden;text-overflow:ellipsis;min-width:0;');
    line1.append(name, where);
    const line2 = css(element('div', 'muted', ''), 'font-family:ui-monospace,monospace;font-size:11px;opacity:0.75;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;');
    text.append(line1, line2);
    r.append(text);
    const del = btn(r, '×', onRemove, 'danger');
    say(del, t('rl_recycling.mission.delete'), 'title');
    css(del, 'padding:1px 8px;');
    return { name, where, line2 };
  };
  const rowsOf = new Map();
  section(list, t('rl_recycling.mission.bins_places'));
  for (const bin of BINS) {
    rowsOf.set(bin.tag, row(list, t('rl_recycling.mission.bin_2', bin.label), t('rl_recycling.mission.press_then_click_two_corners'), () => startPick({ bin }), () => removeNames([zoneName(bin)], t('rl_recycling.mission.bin_3', bin.label)), 'rgba(92, 200, 120, 0.95)'));
    const pose = POSES.find((p) => p.key === `a${bin.tag}`);
    rowsOf.set(pose.key, row(list, t('rl_recycling.mission.in_front_of_the_bin', bin.label), t('rl_recycling.mission.where_nav2_drives_to_press'), () => startPick({ pose }), () => removePose(pose), pose.color));
  }
  const startPose = POSES.find((p) => p.key === 'start');
  rowsOf.set('start', row(list, startPose.label, t('rl_recycling.mission.press_click_the_place_on'), () => startPick({ pose: startPose }), () => removePose(startPose), startPose.color));
  const areaTitle = section(list, t('rl_recycling.mission.cells_gates'));
  const areaBox = element('div');
  list.append(areaBox);
  const fill = (key, [name, kind, tags, category, where], level) => {
    const r = rowsOf.get(key);
    setLevel(r.name, name, level);
    setLevel(r.where, where, level);
    r.line2.textContent = [`kind=${kind}`, tags, category && category !== '-' ? `category=${category}` : ''].filter(Boolean).join(' · ');
  };

  // 지도: 끌기 = 이동 · 휠 = 확대
  const ctx = canvas.getContext('2d');
  const cam = { x: 0, y: 0, scale: 80, fitted: false };  // 화면 가운데의 지도 좌표 · px/m
  let zones = [];
  let markers = [];
  let picking = null;
  let cellTarget = null;  // 찍은 셀 이동 목표 {x, y, yaw}
  let cellPlan = null;    // nav_cell/plan 답 {cells, gates, waypoints}
  let searchPreview = null;  // 탐색 예상 경로: nav_cell/preview {poses} 답 {start, cells, gates, waypoints, path}
  let goalPreview = null;    // 목표 예상 경로: nav_cell/preview {start, goal} 답  // { bin | pose, first }
  let hover = null;
  let hiddenPlan = null;  // [지우기] 한 Nav2 plan · 예상 경로 계산이 낸 plan
  let previewQuietUntil = 0;  // 이때까지 오는 plan 은 예상 경로 계산 것
  let image = null;
  let imageOf = null;
  const toScreen = (x, y) => ({ x: canvas.width / 2 + (x - cam.x) * cam.scale, y: canvas.height / 2 - (y - cam.y) * cam.scale });
  const toWorld = (sx, sy) => ({ x: cam.x + (sx - canvas.width / 2) / cam.scale, y: cam.y - (sy - canvas.height / 2) / cam.scale });

  function gridImage(grid) {
    if (imageOf === grid) return image;
    const c = document.createElement('canvas');
    c.width = grid.width; c.height = grid.height;
    const g = c.getContext('2d');
    const data = g.createImageData(grid.width, grid.height);
    for (let i = 0; i < grid.width * grid.height; ++i) {
      const v = grid.data[i];
      data.data.set(v < 0 ? [0, 0, 0, 0] : v >= 65 ? [28, 34, 44, 255] : [150, 160, 172, 255], i * 4);
    }
    g.putImageData(data, 0, 0);
    imageOf = grid; image = c;
    return c;
  }
  function fit() {
    const grid = host.latest('map');
    if (!grid || !grid.width || !canvas.width) return;
    const w = grid.width * grid.resolution;
    const h = grid.height * grid.resolution;
    cam.x = grid.origin.position.x + w / 2;
    cam.y = grid.origin.position.y + h / 2;
    cam.scale = Math.max(10, 0.9 * Math.min(canvas.width / w, canvas.height / h));
    cam.fitted = true;
  }
  function arrow(p, yaw, color, label) {
    const s = toScreen(p.x, p.y);
    const len = Math.max(18, 0.3 * cam.scale);
    const e = { x: s.x + Math.cos(yaw) * len, y: s.y - Math.sin(yaw) * len };
    ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 3;
    ctx.beginPath(); ctx.arc(s.x, s.y, 6, 0, Math.PI * 2); ctx.fill();
    ctx.beginPath(); ctx.moveTo(s.x, s.y); ctx.lineTo(e.x, e.y); ctx.stroke();
    const head = 8;
    const a = Math.atan2(e.y - s.y, e.x - s.x);
    ctx.beginPath(); ctx.moveTo(e.x, e.y);
    ctx.lineTo(e.x - head * Math.cos(a - 0.5), e.y - head * Math.sin(a - 0.5));
    ctx.lineTo(e.x - head * Math.cos(a + 0.5), e.y - head * Math.sin(a + 0.5));
    ctx.closePath(); ctx.fill();
    if (label) { ctx.font = '13px sans-serif'; ctx.fillText(tr(label), s.x + 8, s.y + 18); }
  }
  function draw() {
    const rect = canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return;  // 탭이 안 보일 때
    if (canvas.width !== Math.round(rect.width) || canvas.height !== Math.round(rect.height)) {
      canvas.width = Math.round(rect.width); canvas.height = Math.round(rect.height);
    }
    ctx.fillStyle = '#0b0e13';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    const grid = host.latest('map');
    if (grid && grid.width) {
      if (!cam.fitted) fit();
      const o = toScreen(grid.origin.position.x, grid.origin.position.y);
      ctx.save();
      ctx.translate(o.x, o.y);
      ctx.scale(cam.scale, -cam.scale);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(gridImage(grid), 0, 0, grid.width * grid.resolution, grid.height * grid.resolution);
      ctx.restore();
    } else {
      ctx.fillStyle = '#8a94a6';
      ctx.font = '14px sans-serif';
      ctx.fillText(tr('rl_recycling.mission.no_map_load_one_in'), 16, 24);
    }
    for (const zone of zones) {
      if (!on(zone.kind)) continue;
      if (zone.kind === 'gate' && zone.shape === 'path' && zone.polygon?.length >= 2) {  // 게이트 선: 두 점 + 선
        const [a, b] = [zone.polygon[0], zone.polygon[zone.polygon.length - 1]].map((p) => toScreen(p.x, p.y));
        ctx.strokeStyle = AREAS.gate.stroke;
        ctx.lineWidth = 3;
        ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
        ctx.fillStyle = AREAS.gate.stroke;
        for (const s of [a, b]) { ctx.beginPath(); ctx.arc(s.x, s.y, 5, 0, Math.PI * 2); ctx.fill(); }
        ctx.font = '12px sans-serif';
        ctx.fillText(zone.name, (a.x + b.x) / 2 + 6, (a.y + b.y) / 2 - 6);
        continue;
      }
      const area = AREAS[zone.kind];
      if (!area || zone.shape !== 'box') continue;
      const p = zone.pose.position;
      const a = toScreen(p.x - zone.size.x / 2, p.y + zone.size.y / 2);
      ctx.fillStyle = area.fill;
      ctx.fillRect(a.x, a.y, zone.size.x * cam.scale, zone.size.y * cam.scale);
      ctx.strokeStyle = area.stroke;
      ctx.lineWidth = zone.kind === 'cell' ? 3 : 2;
      ctx.strokeRect(a.x, a.y, zone.size.x * cam.scale, zone.size.y * cam.scale);
      ctx.fillStyle = area.stroke;
      ctx.font = '12px sans-serif';
      ctx.fillText(zone.name, a.x + 4, a.y + (zone.kind === 'cell' ? 14 : -4));
    }
    for (const zone of zones) {
      if (zone.kind !== 'bin' || !on('bin')) continue;
      const p = zone.pose.position;
      const a = toScreen(p.x - zone.size.x / 2, p.y + zone.size.y / 2);
      const w = zone.size.x * cam.scale;
      const h = zone.size.y * cam.scale;
      ctx.fillStyle = 'rgba(92, 200, 120, 0.25)';
      ctx.fillRect(a.x, a.y, w, h);
      ctx.strokeStyle = 'rgba(92, 200, 120, 0.95)';
      ctx.lineWidth = 2;
      ctx.strokeRect(a.x, a.y, w, h);
      ctx.fillStyle = '#e8edf5';
      ctx.font = '13px sans-serif';
      const bin = BINS.find((b) => zoneName(b) === zone.name);
      ctx.fillText(zone.name, a.x + 4, a.y + 16);
      ctx.fillText(`tag=${zone.properties?.tag} ${zone.properties?.category}${bin ? ` (${tr(bin.label)})` : ''}`, a.x + 4, a.y + 32);
    }
    // Nav2 경로 ([경로]·[가기] 뒤 plan 토픽)
    {  // 탐색 경로: 탐색 점을 번호 순으로 잇고, 점마다 번호 · 바라볼 쪽
      const points = on('search') ? searchPoints() : [];
      if (points.length > 1) {
        ctx.strokeStyle = 'rgba(195, 139, 255, 0.7)';
        ctx.lineWidth = 2;
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        points.forEach((m, i) => { const s = toScreen(m.pose.position.x, m.pose.position.y); if (i) ctx.lineTo(s.x, s.y); else ctx.moveTo(s.x, s.y); });
        ctx.stroke();
        ctx.setLineDash([]);
      }
      points.forEach((m, i) => arrow(m.pose.position, yawOf(m.pose.orientation), '#c38bff', String(i + 1)));
    }
    // 예상 경로 둘: 탐색 (탐색 점을 도는 길) · 목표 (내가 찍은 시작 → 끝). 각각 bt_navigator 진짜 경로 (선) + 보낸 웨이포인트 (화살표) + 막힌 구간 (빨강 점선)
    for (const [r, pathLayer, wpLayer, pathColor, wpColor] of [
      [searchPreview, 'search_path', 'search_wp', 'rgba(80, 220, 140, 0.95)', '#ff7ab6'],
      [goalPreview, 'goal_path', 'goal_wp', 'rgba(34, 211, 238, 0.95)', '#a5f3fc'],
    ]) {
      if (!r) continue;
      const pts = [r.start, ...r.waypoints];
      if (r.path?.length && on(pathLayer)) {
        ctx.strokeStyle = pathColor;
        ctx.lineWidth = 3;
        ctx.beginPath();
        r.path.forEach(([x, y], i) => { const s = toScreen(x, y); if (i) ctx.lineTo(s.x, s.y); else ctx.moveTo(s.x, s.y); });
        ctx.stroke();
      }
      if (r.blocked && on('blocked')) {
        const a = toScreen(pts[r.blocked.from + 1].x, pts[r.blocked.from + 1].y), b = toScreen(pts[r.blocked.to + 1].x, pts[r.blocked.to + 1].y);
        ctx.setLineDash([6, 5]);
        ctx.strokeStyle = '#ff4d4d';
        ctx.lineWidth = 3;
        ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = '#ff4d4d';
        ctx.font = 'bold 12px sans-serif';
        ctx.fillText(tr('rl_recycling.common.blocked'), (a.x + b.x) / 2 + 6, (a.y + b.y) / 2 - 6);
      }
      if (on(wpLayer)) {
        arrow(r.start, r.start.yaw, wpColor, t('rl_recycling.mission.start'));
        r.waypoints.forEach((p, i) => arrow(p, p.yaw, wpColor, `${i + 1} ${p.name || ''}`));
      }
    }
    if (cellPlan && on('goal_wp')) {  // nav_cell_planner 웨이포인트 (게이트 가운데들 → 목표): 로봇 자리부터 점선
      const robot = host.robotPose?.();
      const pts = [...(robot ? [{ x: robot.x, y: robot.y }] : []), ...cellPlan.waypoints];
      ctx.setLineDash([8, 5]);
      ctx.strokeStyle = '#ff7ab6';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      pts.forEach((p, i) => { const s = toScreen(p.x, p.y); if (i) ctx.lineTo(s.x, s.y); else ctx.moveTo(s.x, s.y); });
      ctx.stroke();
      ctx.setLineDash([]);
      cellPlan.waypoints.forEach((p, i) => arrow(p, p.yaw, '#ff7ab6', i + 1 === cellPlan.waypoints.length ? t('rl_recycling.mission.goal') : String(i + 1)));
    }
    const plan = host.latest('plan');  // Nav2 planner 가 마지막으로 낸 경로 (주황빨강 — 지도 화면 Plan 과 같은 색) — [지우기] 뒤 새로 올 때까지 숨김
    if (plan?.poses?.length && plan !== hiddenPlan && on('plan')) {
      ctx.beginPath();
      plan.poses.forEach((pose, i) => {
        const s = toScreen(pose.pose.position.x, pose.pose.position.y);
        if (i) ctx.lineTo(s.x, s.y); else ctx.moveTo(s.x, s.y);
      });
      ctx.strokeStyle = '#ff3d00';
      ctx.lineWidth = 2;
      ctx.stroke();
    }
    {  // 로봇 중심 (base_link = 두 바퀴 축 가운데 · 제자리 회전 중심) — 몸통 상자 가운데는 6.4 cm 뒤
      const robot = host.robotPose?.();
      if (robot) {
        const s = toScreen(robot.x, robot.y);
        ctx.fillStyle = '#ffeb3b';
        ctx.strokeStyle = '#000';
        ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.arc(s.x, s.y, 4, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
        ctx.font = 'bold 11px sans-serif';
        ctx.fillText('base_link', s.x + 6, s.y - 6);
      }
    }
    for (const pose of POSES) {
      const m = pose.find(markers);
      if (m && on(pose.key === 'start' ? 'start' : 'approach')) arrow(m.pose.position, yawOf(m.pose.orientation), pose.color, `${m.name}`);
    }
    if (picking?.start) arrow(picking.start, picking.start.yaw, '#ffb02e', t('rl_recycling.mission.start'));  // 예상 경로: 찍어 둔 시작
    if (picking?.first) {
      const s = toScreen(picking.first.x, picking.first.y);
      if ((picking.pose || picking.preview || picking.search) && hover) {
        arrow(picking.first, Math.atan2(hover.y - picking.first.y, hover.x - picking.first.x), '#ffb02e', '');
      } else {
        ctx.fillStyle = '#ffb02e';
        ctx.beginPath(); ctx.arc(s.x, s.y, 5, 0, Math.PI * 2); ctx.fill();
        if (hover) {
          const e = toScreen(hover.x, hover.y);
          ctx.setLineDash([6, 4]);
          ctx.strokeStyle = '#ffb02e';
          if (picking.area === AREAS.gate) {  // 게이트 = 선
            ctx.lineWidth = 3;
            ctx.beginPath(); ctx.moveTo(s.x, s.y); ctx.lineTo(e.x, e.y); ctx.stroke();
          } else ctx.strokeRect(Math.min(s.x, e.x), Math.min(s.y, e.y), Math.abs(e.x - s.x), Math.abs(e.y - s.y));
          ctx.setLineDash([]);
        }
      }
    }
  }

  let drag = null;
  let moved = false;  // 사용자가 끌거나 확대했으면 크기가 바뀌어도 맞추지 않는다
  canvas.addEventListener('pointerdown', (event) => {
    if (event.button !== 0) return;  // 왼쪽만
    canvas.setPointerCapture(event.pointerId);
    drag = { x: event.offsetX, y: event.offsetY, moved: false };
  });
  canvas.addEventListener('pointermove', (event) => {
    hover = toWorld(event.offsetX, event.offsetY);
    if (drag) {
      const dx = event.offsetX - drag.x;
      const dy = event.offsetY - drag.y;
      if (Math.abs(dx) + Math.abs(dy) > 3) drag.moved = true;
      if (drag.moved) {
        moved = true;
        cam.x -= dx / cam.scale; cam.y += dy / cam.scale;
        drag.x = event.offsetX; drag.y = event.offsetY;
      }
    }
    draw();
  });
  canvas.addEventListener('pointerup', (event) => {
    const click = drag && !drag.moved;
    drag = null;
    if (!click || !picking) return;
    const world = toWorld(event.offsetX, event.offsetY);
    if (picking.preview) {  // 시작 자리 → 시작 방향 → 끝 자리 → 끝 방향 (탐색 점 찍듯이)
      if (!picking.first) {
        picking.first = world;
        setLevel(status, picking.start ? t('rl_recycling.mission.path_to_a_goal_click') : t('rl_recycling.mission.path_to_a_goal_click_2'), 'warn');
      } else {
        const pose = { x: picking.first.x, y: picking.first.y, yaw: Math.atan2(world.y - picking.first.y, world.x - picking.first.x) };
        picking.first = null;
        if (!picking.start) {
          picking.start = pose;
          setLevel(status, t('rl_recycling.mission.path_to_a_goal_click_3'), 'warn');
        } else {
          void previewCells(picking.start, pose);
          stopPick();
        }
      }
      draw();
      return;
    }
    if (picking.search && picking.first) {  // 탐색 점: 자리 → 바라볼 쪽, 저장하고 다음 점을 이어 찍는다
      void saveSearch(picking.first, Math.atan2(world.y - picking.first.y, world.x - picking.first.x));
      picking.first = null;
      setLevel(status, t('rl_recycling.mission.search_point_click_the_next'), 'warn');
      draw();
      return;
    }
    if (!picking.first) {
      picking.first = world;
      setLevel(status, picking.search ? t('rl_recycling.mission.search_point_click_where_to') : picking.area ? (picking.area === AREAS.gate ? t('rl_recycling.mission.gate_click_the_end_point') : t('rl_recycling.mission.click_the_opposite_corner', picking.area.label)) : picking.bin ? t('rl_recycling.mission.bin_click_the_opposite_corner', picking.bin.label) : t('rl_recycling.mission.click_where_to_look', picking.pose.label), 'warn');
    } else {
      if (picking.area) void saveArea(picking.area, picking.first, world);
      else if (picking.bin) void saveZone(picking.bin, picking.first, world);
      else if (picking.pose === TARGET) void planCells({ x: picking.first.x, y: picking.first.y, yaw: Math.atan2(world.y - picking.first.y, world.x - picking.first.x) });
      else void savePose(picking.pose, picking.first, Math.atan2(world.y - picking.first.y, world.x - picking.first.x));
      stopPick();
    }
    draw();
  });
  canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    moved = true;
    const before = toWorld(event.offsetX, event.offsetY);
    cam.scale = Math.min(2000, Math.max(5, cam.scale * Math.exp(-event.deltaY * 0.0015)));
    const after = toWorld(event.offsetX, event.offsetY);
    cam.x += before.x - after.x; cam.y += before.y - after.y;
    draw();
  }, { passive: false });
  new ResizeObserver(() => { if (!moved) cam.fitted = false; draw(); }).observe(canvas);  // 처음 보일 때 (크기가 정해질 때) 지도에 맞춘다
  host.onTopic('map', () => draw());
  host.app.observeMessage('viz:lang-changed').subscribe(() => draw());  // 캔버스의 글
  host.onTopic('plan', () => {
    if (Date.now() < previewQuietUntil) hiddenPlan = host.latest('plan');  // 예상 경로 계산이 낸 plan 은 로봇 경로가 아니다
    draw();
  });

  function startPick(what) {
    picking = { ...what, first: null };
    canvas.style.cursor = 'crosshair';
    setLevel(status, what.search ? t('rl_recycling.mission.search_point_click_the_place', searchPoints().length + 1) : what.preview ? t('rl_recycling.mission.path_to_a_goal_click_4') : what.area ? (what.area === AREAS.gate ? t('rl_recycling.mission.gate_click_the_first_point') : t('rl_recycling.mission.click_the_first_corner_on', what.area.label)) : what.bin ? t('rl_recycling.mission.bin_click_the_first_corner', what.bin.label) : t('rl_recycling.mission.click_the_place_on_the_2', what.pose.label), 'warn');
    draw();
  }
  function stopPick(message) {
    picking = null;
    canvas.style.cursor = 'grab';
    if (message) setLevel(status, message);
    draw();
  }
  const reply = (result, ok) => setLevel(status, result.ok ? ok : t('rl_recycling.mission.failed', result.error?.message || ''), result.ok ? 'ok' : 'bad');
  async function saveZone(bin, a, b) {
    const zone = {
      name: zoneName(bin), kind: 'bin', shape: 'box',
      pose: { position: { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, z: BIN_HEIGHT / 2 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
      size: { x: Math.abs(b.x - a.x), y: Math.abs(b.y - a.y), z: BIN_HEIGHT },
      properties: { tag: String(bin.tag), category: bin.category },
    };
    reply(await host.rpc('markers/upsert', { zones: [zone] }).catch((error) => ({ ok: false, error })), t('rl_recycling.mission.is_set_press_save_to', zone.name));
  }
  async function savePose(pose, p, yaw) {
    const old = pose.find(markers);
    const marker = {
      name: old?.name || pose.name, kind: old?.kind || pose.kind,
      pose: { position: { x: p.x, y: p.y, z: 0 }, orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } },
      scale: { x: 0, y: 0, z: 0 }, properties: { ...(old?.properties || {}), ...pose.properties },
    };
    reply(await host.rpc('markers/upsert', { markers: [marker] }).catch((error) => ({ ok: false, error })), t('rl_recycling.mission.is_set_press_save_to', marker.name));
  }
  async function saveArea(area, a, b) {
    const used = new Set(zones.map((z) => z.name));
    let n = 1;
    while (used.has(`${area.kind}_${n}`)) ++n;
    const zone = area === AREAS.gate ? {  // 게이트 = 선 (두 점)
      name: `gate_${n}`, kind: 'gate', shape: 'path',
      pose: { position: { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
      size: { x: 0, y: 0, z: 0 }, polygon: [{ x: a.x, y: a.y }, { x: b.x, y: b.y }], properties: {},
    } : {
      name: `${area.kind}_${n}`, kind: area.kind, shape: 'box',
      pose: { position: { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
      size: { x: Math.abs(b.x - a.x), y: Math.abs(b.y - a.y), z: 0 }, properties: {},
    };
    reply(await host.rpc('markers/upsert', { zones: [zone] }).catch((error) => ({ ok: false, error })), t('rl_recycling.mission.is_set_press_save_to', zone.name));
  }
  const cells = () => zones.filter((z) => z.kind === 'cell' && z.shape === 'box');
  // 탐색 경로 = 마커 search_1, search_2, … (kind search, 자리 + 바라볼 쪽) 번호 순 — mission 이 이 순서로 돈다
  const searchNo = (m) => Number(m.name.slice(7));
  const searchPoints = () => markers.filter((m) => m.kind === 'search' && /^search_\d+$/.test(m.name)).sort((a, b) => searchNo(a) - searchNo(b));
  async function saveSearch(p, yaw) {
    const n = Math.max(0, ...searchPoints().map(searchNo)) + 1;
    const marker = {
      name: `search_${n}`, kind: 'search',
      pose: { position: { x: p.x, y: p.y, z: 0 }, orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } },
      scale: { x: 0, y: 0, z: 0 }, properties: { role: 'search' },
    };
    reply(await host.rpc('markers/upsert', { markers: [marker] }).catch((error) => ({ ok: false, error })), t('rl_recycling.mission.search_point_click_the_next_2', n));
  }
  // 보기 = 1번에서 시작한 예상 경로 (nav_cell/preview), 가기 = 지금 로봇에서 (nav_cell/goto)
  async function goOrder(preview) {
    const poses = searchPoints().map((m) => ({ x: m.pose.position.x, y: m.pose.position.y, yaw: yawOf(m.pose.orientation) }));
    if (!poses.length) { setLevel(status, t('rl_recycling.mission.no_search_points_add_them'), 'warn'); return; }
    if (preview) previewQuietUntil = Date.now() + 60000;
    const r = await host.rpc(preview ? 'nav_cell/preview' : 'nav_cell/goto', { poses }).catch((error) => ({ ok: false, error: error.message }));
    if (preview) previewQuietUntil = Date.now() + 1500;  // 늦게 오는 plan 까지
    if (preview) {
      searchPreview = r.ok ? { ...r, start: poses[0] } : null;
      previewStatus(r, t('rl_recycling.mission.search_route_places', poses.length));
      draw();
      return;
    }
    setLevel(status, !r.ok ? t('rl_recycling.mission.search_route_failed', r.error) : r.accepted ? t('rl_recycling.mission.driving_the_search_route_places', poses.length) : t('rl_recycling.mission.bt_navigator_refused_it'), r.ok && r.accepted ? 'ok' : 'bad');
  }
  // 셀 이동 (nav_cell_planner): 목표 → 지나는 셀·게이트 · 웨이포인트. 가기는 노드가 navigate_through_poses 로 보낸다
  async function planCells(target) {
    cellTarget = target;
    const r = await host.rpc('nav_cell/plan', target).catch((error) => ({ ok: false, error: error.message }));
    cellPlan = r.ok ? r : null;
    setLevel(status, r.ok ? t((tr) => `${tr('rl_recycling.mission.cell_path', r.cells.join(' → '))}${r.gates.length ? ` (${tr('rl_recycling.mission.gates', r.gates.join(', '))})` : ''} · [${tr('rl_recycling.mission.drive_the_cell_path')}]`) : t('rl_recycling.mission.cell_path_failed', r.error), r.ok ? 'ok' : 'bad');
    draw();
  }
  // 예상 경로: 시작 → 끝 (시작은 끝을 바라보고, 끝은 들어온 방향 그대로)
  async function previewCells(start, goal) {
    showLayers('goal_path', 'goal_wp');
    setLevel(status, t('rl_recycling.mission.finding_the_path'), 'warn');
    previewQuietUntil = Date.now() + 60000;
    const r = await host.rpc('nav_cell/preview', { start, goal }).catch((error) => ({ ok: false, error: error.message }));
    previewQuietUntil = Date.now() + 1500;  // 늦게 오는 plan 까지
    goalPreview = r.ok ? { ...r, start } : null;
    previewStatus(r, t('rl_recycling.mission.cells', r.cells?.join(' → ')));
    draw();
  }
  // 예상 경로 결과 한 줄: bt_navigator 경로 길이 · 웨이포인트 수, 막혔으면 어느 구간에서 왜
  function previewStatus(r, what) {
    if (!r.ok) { setLevel(status, t('rl_recycling.mission.path_preview_failed', r.error), 'bad'); return; }
    const length = (r.path || []).reduce((sum, p, i, all) => (i ? sum + Math.hypot(p[0] - all[i - 1][0], p[1] - all[i - 1][1]) : 0), 0);
    setLevel(status, r.blocked ? t((tr) => `${tr(what)} · ${tr('rl_recycling.mission.blocked_red_dashes_make_the', r.path_error)}`) : t((tr) => `${tr(what)} · ${tr('rl_recycling.mission.waypoints_path_of_bt_navigator', r.waypoints.length, length.toFixed(2))}`), r.blocked ? 'bad' : 'ok');
  }
  async function goCells() {
    if (!cellTarget) { setLevel(status, t('rl_recycling.mission.set_a_goal_first_with'), 'warn'); return; }
    const r = await host.rpc('nav_cell/goto', cellTarget).catch((error) => ({ ok: false, error: error.message }));
    if (r.ok) cellPlan = r;
    setLevel(status, r.ok ? (r.accepted ? t('rl_recycling.mission.driving_the_cell_path', r.cells.join(' → ')) : t('rl_recycling.mission.nav2_refused_it')) : t('rl_recycling.mission.cell_path_failed', r.error), r.ok && r.accepted ? 'ok' : 'bad');
    draw();
  }
  async function removeNames(names, label) {
    reply(await host.rpc('markers/remove', { names }).catch(() => ({ ok: false })), t('rl_recycling.mission.is_removed_press_save_to', label));
  }
  function removePose(pose) {
    const m = pose.find(markers);
    if (!m) { setLevel(status, t('rl_recycling.mission.not_there', pose.label), 'warn'); return; }
    void removeNames([m.name], m.name);
  }
  const refresh = (message) => {
    zones = message.zones || [];
    markers = message.markers || [];
    for (const bin of BINS) {
      const zone = zones.find((z) => z.name === zoneName(bin));
      if (!zone) { fill(bin.tag, [zoneName(bin), 'bin', `tag=${bin.tag}`, bin.category, t('rl_recycling.mission.not_set')], 'warn'); continue; }
      const p = zone.pose.position;
      fill(bin.tag, [zone.name, zone.kind, `tag=${zone.properties?.tag}`, zone.properties?.category, `(${p.x.toFixed(2)}, ${p.y.toFixed(2)}) ${zone.size.x.toFixed(2)}×${zone.size.y.toFixed(2)} m`], 'ok');
    }
    for (const pose of POSES) {
      const m = pose.find(markers);
      const props = m?.properties || pose.properties;
      const key = props.tag ? `role=${props.role} tag=${props.tag}` : `role=${props.role}`;
      if (!m) { fill(pose.key, [pose.name, pose.kind, key, props.category || '-', t('rl_recycling.mission.not_set')], 'warn'); continue; }
      const p = m.pose.position;
      fill(pose.key, [m.name, m.kind, key, props.category || '-', `(${p.x.toFixed(2)}, ${p.y.toFixed(2)}) ${deg(yawOf(m.pose.orientation))}°`], 'ok');
    }
    areaBox.replaceChildren();
    const areas = zones.filter((z) => AREAS[z.kind]).sort((a, b) => a.kind.localeCompare(b.kind) || a.name.localeCompare(b.name, undefined, { numeric: true }));
    say(areaTitle, t('rl_recycling.mission.cells_gates_2', areas.filter((z) => z.kind === 'cell').length, areas.filter((z) => z.kind === 'gate').length));
    for (const zone of areas) {
      const p = zone.pose.position;
      const r = row(areaBox, null, '', null, () => removeNames([zone.name], zone.name), AREAS[zone.kind].stroke);
      setLevel(r.name, zone.name, 'ok');
      setLevel(r.where, `(${p.x.toFixed(2)}, ${p.y.toFixed(2)}) ${zone.size.x.toFixed(2)}×${zone.size.y.toFixed(2)} m`, 'ok');
      r.line2.textContent = `kind=${zone.kind}`;
    }
    if (!areas.length) areaBox.append(element('div', 'muted', t('rl_recycling.mission.none_add_them_with_cell')));
    for (const m of searchPoints()) {  // 탐색 점
      const r = row(areaBox, null, '', null, () => removeNames([m.name], m.name), '#c38bff');
      setLevel(r.name, t('rl_recycling.mission.search', searchNo(m)), 'ok');
      setLevel(r.where, `(${m.pose.position.x.toFixed(2)}, ${m.pose.position.y.toFixed(2)}) · ${(yawOf(m.pose.orientation) * 180 / Math.PI).toFixed(0)}°`, 'ok');
      r.line2.textContent = `${m.name} · kind=search`;
    }
    draw();
  };
  refresh({ zones: [], markers: [] });  // 토픽 전에 빈 칸 — 등록 뒤에 부르면 바로 받은 (latched) 값을 지운다
  // 탐색 경로는 늘 bt_navigator 예상 경로로: 탐색 점·셀·게이트가 바뀌면 다시 뽑는다
  let routeKey = '';
  let routeTimer = 0;
  host.onTopic('map_markers', (message) => {
    if (!message) return;
    refresh(message);
    const key = JSON.stringify([searchPoints().map((m) => m.pose), zones.filter((z) => AREAS[z.kind]).map((z) => [z.name, z.pose, z.size, z.polygon])]);
    if (key === routeKey || !searchPoints().length || picking?.preview) return;
    routeKey = key;
    clearTimeout(routeTimer);
    routeTimer = setTimeout(() => void goOrder(true), 400);  // 점을 이어 찍는 동안 몰아서 한 번
  });
}
