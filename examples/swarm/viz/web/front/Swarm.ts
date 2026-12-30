// <swarm-console>: 떼의 관제 화면. 보기는 조장이 0.1 초마다 말하는 실제 자리 (swarm/command) 다
//   위: 조장 · 전체 숫자 · 모두 정지   왼쪽: 드론마다의 상태 (나쁜 것이 위)   가운데: 3D 마당과 쇼의 시간표
//   오른쪽: 명령 · 쇼 (Show.ts) · 기록 (보낸 명령의 JSON 까지)
//   보내는 것: swarm/order (명령 · 멈춤 · 이어 하기), swarm/check (날리지 않고 계산만)
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody } from '@dooboostore/simple-web-component';
import { say, t, tr, type Said } from 'srf-viz/i18n';
import { button, element } from 'srf-viz/util';
import { Field, FENCE, LEADER_COLORS, leaderColor, type Drone, type State } from './Field.ts';
import { picture, type Picture } from './pictures.ts';
import { Show, SAFE, drawingPage, round, showPage, timeline, type Flight, type Order, type Scene } from './Show.ts';
import { STYLE } from './style.ts';

const TOUCH = 0.35;  // m: 몸이 닿기 직전 (반지름 0.16)
const LEVELS = ['✓', '!', '✕'];
const LOW = .3, EMPTY = .15;  // 남은 배터리
const PAGES = ['orders', 'mine', 'draw', 'log', 'fleet'] as const;
const VIEWS = ['slant', 'audience', 'top'] as const, LAYERS = ['trails', 'goals', 'homes', 'squads', 'names'] as const;
const LAYERS_OFF = ['names'];
// 명령 단추: [이름, 그림, 열쇠]
const FLYING = [['move', '➜', 'M'], ['patrol', '⇄', 'P'], ['stop', '■', 'S'], ['home', '⌂', 'H'], ['up', '▲', 'R'], ['down', '▼', 'F'], ['land', '⤓', 'L']];
const FORMATION = [['grid', '▦', 'G'], ['sphere', '●', 'O'], ['geese', '∧', 'V']];
const PICTURES: [Picture, string][] = [['heart', '♥'], ['star', '★'], ['smile', '☺'], ['rocket', '▲'], ['ring', '◯'], ['wave', '≈'], ['tree', '🎄'], ['santa', '🎅'], ['rudolph', '🦌'], ['gift', '🎁']];

const card = (list: string[][]) => `<div class="sw-grid">${list.map(([name, icon, key]) => `<button type="button" data-press="${name}" data-needs>${icon}<span>${t(`swarm.order.${name}`)}</span>${key ? `<kbd>${key}</kbd>` : ''}</button>`).join('')}</div>`;
const tile = (name: string) => `<div class="sw-tile" data-tile="${name}"><small>${t(`swarm.top.${name}`)}</small><b class="sw-num">–</b></div>`;

interface Unit { p?: number[]; goal?: number[] | null; home?: number[]; age?: number; light?: number[] | null; led?: number[] | null; battery?: number | null; voltage?: number | null }
interface Command { leader: string; units?: Record<string, Unit> }
interface Told { kind: string; count?: number; text?: string; leader: string; level: string }

export type SwarmHost = SrfViz.Host & { sendString(topic: string, text: string): void };
export interface SwarmConsole extends HTMLElement { host: SwarmHost }

export default (w: Window) => {
  const tagName = 'swarm-console';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class SwarmConsoleImpl extends w.HTMLElement implements SwarmConsole {
    host!: SwarmHost;
    private press: Record<string, () => void> = {};

    @onConnectedBody
    render() {
      return `
        <style>swarm-console { display: contents; }${STYLE}</style>
        <div class="sw">
          <div class="sw-top">
            ${['ready', 'gap', 'error', 'age', 'battery'].map(tile).join('')}
            <div class="gap"></div>
            <div class="acts"><button type="button" class="top-home" data-press="home-all">${t('swarm.top.home_all')}</button><button type="button" class="stop" data-press="stop-all">${t('swarm.top.stop_all')}</button></div>
          </div>
          <div class="sw-left">
            <div class="sw-find"><input type="text"><button type="button" data-press="all">${t('swarm.fleet.all')}</button></div>
            <div class="sw-filter">${['every', 'warnings', 'errors'].map((name, i) => `<button type="button" data-press="least-${i}"${i ? '' : ' class="on"'}>${t(`swarm.fleet.${name}`)}</button>`).join('')}</div>
            <div class="sw-row head"><span></span><span>#</span>${['state', 'height', 'speed', 'error'].map((name) => `<span>${t(`swarm.fleet.${name}`)}</span>`).join('')}<span>🔋</span></div>
            <div class="sw-rows"></div>
          </div>
          <div class="sw-mid">
            <div class="sw-field">
              <canvas></canvas>
              <canvas class="sw-map" width="296" height="296"></canvas>
              <div class="sw-over" style="left:10px;top:10px">${VIEWS.map((name) => `<button type="button" data-press="look-${name}">${t(`swarm.view.${name}`)}</button>`).join('')}</div>
              <div class="sw-over layers" style="right:10px;top:10px">${LAYERS.map((name) => `<button type="button" data-press="layer-${name}"${LAYERS_OFF.includes(name) ? '' : ' class="on"'}>${t(`swarm.view.${name}`)}</button>`).join('')}</div>
              <div class="sw-hint"></div>
              <div class="sw-tip">${['select', 'move', 'rank', 'camera'].map((name) => `<div>${t(`swarm.view.help_${name}`)}</div>`).join('')}</div>
            </div>
            ${timeline()}
          </div>
          <div class="sw-right">
            <div class="sw-tabs">${PAGES.map((name) => `<button type="button" data-press="page-${name}"${name === 'fleet' ? ' class="only-small"' : ''}>${t(`swarm.card.${name}`)}</button>`).join('')}</div>
            <div class="sw-page control">
              <div><h4 class="selection">${t('swarm.card.selection')}</h4><div class="sw-groups"><button type="button" data-press="all">${t('swarm.fleet.all')}</button><button type="button" data-press="none">${t('swarm.order.none')}</button></div><div class="sw-facts sw-num"></div></div>
              <div><h4>${t('swarm.card.groups')}</h4><div class="sw-groups groups"></div></div>
              <div><h4>${t('swarm.card.flying')}</h4>${card(FLYING)}</div>
              <div><h4>${t('swarm.card.formation')}</h4>${card(FORMATION)}</div>
              <div><h4>${t('swarm.card.pictures')}</h4>${card(PICTURES)}<button type="button" class="sw-drop" data-press="my-picture"><b>${t('swarm.draw.mine')}</b><span class="sw-dim">${t('swarm.draw.mine_how')}</span></button></div>
            </div>
            ${drawingPage()}
            ${showPage()}
            <div class="sw-page log-page"><div class="sw-log"></div></div>
          </div>
        </div>
      `;
    }

    @eventClickDelegateLight('[data-press]')
    onPress(event: Event) { this.press[(event.target as HTMLElement).closest<HTMLElement>('[data-press]')!.dataset.press!]?.(); }

    @onConnectedAfter
    start() {
      const { host } = this, get = <T extends HTMLElement = HTMLElement>(selector: string) => this.querySelector<T>(selector)!;
      const root = get('.sw'), top = get('.sw-top'), left = get('.sw-left'), mid = get('.sw-mid'), right = get('.sw-right');

      // ---- 상태 ----
      const drones = new Map<string, Drone>();
      const leaders = new Map<string, { origin: string; when: number; rate: number }>();
      const groups: Record<string, string[]> = {};
      let running: Flight[] = [], mode: '' | 'move' | 'patrol' = '';  // mode: 다음 왼쪽 클릭이 하는 일
      const far = (a: number[], b: number[]) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
      const percent = (v: number | null) => (v === null ? '–' : `${Math.floor(v * 100)}%`);
      const why = (name: string, d: Drone): [number, string] => {  // [수준, 말]
        if (!d.leader) return [2, tr('swarm.state.no_leader')];
        if (d.age > 1) return [2, tr('swarm.state.silent')];
        if (state.close?.pair.includes(name)) return [2, tr('swarm.state.touching')];
        if (d.battery !== null && d.battery < EMPTY) return [2, tr('swarm.state.battery')];
        if (d.age > .5) return [1, tr('swarm.state.late')];
        if (d.dark && performance.now() - d.dark > 1000) return [1, tr('swarm.state.light')];
        if (d.battery !== null && d.battery < LOW) return [1, tr('swarm.state.battery')];
        if (d.error > .5) return [1, tr('swarm.state.off_course')];
        return [0, d.v > .1 ? tr('swarm.state.moving') : d.p[2] < (d.home?.[2] ?? .2) + .4 ? tr('swarm.state.on_ground') : tr('swarm.state.hovering')];
      };
      const state: State = { percent, drones, selected: new Set(), hover: '', layers: { trails: true, goals: true, squads: true, names: false, homes: true }, ghost: null, close: null, gap: 99, level: (name, d) => why(name, d)[0] };
      const alive = () => [...leaders].filter(([, l]) => performance.now() - l.when < 1000).map(([name]) => name);
      const pick = (names: Iterable<string>, more = false) => { state.selected = new Set([...(more ? state.selected : []), ...names]); };
      const chosen = () => [...state.selected].filter((name) => drones.has(name)).sort();
      const middle = (names: string[]) => { const c = [0, 0, 0]; for (const n of names) drones.get(n)!.p.forEach((v, i) => { c[i] += v / names.length; }); return c; };

      const listen = <T>(topic: string, run: (told: T, origin: string) => void) => host.onTopic(topic, (message, origin) => { let told: T; try { told = JSON.parse((message as { data: string }).data); } catch { return; } run(told, origin); }, { kind: 2, allOrigins: true });
      listen<Command>('swarm/command', (told, origin) => {
        const now = performance.now(), leader = leaders.get(told.leader);
        leaders.set(told.leader, { origin, when: now, rate: leader ? leader.rate * .9 + 100 / Math.max(1, now - leader.when) : 10 });
        for (const [name, unit] of Object.entries(told.units || {})) {
          if (!Array.isArray(unit.p)) continue;
          let d = drones.get(name);
          if (!d) drones.set(name, d = { p: unit.p, v: 0, led: null, asked: null, battery: null, voltage: null, dark: 0, goal: null, home: null, leader: '', age: 0, when: 0, trail: [], error: 0 });
          const mine = 'goal' in unit;
          if (!mine && now - d.when < 400) continue;  // 그 드론의 조장이 하는 말이 먼저다
          const past = d.trail.at(-10) || d.trail[0];
          if (past) d.v = far(unit.p, past) / Math.max(.1, (now - past.when) / 1000);
          Object.assign(d, { p: unit.p, age: unit.age ?? 0, home: unit.home || d.home, goal: mine ? unit.goal : null, led: mine ? unit.light : null, asked: mine ? unit.led : null, battery: mine ? unit.battery ?? null : null, voltage: mine ? unit.voltage ?? null : null, leader: mine ? told.leader : '' });
          if (mine) d.when = now;
          const { led, asked } = d;
          d.dark = led && asked && Math.max(...led.map((v, i) => Math.abs(v - asked[i]))) > .25 ? d.dark || now : 0;  // 시킨 색이 안 나온다 (색이 바뀌는 동안의 늦음은 1 초까지 봐준다)
          d.error = d.goal ? far(d.p, d.goal) : 0;
          d.trail.push(Object.assign(unit.p.slice(), { when: now })); if (d.trail.length > 25) d.trail.shift();
        }
      });

      // ---- 기록: 조장이 한 말, 화면이 본 것, 보낸 명령 ----
      const logs = get('.sw-log');
      const log = (level: number, text: string, detail?: object | null, names?: string[]) => {
        const row = element('details'), head = element('summary');
        row.dataset.level = String(level);
        head.append(element('time', '', new Date().toTimeString().slice(0, 8)), text);
        row.append(head);
        if (names?.length) button(row, t('swarm.log.select', names.length), () => pick(names));
        if (detail) {
          const copy = navigator.clipboard, body = JSON.stringify(detail);
          row.append(element('pre', '', body.length > 4000 ? `${body.slice(0, 4000)} …` : body));
          if (copy) button(row, t('swarm.log.copy'), () => copy.writeText(body).then(() => host.toast(t('swarm.log.copied'), 1500, true)));
        }
        logs.prepend(row);
        while (logs.childNodes.length > 200) logs.lastChild!.remove();
      };
      listen<Told>('swarm/events', (told) => {
        const n = Number(told.count) || 0, text = ({ taken: tr('swarm.event.taken', n), refused: tr('swarm.event.refused'), paused: tr('swarm.event.paused'), resumed: tr('swarm.event.resumed'), took_over: tr('swarm.event.took_over', n), joined: tr('swarm.event.joined', n), left: tr('swarm.event.left', n), waiting: tr('swarm.event.waiting', n) } as Record<string, string>)[told.kind] || String(told.text);
        log(({ info: 0, warn: 1, error: 2 } as Record<string, number>)[told.level] ?? 1, `${told.leader} · ${text}${told.kind === 'refused' ? `: ${told.text}` : ''}`);
        if (told.level === 'error') host.toast(`${text}: ${told.text}`);
      });

      // ---- 명령 ----
      // 살아 있는 조장 모두에게 (위에서 고른 대상 ★ 하나에게만 가면, 그 조장이 죽었을 때 아무도 못 듣는다). 같은 명령은 조장들이 하나로 친다
      const tell = (topic: string, json: object) => {
        const to = alive().map((name) => leaders.get(name)!.origin).filter(Boolean);
        if (!to.length) return host.toast(t('swarm.order.no_leader'));
        host.sendString([topic, ...to].join('\0'), JSON.stringify(json));
      };
      let count = 0;
      const id = () => `${Date.now()}-${++count}-${Math.random().toString(36).slice(2, 7)}`;
      const order = (json: Order) => { tell('swarm/order', json); log(0, tr('swarm.log.sent', json.units.length, json.scenes?.length ?? 0), json, json.units); };
      const send = (names: string[], scenes: Scene[], more: Partial<Order> = {}) => { if (!names.length) return host.toast(t('swarm.order.choose_first')); order({ id: id(), units: names, scenes, ...more }); };
      const near = (points: number[][]) => { let d = 1e9; for (let i = 0; i < points.length; i++) for (let j = 0; j < i; j++) d = Math.min(d, far(points[i], points[j])); return d; };
      const at = (names: string[], dx: number, dy: number, dz = 0) => { const points = names.map((n) => { const p = drones.get(n)!.p; return [p[0] + dx, p[1] + dy, p[2] + dz]; }), up = Math.max(0, .3 - Math.min(...points.map((p) => p[2]))); return points.map((p) => round([p[0], p[1], p[2] + up])); };
      // 가운데 c 의 네모
      const block = (names: string[], c: number[]) => { const n = names.length, side = Math.ceil(Math.sqrt(n)); return names.map((_, i) => round([c[0] + (i % side - (side - 1) / 2) * .9, c[1] + (Math.floor(i / side) - (Math.ceil(n / side) - 1) / 2) * .9, Math.max(1, c[2])])); };
      const go = (names: string[], scenes: Scene[], more?: Partial<Order>) => {  // 날아가는 중이라 서로 가까우면 모양을 지킬 수 없다: 네모로 모은다
        if (scenes.every((s) => near(s.points) >= .61)) return send(names, scenes, more);
        send(names, scenes.map((s) => ({ ...s, points: block(names, s.points.reduce((a, p) => a.map((v, i) => v + p[i] / names.length), [0, 0, 0])) })), { ...more, keep: false });
      };
      const moveTo = (x: number, y: number) => {
        const names = chosen();
        if (!names.length) return host.toast(t('swarm.order.choose_first'));
        const c = middle(names);
        if (mode === 'patrol') go(names, [{ points: at(names, x - c[0], y - c[1]), hold: .5 }, { points: at(names, 0, 0), hold: .5 }], { loop: true, keep: true, speed: 2 });
        else go(names, [{ points: at(names, x - c[0], y - c[1]) }], { keep: true, speed: 2 });
        field.marks.push({ at: [x, y, 0], when: performance.now(), color: mode === 'patrol' ? '#57d0ff' : '#60ff96' });
        setMode('');
      };
      const hold = (names: string[]) => { if (names.length) order({ id: id(), units: names, freeze: true }); };
      const lift = (dz: number) => { const names = chosen(); if (names.length) go(names, [{ points: at(names, 0, 0, dz) }], { keep: true, speed: 1.5 }); };
      const home = (names: string[]) => {  // 제자리 위로 간 다음 내려앉는다
        names = names.filter((n) => drones.get(n)!.home);
        const spots = names.map((n) => drones.get(n)!.home!);
        if (names.length) send(names, [{ points: spots.map((p) => round([p[0], p[1], 2])), hold: .5 }, { points: spots.map((p) => round([p[0], p[1], 0])) }], { speed: 2 });  // 어느 자리든: 짝을 정해 두면 길이 엇갈린다
      };
      const land = () => {  // 지금 있는 곳 아래로. 아래위로 겹친 것은 먼저 넓게 편다
        const names = chosen();
        if (!names.length) return;
        const flat = at(names, 0, 0).map((p) => [p[0], p[1], 0]);
        if (near(flat) >= .61) return send(names, [{ points: flat }], { keep: true, speed: 1.5 });
        const c = middle(names), above = block(names, [c[0], c[1], 2]);
        send(names, [{ points: above, hold: .5 }, { points: above.map((p) => [p[0], p[1], 0]) }], { speed: 2 });
      };
      const formation = (kind: 'grid' | 'sphere' | 'geese') => {
        const names = chosen(), n = names.length;
        if (!n) return host.toast(t('swarm.order.choose_first'));
        const c = middle(names), z = Math.max(2, c[2]);
        const points = kind === 'grid' ? block(names, [c[0], c[1], z]) : names.map((_, i) => {
          if (kind === 'geese') { const step = Math.ceil(i / 2) * (i % 2 ? 1 : -1); return [c[0] + step * .8, c[1] - Math.abs(step) * .7, z]; }
          const r = Math.max(1, .42 * Math.sqrt(n)), k = 1 - 2 * (i + .5) / n, a = i * 2.39996, flat = r * Math.sqrt(1 - k * k);
          return [c[0] + flat * Math.cos(a), c[1] + flat * Math.sin(a), Math.max(z, r + 1) + r * k];
        });
        send(names, [{ points: points.map(round) }], { speed: 2 });
      };
      // 오른쪽 단추로 끈 줄 위에 늘어세운다: 긴 만큼 넓게, 모자라면 뒤로 여러 줄
      const rank = (names: string[], a: number[], b: number[]) => {
        const long = Math.hypot(b[0] - a[0], b[1] - a[1]), across = Math.max(1, Math.min(names.length, Math.floor(long / .9) + 1)), gap = across > 1 ? long / (across - 1) : 0, u = [(b[0] - a[0]) / long, (b[1] - a[1]) / long], z = Math.max(1, middle(names)[2]);
        return names.map((_, i) => { const k = i % across, back = Math.floor(i / across) * .9; return round([a[0] + u[0] * k * gap + u[1] * back, a[1] + u[1] * k * gap - u[0] * back, z]); });
      };

      const show = new Show({ pickAll: () => pick(drones.keys()), look: (points) => field.look('audience', points), host, state, chosen, middle, far, alive, id, order, send, tell }, root);
      listen<Flight[]>('swarm/plans', (told) => { if (Array.isArray(told)) running = told, show.plans(told); });
      listen<Parameters<Show['heard']>[0]>('swarm/preview', (told) => show.heard(told));

      // ---- 위 ----
      const setTile = (name: string, text: string, level = 0) => { const box = top.querySelector<HTMLElement>(`[data-tile="${CSS.escape(name)}"]`)!, value = box.querySelector('b')!; if (value.textContent !== text) value.textContent = text; box.dataset.level = String(level); };
      const squads = new Set<string>();
      const drawTop = () => {
        for (const name of new Set([...Object.keys(LEADER_COLORS), ...leaders.keys()])) {
          if (!squads.has(name)) {
            squads.add(name);
            const box = element('div', 'sw-tile leader');
            box.dataset.tile = name; box.append(element('small', '', name), element('b', 'sw-num', '–')); box.style.setProperty('--who', leaderColor(name)); say(box, t('swarm.top.leader_click'), 'title');
            box.addEventListener('click', () => pick([...drones].filter(([, d]) => d.leader === name).map(([n]) => n)));
            top.insertBefore(box, top.querySelector('[data-tile="ready"]'));
          }
          const lives = alive().includes(name);
          setTile(name, lives ? tr('swarm.top.leader', [...drones.values()].filter((d) => d.leader === name).length) : tr('swarm.top.leader_gone'), lives ? 0 : 2);
        }
        const all = [...drones], bad = all.filter(([n, d]) => state.level(n, d) === 2).length, late = all.filter(([n, d]) => state.level(n, d) === 1).length;
        setTile('ready', `${all.length - bad - late} / ${all.length}`, bad ? 2 : late ? 1 : 0);
        setTile('gap', state.gap < 99 ? `${state.gap.toFixed(2)} m` : '–', state.gap < TOUCH ? 2 : state.gap < SAFE ? 1 : 0);
        const cells = all.map(([, d]) => d.battery).filter((v) => v !== null), least = cells.length ? Math.min(...cells) : null;
        setTile('battery', percent(least), least === null ? 1 : least < EMPTY ? 2 : least < LOW ? 1 : 0);
        const error = Math.max(0, ...all.map(([, d]) => d.error)), age = Math.max(0, ...all.map(([, d]) => d.age));
        setTile('error', `${(error * 100).toFixed(0)} cm`, error > .5 ? 1 : 0); setTile('age', `${(age * 1000).toFixed(0)} ms`, age > 1 ? 2 : age > .5 ? 1 : 0);
      };
      say(get('.stop'), t('swarm.top.stop_all_tip'), 'title');

      // ---- 왼쪽: 드론마다 ----
      const find = get<HTMLInputElement>('.sw-find input'), rows = get('.sw-rows'), lines = new Map<string, HTMLElement>();
      let least = 0;
      say(find, t('swarm.fleet.find'), 'placeholder'); say(find, t('swarm.fleet.find_tip'), 'title');
      // 3, 1-12, g2, leader1 을 쉼표로: Enter 로 고른다
      const match = () => {
        const words = find.value.toLowerCase().split(/[\s,]+/).filter(Boolean);
        return [...drones].filter(([name, d]) => words.some((w) => { const span = /^(\d+)(?:-(\d+))?$/.exec(w), n = Number(name.replace(/^\D+/, '')), group = /^g([1-9])$/.exec(w); return span ? n >= +span[1] && n <= +(span[2] || span[1]) : group ? groups[group[1]]?.includes(name) : name.includes(w) || d.leader === w; })).map(([name]) => name);
      };
      find.addEventListener('keydown', (e) => { if (e.key === 'Enter') pick(match(), e.shiftKey), find.value = '', find.blur(); if (e.key === 'Escape') find.value = '', find.blur(); });
      let last = '';
      const drawFleet = () => {
        const only = find.value.trim() ? new Set(match()) : null;
        const list = [...drones].map(([name, d]) => ({ name, d, w: why(name, d) })).filter((o) => o.w[0] >= least && (!only || only.has(o.name) || o.w[0] === 2)).sort((a, b) => b.w[0] - a.w[0] || a.name.localeCompare(b.name));
        for (const { name, d, w } of list) {
          let row = lines.get(name);
          if (!row) {
            row = element('div', 'sw-row'); row.append(element('i'), ...Array.from({ length: 6 }, () => element('span', 'sw-num')));
            row.addEventListener('click', (e) => { if (e.shiftKey && last) { const names = ([...rows.children] as HTMLElement[]).map((r) => r.dataset.name!), [a, b] = [names.indexOf(last), names.indexOf(name)].sort((x, y) => x - y); pick(names.slice(Math.max(0, a), b + 1), true); } else if (e.ctrlKey || e.metaKey) { state.selected.has(name) ? state.selected.delete(name) : state.selected.add(name); } else pick([name]); last = name; });
            row.addEventListener('pointerenter', () => { state.hover = name; }); row.addEventListener('pointerleave', () => { state.hover = ''; });
            row.dataset.name = name; lines.set(name, row);
          }
          const { children } = row;
          row.dataset.level = String(w[0]); row.classList.toggle('picked', state.selected.has(name)); row.style.setProperty('--who', leaderColor(d.leader));
          [LEVELS[w[0]], name.replace(/^\D+/, ''), w[1], d.p[2].toFixed(1), d.v.toFixed(1), (d.error * 100).toFixed(0), percent(d.battery)].forEach((text, i) => { if (children[i].textContent !== text) children[i].textContent = text; });
        }
        const wanted = list.map((o) => lines.get(o.name)!);
        if (wanted.length !== rows.children.length || wanted.some((row, i) => rows.children[i] !== row)) rows.replaceChildren(...wanted);
      };

      // ---- 가운데 ----
      const canvas = get<HTMLCanvasElement>('.sw-field > canvas'), map = get<HTMLCanvasElement>('.sw-map'), hint = get('.sw-hint');
      const field = new Field(canvas, state), { cam } = field;

      const m = map.getContext('2d')!, onMap = (x: number, y: number): [number, number] => [148 + x * 7, 148 - y * 7], fromMap = (e: PointerEvent): [number, number] => { const r = map.getBoundingClientRect(); return [((e.clientX - r.left) / r.width * 296 - 148) / 7, (148 - (e.clientY - r.top) / r.height * 296) / 7]; };
      const drawMap = () => {
        m.clearRect(0, 0, 296, 296); m.strokeStyle = '#3a4d72'; m.lineWidth = 2; m.strokeRect(...onMap(-FENCE, FENCE), FENCE * 14, FENCE * 14);
        for (const [name, d] of drones) { const [x, y] = onMap(d.p[0], d.p[1]); m.fillStyle = state.selected.has(name) ? '#60ff96' : leaderColor(d.leader); m.fillRect(x - 3, y - 3, 6, 6); }
        m.strokeStyle = '#dce7f7'; m.beginPath();
        for (const [x, y] of [[0, .45], [1, .45], [1, 1], [0, 1]]) { const p = field.plane(x * field.wide, y * field.high); if (p) m.lineTo(...onMap(...(p.map((v) => Math.max(-FENCE - 9, Math.min(FENCE + 9, v))) as [number, number]))); }
        m.closePath(); m.stroke();
      };
      map.addEventListener('pointerdown', (e) => { const p = fromMap(e); if (e.button === 2) moveTo(...p); else map.setPointerCapture(e.pointerId), [cam.x, cam.y] = p; });
      map.addEventListener('pointermove', (e) => { if (e.buttons & 1) [cam.x, cam.y] = fromMap(e); });
      map.addEventListener('contextmenu', (e) => e.preventDefault());

      const here = (e: MouseEvent): [number, number] => { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
      const ground = (x: number, y: number) => field.plane(x, y)?.map((v) => Math.max(-FENCE, Math.min(FENCE, v))) as [number, number] | undefined;
      let turn: number[] | null = null, line: { a: number[]; b: number[] } | null = null, pinch: ReturnType<typeof spread> | null = null;
      // 두 손가락: 벌리면 확대, 같이 끌면 돌리기
      const fingers = new Map<number, number[]>(), spread = () => { const [a, b] = [...fingers.values()]; return { x: (a[0] + b[0]) / 2, y: (a[1] + b[1]) / 2, far: Math.max(20, Math.hypot(a[0] - b[0], a[1] - b[1])) }; };
      for (const name of ['pointerup', 'pointercancel'] as const) canvas.addEventListener(name, (e) => { fingers.delete(e.pointerId); if (name === 'pointercancel') field.box = line = turn = null; });
      canvas.addEventListener('pointerdown', (e) => {
        canvas.setPointerCapture(e.pointerId); (document.activeElement as HTMLElement | null)?.blur?.();
        const [x, y] = here(e);
        if (e.pointerType === 'touch') { fingers.set(e.pointerId, [x, y]); if (fingers.size > 1) { field.box = null; pinch = spread(); return; } }
        if (e.button === 1 || (e.button === 0 && e.altKey)) turn = [x, y];
        else if (e.button === 2) { const p = ground(x, y); if (p) line = { a: p, b: p }; }
        else if (e.button === 0 && mode) { const p = ground(x, y); if (p) moveTo(...p); }
        else if (e.button === 0) field.box = { x, y, x2: x, y2: y };
      });
      canvas.addEventListener('pointermove', (e) => {
        const [x, y] = here(e);
        if (fingers.has(e.pointerId)) fingers.set(e.pointerId, [x, y]);
        if (pinch && fingers.size > 1) { const now = spread(); cam.distance = Math.max(3, Math.min(60, cam.distance * pinch.far / now.far)); cam.yaw += (now.x - pinch.x) * .005; cam.pitch = Math.max(.02, Math.min(1.5, cam.pitch + (now.y - pinch.y) * .005)); pinch = now; return; }
        if (field.box) field.box.x2 = x, field.box.y2 = y;
        if (line) line.b = ground(x, y) || line.b;
        if (turn) cam.yaw += (x - turn[0]) * .005, cam.pitch = Math.max(.02, Math.min(1.5, cam.pitch + (y - turn[1]) * .005)), turn = [x, y];
        if (!field.box && !line && !turn) state.hover = field.nearest(x, y)?.name || '';
      });
      canvas.addEventListener('pointerup', (e) => {
        turn = null;
        if (line) { const { a, b } = line, names = chosen(); line = null; if (names.length && Math.hypot(b[0] - a[0], b[1] - a[1]) > 1) send(names, [{ points: rank(names, a, b) }], { speed: 2 }); else mode = '', moveTo(a[0], a[1]); }
        if (!field.box) return;
        const { box } = field, [x1, x2] = [box.x, box.x2].sort((a, b) => a - b), [y1, y2] = [box.y, box.y2].sort((a, b) => a - b), one = field.nearest(x1, y1);
        const found = x2 - x1 > 5 || y2 - y1 > 5 ? field.spots().filter(({ p }) => p.x >= x1 && p.x <= x2 && p.y >= y1 && p.y <= y2) : one ? [one] : [];
        pick(found.map((o) => o.name), e.shiftKey); field.box = null;
      });
      canvas.addEventListener('pointerleave', () => { state.hover = ''; });
      canvas.addEventListener('dblclick', (e) => { const one = field.nearest(...here(e), 30); if (one) pick([...drones].filter(([, d]) => d.leader === one.d.leader).map(([name]) => name)); });
      canvas.addEventListener('contextmenu', (e) => e.preventDefault());
      canvas.addEventListener('wheel', (e) => { e.preventDefault(); cam.distance = Math.max(3, Math.min(60, cam.distance * Math.exp(e.deltaY * .001))); }, { passive: false });

      // ---- 오른쪽 ----
      const control = get('.control'), pages = { orders: control, mine: show.drawing, draw: show.page, log: get('.log-page'), fleet: left };
      const openPage = (open: typeof PAGES[number]) => { for (const name of PAGES) { const page = pages[name]; if (page !== left || small) page.hidden = name !== open; get(`[data-press="page-${name}"]`).classList.toggle('on', name === open); } root.classList.toggle('show', open === 'draw'); };
      // 좁으면 드론 상태도 판의 한 쪽이 된다
      let small = false;
      new ResizeObserver(([{ contentRect: r }]) => {
        if (!r.width) return;
        root.classList.toggle('lying', r.width > r.height * 1.3);
        if (small === (r.width < 900)) return;
        small = !small; root.classList.toggle('small', small);
        if (small) right.append(left); else left.hidden = false, mid.before(left);
        openPage('orders');
      }).observe(root);
      openPage('orders');
      // 관객이 보고 싶다는 그림: 어디든 끌어다 놓거나 붙여넣는다
      const give = (files: Iterable<File>) => { const file = [...files].find((f) => f.type.startsWith('image/')); if (file) openPage('mine'), show.load(file); return !!file; };
      root.addEventListener('dragover', (e) => { if (e.dataTransfer!.types.includes('Files')) e.preventDefault(); });
      root.addEventListener('drop', (e) => { if (e.dataTransfer!.types.includes('Files')) e.preventDefault(), give(e.dataTransfer!.files); });
      w.addEventListener('paste', (e) => { if (root.offsetParent && give(e.clipboardData?.files || [])) e.preventDefault(); });
      const setMode = (next: typeof mode) => { mode = next; for (const name of ['move', 'patrol']) get(`[data-press="${name}"]`).classList.toggle('on', mode === name); say(hint, mode === 'move' ? t('swarm.order.move_tip') : mode === 'patrol' ? t('swarm.order.patrol_tip') : ''); };
      const act: Record<string, () => void> = {
        move: () => setMode('move'), patrol: () => setMode('patrol'), stop: () => hold(chosen()), home: () => home(chosen()), up: () => lift(1), down: () => lift(-1), land,
        grid: () => formation('grid'), sphere: () => formation('sphere'), geese: () => formation('geese'),
        all: () => pick(drones.keys()), none: () => { setMode(''); pick([]); }, 'stop-all': () => hold([...drones.keys()]),
      };
      const keys: Record<string, () => void> = { a: act.all, escape: act.none, ' ': act['stop-all'], ...Object.fromEntries([...FLYING, ...FORMATION].map(([name, , key]) => [key.toLowerCase(), act[name]])) };
      this.press = {
        ...act, ...show.press,
        'home-all': () => home([...drones.keys()]),
        'my-picture': () => { openPage('mine'); show.press['choose-picture'](); },
        ...Object.fromEntries(PICTURES.map(([name]) => [name, () => show.now(picture(name))])),
        ...Object.fromEntries(PAGES.map((name) => [`page-${name}`, () => openPage(name)])),
        ...Object.fromEntries(VIEWS.map((name) => [`look-${name}`, () => field.look(name, show.reach())])),
        ...Object.fromEntries(LAYERS.map((name) => [`layer-${name}`, () => { state.layers[name] = !state.layers[name]; get(`[data-press="layer-${name}"]`).classList.toggle('on', state.layers[name]); }])),
        ...Object.fromEntries([0, 1, 2].map((i) => [`least-${i}`, () => { least = i; [...get('.sw-filter').children].forEach((one, k) => one.classList.toggle('on', k === i)); }])),
      };
      const needs = [...this.querySelectorAll<HTMLButtonElement>('[data-needs]')];
      for (const one of needs) say(one, t(`swarm.order.${one.dataset.press}`), 'title');
      const lamp = (c: number[] | null) => { if (!c) return tr('swarm.facts.unknown'); const hex = `#${c.map((v) => Math.round(v * 255).toString(16).padStart(2, '0')).join('')}`, box = element('span', 'sw-lamp', hex); box.style.setProperty('--lamp', hex); return box; };
      const title = get('.selection'), facts = get('.sw-facts'), groupBar = get('.groups');
      let shown = '';
      const drawControl = () => {
        const names = chosen(), n = names.length;
        for (const b of needs) b.disabled = !n;
        title.textContent = n === 1 ? names[0] : tr('swarm.card.selected', n);
        const list = names.map((name) => drones.get(name)!), metre = (p: number[] | null) => (p ? p.map((v) => v.toFixed(1)).join(', ') : '–'), one = list[0];
        const pairs: [string, string | HTMLElement][] = !n ? [[tr('swarm.facts.none'), '']] : n === 1
          ? [[tr('swarm.facts.state'), why(names[0], one)[1]], [tr('swarm.facts.leader'), one.leader || '–'], [tr('swarm.facts.place'), metre(one.p)], [tr('swarm.facts.goal'), metre(one.goal)], [tr('swarm.facts.home'), metre(one.home)], [tr('swarm.facts.speed'), `${one.v.toFixed(1)} m/s`], [tr('swarm.facts.error'), `${(one.error * 100).toFixed(0)} cm`], [tr('swarm.facts.age'), `${(one.age * 1000).toFixed(0)} ms`], [tr('swarm.facts.battery'), one.battery === null ? tr('swarm.facts.unknown') : `${percent(one.battery)} · ${one.voltage?.toFixed(1)} V`], [tr('swarm.facts.light'), lamp(one.led)], [tr('swarm.facts.asked'), lamp(one.asked)]]
          : [[tr('swarm.facts.leader'), [...new Set(list.map((d) => d.leader || '–'))].join(', ')], [tr('swarm.facts.middle'), metre(middle(names))], [tr('swarm.facts.height'), `${Math.min(...list.map((d) => d.p[2])).toFixed(1)} – ${Math.max(...list.map((d) => d.p[2])).toFixed(1)} m`], [tr('swarm.facts.error'), `${(Math.max(...list.map((d) => d.error)) * 100).toFixed(0)} cm`]];
        const doing = running.filter((p) => p.units.some((u) => state.selected.has(u)));
        if (n) pairs.push([tr('swarm.facts.doing'), doing.length ? doing.map((p) => (p.waiting ? tr('swarm.show.is_waiting') : p.paused ? tr('swarm.show.is_paused') : p.freeze ? tr('swarm.facts.held') : tr('swarm.facts.scenes', p.scenes.length))).join(', ') : '–']);
        facts.replaceChildren(...pairs.flatMap(([a, b]) => [element('span', 'sw-dim', a), typeof b === 'string' ? element('span', '', b) : b]));
        const key = JSON.stringify(groups);
        if (key === shown) return;
        shown = key; groupBar.replaceChildren();
        for (const [k, g] of Object.entries(groups)) button(groupBar, `${k} · ${g.length}`, () => pick(g));
        if (!groupBar.childElementCount) groupBar.append(element('span', 'sw-dim', t('swarm.view.help_groups')));
      };

      // ---- 열쇠 ----
      const pan: Record<string, number[]> = { arrowleft: [-1, 0], arrowright: [1, 0], arrowup: [0, 1], arrowdown: [0, -1] };
      let tapped = { key: '', when: 0 };
      window.addEventListener('keydown', (e) => {
        if (!root.offsetParent || /^(INPUT|TEXTAREA|SELECT)$/.test((e.target as HTMLElement).tagName || '')) return;
        // 스페이스는 단추에 가 있어도 모두 정지다 (단추는 Enter 로 누른다)
        const key = e.key.toLowerCase(), digit = /^Digit([1-9])$/.exec(e.code || '')?.[1];
        if (digit) {
          if (e.ctrlKey || e.metaKey || e.altKey) { if (state.selected.size) groups[digit] = chosen(); }
          else if (groups[digit]) {
            pick(groups[digit], e.shiftKey);
            if (tapped.key === digit && performance.now() - tapped.when < 400 && chosen().length) [cam.x, cam.y] = middle(chosen());  // 두 번: 거기로
            tapped = { key: digit, when: performance.now() };
          } else return;
        } else if (e.ctrlKey || e.metaKey || e.altKey) return;
        else if (key === '/') find.focus();
        else if (keys[key]) { if (!e.repeat) keys[key](); }
        else if (pan[key]) { const [a, b] = pan[key], c = Math.cos(cam.yaw), s = Math.sin(cam.yaw), k = cam.distance * .06; cam.x += k * (a * c + b * s); cam.y += k * (-a * s + b * c); }
        else return;
        e.preventDefault(); e.stopPropagation();
      }, true);

      // ---- 돌기 ----
      let bad = '';
      setInterval(() => {
        const now = performance.now(), list = [...drones];
        for (const [name, d] of list) { if (now - d.when > 600) Object.assign(d, { leader: '', goal: null, error: 0, led: null, asked: null, battery: null, voltage: null, dark: 0, v: 0 }); if (alive().length && now - (d.trail.at(-1)?.when ?? d.when) > 5000) drones.delete(name); }
        state.gap = 99; state.close = null;
        for (let i = 0; i < list.length; i++) for (let j = 0; j < i; j++) { const d = far(list[i][1].p, list[j][1].p); if (d < state.gap) state.gap = d, state.close = d < TOUCH ? { pair: [list[i][0], list[j][0]] } : null; }
        const worst = list.filter(([n, d]) => state.level(n, d) === 2), key = worst.map(([n, d]) => why(n, d)[1]).filter((v, i, a) => a.indexOf(v) === i).join(', ');
        if (key !== bad) { bad = key; if (key) log(2, tr('swarm.log.trouble', worst.length, key), null, worst.map(([n]) => n)); else log(0, tr('swarm.log.all_well')); }
        show.update(!show.page.hidden, !show.drawing.hidden);
        drawTop(); drawFleet(); drawControl();
      }, 200);
      const draw = () => {
        requestAnimationFrame(draw);
        if (!root.offsetParent) return;
        const names = line && Math.hypot(line.b[0] - line.a[0], line.b[1] - line.a[1]) > 1 ? chosen() : [];
        state.ghost = line && names.length ? { points: rank(names, line.a, line.b) } : show.ghost();
        field.draw(); drawMap(); show.drawTimeline();
      };
      draw();
    }
  }
  return tagName;
};
