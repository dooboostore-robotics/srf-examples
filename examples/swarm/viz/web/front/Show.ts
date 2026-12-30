// 드론쇼: 장면 만들기 → 조장이 계산으로 날려 본 것 (swarm/check → swarm/preview) → 점검표가 모두 통과해야 이륙 → 시간표
//   글은 여기 셋 (showPage · drawingPage · timeline), 놓는 곳은 <swarm-console> (Swarm.ts) 이다
import { say, t, tr, type Said } from 'srf-viz/i18n';
import { element } from 'srf-viz/util';
import { FENCE, type Drone, type Ghost, type State } from './Field.ts';
import { W, H, blank, cut, picture, writing, sample } from './pictures.ts';

const SPACING = 0.75;             // m: 그림의 점 사이 (조장은 0.6 보다 가까운 것을 거절한다)
const FLOOR = 1.2, CEILING = 25;  // m
export const SAFE = 0.45;         // m: 가는 길에서 가장 가까운 두 드론. 드론 반지름 0.16 의 2√2 배

export interface Scene { points: number[][]; colors?: number[][]; hold?: number }
/** swarm/order · swarm/check */
export interface Order { id: string; units: string[]; scenes?: Scene[]; loop?: boolean; keep?: boolean; speed?: number; freeze?: boolean }
/** swarm/plans: what a leader flies now */
export interface Flight { id: string; units: string[]; scenes: Scene[]; start: number; waiting?: unknown; paused?: number; freeze?: boolean }
/** swarm/preview, and what is worked out from it */
interface Preview {
  id: string;
  refused?: string;
  step: number;
  duration: number;
  legs: { scene: number; depart: number; arrive: number; leave: number }[];
  tracks: number[][];
  nearest: number[];
  fastest: number[];
}
interface Seen extends Preview { colors: number[][][]; near: number; fast: number; out: number }
interface Shot { image: HTMLCanvasElement; hold: number; dots: Record<number, ReturnType<typeof sample>> }

/** what the console does for the show */
export interface Console {
  host: SrfViz.Host;
  state: State;
  pickAll(): void;
  look(points: number[][]): void;
  chosen(): string[];
  middle(names: string[]): number[];
  far(a: number[], b: number[]): number;
  alive(): string[];
  id(): string;
  order(order: Order): void;
  send(names: string[], scenes: Scene[], more?: Partial<Order>): void;
  tell(topic: string, json: object): void;
}

export const round = (p: number[]) => p.map((v) => Math.round(v * 1000) / 1000);
const clock = (s: number) => `${Math.floor(s / 60)}:${(s % 60).toFixed(1).padStart(4, '0')}`;

export const showPage = () => `
  <div class="sw-page show-page">
    <div>
      <h4>${t('swarm.show.checklist')}</h4>
      <div class="sw-check"></div>
      <button type="button" class="go launch" style="width:100%;margin-top:7px">${t('swarm.show.launch')}</button>
    </div>
    <div style="display:flex;flex-direction:column;gap:6px">
      <h4>${t('swarm.draw.scenes')}</h4>
      <div class="sw-film strip"></div>
      <div class="sw-line"><span class="sw-dim">${t('swarm.draw.speed')}</span><input type="range" class="speed" min="0.5" max="3" step="0.1" value="2"><span class="sw-num tell"></span></div>
      <div class="sw-line"><label class="sw-line"><input type="checkbox" class="loop" checked><span>${t('swarm.draw.loop')}</span></label><span class="gap"></span>
        <button type="button" data-press="open-show">${t('swarm.draw.open')}</button><button type="button" data-press="save-show">${t('swarm.draw.save')}</button></div>
    </div>
  </div>`;
export const drawingPage = () => `
  <div class="sw-page drawing-page">
    <div class="sw-film sw-new">
      <h4>${t('swarm.draw.paper')}</h4>
      <canvas class="sw-paper" width="${W}" height="${H}"></canvas>
      <div class="sw-line"><input type="text" class="words" maxlength="12"><input type="color" class="color" value="#ff5bd1"></div>
      <div class="sw-line"><button type="button" data-press="choose-picture">${t('swarm.draw.file')}</button><button type="button" data-press="clear-paper">${t('swarm.draw.clear')}</button><label class="sw-line"><input type="checkbox" class="rub"><span>${t('swarm.draw.rub')}</span></label></div>
      <div class="sw-line"><span class="sw-dim">${t('swarm.draw.background')}</span><input type="range" class="background" min="5" max="200" value="60"><label class="sw-line"><input type="checkbox" class="outline" checked><span>${t('swarm.draw.outline')}</span></label></div>
      <h4 class="with-drones"></h4>
      <canvas class="sw-dots" width="${W}" height="${H}"></canvas>
      <div class="sw-line"><button type="button" class="go fly-now" data-press="fly-paper">${t('swarm.draw.now')}</button><button type="button" data-press="add-scene">${t('swarm.draw.add')}</button></div>
      <input type="file" class="picture-file" accept="image/*" style="display:none">
      <input type="file" class="show-file" accept=".json,application/json" style="display:none">
    </div>
  </div>`;
export const timeline = () => `
  <div class="sw-time">
    <div class="bar"><button type="button" class="play" data-press="play-ghost">${t('swarm.show.play_ghost')}</button><button type="button" class="halt" data-press="pause-show">${t('swarm.show.pause')}</button><span class="what sw-num"></span></div>
    <div class="lane"><canvas></canvas></div>
  </div>`;

/** 그림 파일 → 그림판 크기의 canvas 가운데에 */
async function fit(source: Blob) {
  const image = await createImageBitmap(source), k = Math.min(W / image.width, H / image.height), out = blank();
  out.getContext('2d')!.drawImage(image, (W - image.width * k) / 2, (H - image.height * k) / 2, image.width * k, image.height * k);
  return out;
}

export class Show {
  readonly page: HTMLElement;
  readonly drawing: HTMLElement;
  /** data-press 의 단추들 */
  readonly press: Record<string, () => void>;
  private film: Shot[] = (['heart', 'rocket', 'star', 'smile'] as const).map((name) => ({ image: picture(name), hold: 4, dots: {} }));
  private speed = 2;
  private loop = true;
  private version = 0;
  private plan: { id: string; order: Order & { scenes: Scene[] }; from: number[][]; refused: Said; seen?: Seen; moved?: boolean } | null = null;  // 마지막으로 점검시킨 것
  private flying: Flight | null = null;  // 그것이 떠 있으면 조장이 알려 준 계획
  private cursor: number | null = null;  // s: 시간표를 끌어 미리 보는 때
  private playing: { when: number; from: number } | null = null;
  private photo: HTMLCanvasElement | null = null;  // 넣은 사진 그대로: 다듬는 값을 바꾸면 여기서 다시
  private moving: number | null = null;  // 끌고 있는 장면
  private drawnFor?: number;
  private key = '';
  private asked = -1e9;
  private shown = '';
  private ready = false;
  private canvas: HTMLCanvasElement;
  private paper: HTMLCanvasElement;

  constructor(private app: Console, private root: HTMLElement) {
    this.page = this.find('.show-page');
    this.drawing = this.find('.drawing-page');
    this.canvas = this.find('.sw-time canvas');
    this.paper = this.find('.sw-paper');
    this.press = { ...this.editor(), ...this.times() };
    this.launching();
    this.changed();
  }
  private find<T extends HTMLElement = HTMLElement>(selector: string) { return this.root.querySelector<T>(selector)!; }

  // ---- 편집 ----
  private editor() {
    const { paper } = this, ink = paper.getContext('2d')!, input = (name: string) => this.find<HTMLInputElement>(`input.${name}`);
    const color = input('color'), text = input('words'), file = input('picture-file'), open = input('show-file'), keep = input('background'), outline = input('outline'), rub = input('rub'), speed = input('speed'), loop = input('loop');
    say(color, t('swarm.draw.color'), 'title');
    say(text, t('swarm.draw.text'), 'placeholder');
    say(keep, t('swarm.draw.background'), 'title');
    say(speed, t('swarm.draw.speed'), 'title');
    let pen: [number, number] | null = null;
    const spot = (e: PointerEvent): [number, number] => { const r = paper.getBoundingClientRect(); return [(e.clientX - r.left) * W / r.width, (e.clientY - r.top) * H / r.height]; };
    paper.addEventListener('pointerdown', (e) => { paper.setPointerCapture(e.pointerId); pen = spot(e); ink.globalCompositeOperation = rub.checked ? 'destination-out' : 'source-over'; ink.fillStyle = color.value; ink.beginPath(); ink.arc(...pen, 5, 0, 7); ink.fill(); });
    paper.addEventListener('pointermove', (e) => { if (!pen) return; const next = spot(e); ink.strokeStyle = color.value; ink.lineWidth = 10; ink.lineCap = 'round'; ink.beginPath(); ink.moveTo(...pen); ink.lineTo(...next); ink.stroke(); pen = next; });
    const wipe = () => { ink.globalCompositeOperation = 'source-over'; ink.clearRect(0, 0, W, H); };
    const refine = () => { if (!this.photo) return; wipe(); ink.drawImage(cut(this.photo, +keep.value, outline.checked), 0, 0); this.sketch(); };
    paper.addEventListener('pointerup', () => { pen = null; this.photo = null; this.sketch(); });
    text.addEventListener('input', () => { this.photo = null; wipe(); if (text.value.trim()) ink.drawImage(writing(text.value.trim(), color.value), 0, 0); this.sketch(); });
    this.load = async (blob) => {
      try { this.photo = await fit(blob); } catch { return this.app.host.toast(t('swarm.draw.not_a_picture')); }
      text.value = ''; refine(); this.find('.fly-now').scrollIntoView({ block: 'nearest' });
    };
    file.addEventListener('change', () => { if (file.files![0]) this.load(file.files![0]); file.value = ''; });
    keep.addEventListener('input', refine); outline.addEventListener('change', refine);
    open.addEventListener('change', async () => {
      try {
        const given = JSON.parse(await open.files![0].text()), film: Shot[] = [];
        if (!Array.isArray(given.scenes) || !given.scenes.length || given.scenes.length > 30) throw 0;
        for (const one of given.scenes) {
          const [, bytes] = /^data:image\/png;base64,([A-Za-z0-9+/=]+)$/.exec(one.image)!;
          film.push({ image: await fit(new Blob([Uint8Array.from(atob(bytes), (c) => c.charCodeAt(0))], { type: 'image/png' })), hold: Math.min(600, Math.max(0, +one.hold || 0)), dots: {} });
        }
        this.film = film; this.loop = !!given.loop; this.speed = Math.min(3, Math.max(.5, +given.speed || 2)); speed.value = String(this.speed); loop.checked = this.loop; this.changed();
      } catch { this.app.host.toast(t('swarm.draw.not_a_show')); }
      open.value = '';
    });
    speed.addEventListener('input', () => { this.speed = +speed.value; this.changed(); }); loop.addEventListener('change', () => { this.loop = loop.checked; this.changed(); });
    return {
      'choose-picture': () => file.click(),
      'clear-paper': () => { wipe(); this.photo = null; text.value = ''; this.sketch(); },
      'fly-paper': () => this.now(paper),
      'add-scene': () => { if (this.film.length >= 30) return; const image = blank(); image.getContext('2d')!.drawImage(paper, 0, 0); this.film.push({ image, hold: 4, dots: {} }); this.changed(); this.app.host.toast(t('swarm.draw.added', this.film.length)); },
      'open-show': () => open.click(),
      'save-show': () => { const a = element('a'), url = URL.createObjectURL(new Blob([JSON.stringify({ speed: this.speed, loop: this.loop, scenes: this.film.map((one) => ({ image: one.image.toDataURL(), hold: one.hold })) })], { type: 'application/json' })); a.href = url; a.download = 'show.json'; a.click(); setTimeout(() => URL.revokeObjectURL(url), 1000); },
    };
  }
  /** 파일 고르기 · 끌어다 놓기 · 붙여넣기 */
  load!: (blob: Blob) => Promise<void>;
  // 길게 눌러야 뜬다 (마우스 · Enter)
  private launching() {
    const go = this.find<HTMLButtonElement>('.launch');
    say(go, t('swarm.show.hold_to_launch'), 'title');
    let held = 0;
    const down = () => { if (go.disabled || held) return; go.classList.add('held'); held = window.setTimeout(() => { up(); this.launch(); }, 800); }, up = () => { clearTimeout(held); held = 0; go.classList.remove('held'); };
    go.addEventListener('contextmenu', (e) => e.preventDefault());  // 휴대폰의 길게 누르기
    go.addEventListener('pointerdown', down); for (const name of ['pointerup', 'pointerleave', 'pointercancel', 'blur', 'keyup']) go.addEventListener(name, up);
    go.addEventListener('keydown', (e) => { if (e.key === 'Enter') { e.preventDefault(); if (!e.repeat) down(); } });
  }
  private changed() {
    this.version++; this.find('.tell').textContent = `${this.speed.toFixed(1)} m/s`;
    this.find('.strip').replaceChildren(...this.film.map((one, i) => {
      const row = element('div', 'sw-scene'), hold = element('input'), box = element('label', 'sw-line'), remove = element('button', '', '✕');
      row.draggable = true; Object.assign(hold, { type: 'number', min: 0, max: 600, step: 1, value: one.hold }); say(hold, t('swarm.draw.hold'), 'title');
      hold.addEventListener('change', () => { one.hold = Math.min(600, Math.max(0, +hold.value || 0)); this.changed(); });
      box.append(hold, element('span', 'sw-dim', t('swarm.draw.seconds')));
      remove.type = 'button'; remove.addEventListener('click', () => { this.film.splice(i, 1); this.changed(); });
      row.append(element('span', 'sw-dim', `${i + 1}`), one.image, box, remove);
      say(remove, t('swarm.draw.remove'), 'title'); remove.style.padding = '2px';
      row.addEventListener('dragstart', (e) => { this.moving = i; e.dataTransfer!.effectAllowed = 'move'; });
      row.addEventListener('dragover', (e) => { if (this.moving == null) return; e.preventDefault(); row.classList.add('over'); }); row.addEventListener('dragleave', () => row.classList.remove('over')); row.addEventListener('dragend', () => { this.moving = null; });
      row.addEventListener('drop', (e) => { e.preventDefault(); if (this.moving == null) return; this.film.splice(i, 0, ...this.film.splice(this.moving, 1)); this.moving = null; this.changed(); });
      return row;
    }));
  }

  // 그림 한 장 → 장면. 고른 드론의 가운데에, 남쪽 (관객) 에서 바로 보이게 세운다
  private scene(one: Shot, names: string[]): Scene | null {
    const n = names.length;
    if (!(n in one.dots)) one.dots[n] = sample(one.image, n);
    const dots = one.dots[n];
    if (!dots) return null;
    const k = SPACING / dots.size, low = Math.min(...dots.points.map((p) => p[1])), c = this.app.middle(names).map((v) => Math.round(v));
    return { points: dots.points.map((p) => round([c[0] + p[0] * k, c[1], FLOOR + (p[1] - low) * k])), colors: dots.colors.map(round), hold: one.hold };
  }
  // 그림판이 드론으로는 어떻게 보이나: 띄우기 전에. 고른 것이 없으면 모두로 센다
  private sketch() {
    const names = this.app.chosen(), n = names.length || this.app.state.drones.size, seen = n ? sample(this.paper, n) : null, g = this.find<HTMLCanvasElement>('.sw-dots').getContext('2d')!;
    this.drawnFor = n; this.find<HTMLButtonElement>('.fly-now').disabled = !seen;
    g.clearRect(0, 0, W, H); say(this.find('.with-drones'), t('swarm.draw.with_drones', n));
    if (!seen) return;
    seen.points.forEach(([x, y], i) => { const at = [W / 2 + x, H / 2 - y] as const, c = seen.colors[i].map((v) => Math.round(v * 255)).join(), glow = g.createRadialGradient(...at, 0, ...at, 7); glow.addColorStop(0, `rgb(${c})`); glow.addColorStop(.3, `rgba(${c},.8)`); glow.addColorStop(1, `rgba(${c},0)`); g.fillStyle = glow; g.beginPath(); g.arc(...at, 7, 0, 7); g.fill(); });
  }
  // 그림 하나를 바로. 고른 것이 없으면 모두로
  now(image: HTMLCanvasElement) {
    if (!this.app.chosen().length) this.app.pickAll();
    const names = this.app.chosen(), scene = names.length ? this.scene({ image, hold: 0, dots: {} }, names) : null;
    if (scene) this.app.send(names, [scene], { speed: 2 }), this.app.look(scene.points); else this.app.host.toast(names.length ? t('swarm.draw.too_little') : t('swarm.order.choose_first'));
  }

  // ---- 점검 ----
  update(open: boolean, drawing: boolean) {  // 0.2 초마다
    const { app } = this, names = app.chosen(), drone = (name: string) => app.state.drones.get(name)!;
    if (drawing && this.drawnFor !== (names.length || app.state.drones.size)) this.sketch();
    if (!open || this.flying) return this.drawList(names);
    const key = names.join() + this.version, still = names.every((n) => drone(n).v < .5);
    // 떠 있는 드론은 바람에 흔들린다: 그보다 크게 움직였을 때만 다시 셈한다
    const { plan } = this, moved = !!plan && names.some((n, i) => plan.from[i] && app.far(drone(n).p, plan.from[i]) > .6);
    if (names.length && this.film.length && (key !== this.key || (moved && still)) && performance.now() - this.asked > 400) {
      this.key = key; this.asked = performance.now(); this.cursor = null;
      const scenes = this.film.map((one) => this.scene(one, names)), good = scenes.filter((s) => s !== null);
      const order = { id: app.id(), units: names, scenes: good, loop: this.loop, speed: this.speed };
      this.plan = { id: order.id, order, from: names.map((n) => drone(n).p), refused: good.length < scenes.length ? t('swarm.draw.too_little') : '' };
      if (!this.plan.refused) app.tell('swarm/check', order);
    }
    if (!names.length || !this.film.length) this.plan = null, this.key = '';
    if (this.plan) this.plan.moved = moved;
    this.drawList(names);
  }
  heard(told: Preview) {  // swarm/preview. 두 조장이 답한다: 먼저 온 것
    if (!this.plan || told.id !== this.plan.id || this.plan.seen || this.plan.refused) return;
    if (told.refused) return void (this.plan.refused = String(told.refused));
    const { order } = this.plan;
    this.plan.seen = {
      ...told,
      colors: told.legs.map((leg) => { const at = told.tracks[Math.min(told.tracks.length - 1, Math.ceil(leg.arrive / told.step))], s = order.scenes[leg.scene]; return order.units.map((_, i) => { let best = 0, d = 1e9; s.points.forEach((p, j) => { const e = this.app.far(p, [at[3 * i], at[3 * i + 1], at[3 * i + 2]]); if (e < d) d = e, best = j; }); return s.colors![best]; }); }),
      near: Math.min(...told.nearest),
      fast: Math.max(...told.fastest),
      out: Math.max(...told.tracks.flatMap((row) => row.map((v, i) => (i % 3 === 2 ? v - CEILING : Math.abs(v) - FENCE)))),
    };
  }
  private drawList(names: string[]) {
    const { app, plan } = this, { drones } = app.state, seen = plan?.seen, of = (n: string): Drone => drones.get(n)!, bad = names.filter((n) => app.state.level(n, of(n))), spare = app.alive().length;
    const wait = plan && !plan.refused ? '…' : '–', number = (what: Said, good: (s: Seen) => boolean, text: (s: Seen) => string): [number, Said, string] => [seen && good(seen) ? 0 : 2, what, seen ? text(seen) : wait];
    const cells = names.map((n) => of(n).battery).filter((v) => v !== null), least = cells.length && cells.length === names.length ? Math.min(...cells) : null, needs = .15 + (plan?.order.loop ? .15 : (seen?.duration ?? 0) / 600);  // 10 분에 다 쓴다고 넉넉히 보고 15 % 를 남긴다
    const rows: [number, Said, string][] = [
      [names.length && !bad.length ? 0 : 2, t('swarm.show.drones_ready'), `${names.length - bad.length} / ${names.length}`],
      [least === null ? 1 : least >= needs ? 0 : 2, t('swarm.show.battery', Math.ceil(needs * 100)), app.state.percent(least)],
      [spare > 1 ? 0 : spare ? 1 : 2, t('swarm.show.leaders_ready'), `${spare}`],
      [seen && !plan!.moved ? 0 : 2, t('swarm.show.flown_by_sum'), plan?.refused ? '✕' : seen ? clock(seen.duration) : wait],
      number(t('swarm.show.nearest', SAFE), (s) => s.near >= SAFE, (s) => `${s.near.toFixed(2)} m`),
      number(t('swarm.show.fastest', 3), (s) => s.fast <= 3, (s) => `${s.fast.toFixed(1)} m/s`),
      number(t('swarm.show.inside', FENCE, CEILING), (s) => s.out <= 0, (s) => (s.out <= 0 ? '✓' : `+${s.out.toFixed(1)} m`)),
    ];
    const key = JSON.stringify([rows, plan?.refused]);
    this.ready = rows.every((r) => r[0] < 2);
    this.find<HTMLButtonElement>('.launch').disabled = !this.ready || !!this.flying;
    if (key === this.shown) return;
    this.shown = key;
    if (plan?.refused) rows.push([2, plan.refused, '']);
    this.find('.sw-check').replaceChildren(...rows.map(([level, what, value]) => { const row = element('div'); row.dataset.level = String(level); row.append(element('i', '', ['✓', '!', '✕'][level]), element('span', '', what)); if (value) row.append(element('b', 'sw-num', value)); return row; }));
  }
  private launch() { if (this.ready && !this.flying) this.cursor = null, this.app.order(this.plan!.order); }

  // ---- 시간표 ----
  private times() {
    const { canvas } = this;
    const scrub = (e: PointerEvent) => { const r = canvas.getBoundingClientRect(), seen = this.plan?.seen; if (seen) this.playing = null, this.cursor = Math.max(0, Math.min(seen.duration, (e.clientX - r.left - 74) / (r.width - 84) * seen.duration)); };
    canvas.addEventListener('pointerdown', (e) => { canvas.setPointerCapture(e.pointerId); scrub(e); }); canvas.addEventListener('pointermove', (e) => { if (e.buttons & 1) scrub(e); });
    canvas.addEventListener('dblclick', () => { this.cursor = null; });
    return {
      'pause-show': () => { const f = this.flying; if (f) this.app.tell('swarm/order', { [f.paused ? 'resume' : 'pause']: f.id }); },
      'play-ghost': () => { this.playing = this.playing ? null : { when: performance.now(), from: this.cursor ?? 0 }; },
    };
  }
  plans(list: Flight[]) { this.flying = (this.plan?.seen && list.find((p) => p.id === this.plan!.id)) || null; if (!this.flying) return; this.playing = null; this.cursor = null; }
  reach() { const { plan } = this; return plan?.seen ? plan.seen.legs.flatMap((l) => plan.order.scenes[l.scene].points) : []; }
  // 지금 쇼의 어디인가 (s). 도는 쇼는 첫 장면으로 돌아온 다음부터 되풀이한다
  private at() {
    const f = this.flying, seen = this.plan?.seen;
    if (!f || !seen) return null;
    const now = Math.max(0, Math.min(f.paused || Infinity, Date.now() / 1000) - f.start), first = seen.legs[0].leave, last = seen.legs.at(-1)!.leave;
    return now <= last ? now : this.loop ? first + (now - first) % (last - first) : last;
  }
  ghost(): Ghost | null {
    const seen = this.plan?.seen;
    if (this.playing && seen) { this.cursor = this.playing.from + (performance.now() - this.playing.when) / 1000; if (this.cursor >= seen.duration) this.playing = null, this.cursor = null; }
    const { cursor } = this;
    if (!seen || cursor === null) return null;
    const k = Math.min(seen.tracks.length - 1.001, cursor / seen.step), a = seen.tracks[Math.floor(k)], b = seen.tracks[Math.floor(k) + 1], f = k % 1, n = this.plan!.order.units.length, leg = Math.max(0, seen.legs.findLastIndex((l) => l.depart <= cursor));
    const point = (row: number[], i: number) => [row[3 * i], row[3 * i + 1], row[3 * i + 2]], from = Math.max(0, Math.floor(seen.legs[leg].depart / seen.step)), to = Math.min(seen.tracks.length - 1, Math.ceil(seen.legs[leg].arrive / seen.step));
    return { points: Array.from({ length: n }, (_, i) => point(a, i).map((v, j) => v + (b[3 * i + j] - v) * f)), colors: seen.colors[leg], paths: Array.from({ length: n }, (_, i) => [point(seen.tracks[from], i), point(seen.tracks[to], i)]) };
  }
  drawTimeline() {
    const { canvas } = this, r = canvas.parentElement!.getBoundingClientRect(), ratio = Math.min(2, window.devicePixelRatio || 1), g = canvas.getContext('2d')!, seen = this.plan?.seen, f = this.flying;
    if (!r.width) return;
    if (canvas.width !== Math.round(r.width * ratio) || canvas.height !== Math.round(r.height * ratio)) canvas.width = Math.round(r.width * ratio), canvas.height = Math.round(r.height * ratio);
    g.setTransform(ratio, 0, 0, ratio, 0, 0); g.clearRect(0, 0, r.width, r.height); g.font = '11px system-ui'; g.textBaseline = 'middle';
    const halt = this.find<HTMLButtonElement>('.halt'), play = this.find<HTMLButtonElement>('.play'), what = this.find('.what');
    halt.disabled = !f; say(halt, f?.waiting ? t('swarm.show.without') : f?.paused ? t('swarm.show.resume') : t('swarm.show.pause')); play.disabled = !seen || !!f; play.classList.toggle('on', !!this.playing);
    const live = this.at(), now = this.cursor ?? live;
    if (!seen) { what.textContent = tr('swarm.show.nothing_yet'); return; }
    const x = (s: number) => 74 + s / seen.duration * (r.width - 84), leg = seen.legs.findLastIndex((l) => l.depart <= (now ?? 0)), one = seen.legs[Math.max(0, leg)];
    const state = f ? (f.waiting ? tr('swarm.show.is_waiting') : f.paused ? tr('swarm.show.is_paused') : tr('swarm.show.is_flying')) : now !== null ? tr('swarm.show.is_ghost') : tr('swarm.show.is_ready');
    what.textContent = `${state} · ${clock(now ?? 0)} / ${clock(seen.duration)} · ${tr('swarm.show.scene', one.scene + 1, this.plan!.order.scenes.length)} · ${(now ?? 0) < one.arrive ? tr('swarm.show.moving') : tr('swarm.show.holding')}`;
    [...this.find('.strip').children].forEach((row, i) => row.classList.toggle('now', now !== null && i === one.scene));
    // 장면
    g.fillStyle = '#8b9cb8'; g.fillText(tr('swarm.show.scenes'), 8, 24);
    for (const l of seen.legs) {
      g.fillStyle = '#16233a'; g.fillRect(x(l.depart), 6, x(l.arrive) - x(l.depart) - 1, 36);
      g.fillStyle = '#24528f'; g.fillRect(x(l.arrive), 6, Math.max(2, x(l.leave) - x(l.arrive) - 1), 36);
      const image = this.film[l.scene]?.image, wide = Math.min(52, x(l.leave) - x(l.depart) - 6);
      if (image && wide > 14) g.drawImage(image, x(l.arrive) - wide / 2, 8, wide, wide * H / W);
    }
    // 가까움 · 빠르기: 저마다의 줄에
    const chart = (y: number, high: number, values: number[], top: number, limit: number, over: boolean, label: string, tint: string, unit: string) => {
      g.fillStyle = '#8b9cb8'; g.fillText(label, 8, y + 9);
      const k = Math.min(values.length - 1, Math.round((now ?? 0) / seen.step)), v = values[k], place = (value: number) => y + high - Math.min(1, value / top) * high;
      g.fillStyle = (over ? v > limit : v < limit) ? '#ff5c5c' : '#dce7f7'; g.fillText(`${v.toFixed(2)} ${unit}`, 8, y + 23);
      g.strokeStyle = '#22304a'; g.lineWidth = 1; g.beginPath(); g.moveTo(74, y + high); g.lineTo(r.width - 10, y + high); g.stroke();
      g.strokeStyle = '#ff5c5c'; g.setLineDash([4, 4]); g.beginPath(); g.moveTo(74, place(limit)); g.lineTo(r.width - 10, place(limit)); g.stroke(); g.setLineDash([]);
      g.strokeStyle = tint; g.lineWidth = 2; g.beginPath(); values.forEach((value, i) => { if (i * seen.step <= seen.duration) g.lineTo(x(i * seen.step), place(value)); }); g.stroke();
    };
    const each = Math.max(18, (r.height - 60) / 2);
    chart(48, each, seen.nearest, 1.2, SAFE, false, tr('swarm.show.gap'), '#5aa9ff', 'm');
    chart(54 + each, each, seen.fastest, 3.3, 3, true, tr('swarm.show.speed'), '#b48cff', 'm/s');
    if (now !== null) { g.strokeStyle = this.cursor !== null ? '#ffffff' : '#60ff96'; g.lineWidth = 2; g.beginPath(); g.moveTo(x(now), 2); g.lineTo(x(now), r.height - 2); g.stroke(); }
  }
}
