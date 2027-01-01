import { t } from 'srf-viz/i18n';
import { told } from './Fleet.ts';
import defineRts, { type Rts } from './Rts.ts';

interface Spot { x: number; y: number }
interface Pose extends Spot { yaw: number }
/** 끄는 중: a 에서 b 까지 (지도 좌표) */
interface Drag { a: Spot; b: Spot; shift: boolean }
/** 서버 RtsNode 가 아는 로봇 하나. queue = 지금 가는 곳부터 남은 곳 */
interface Drive { state: string; why?: string; queue?: Pose[] }
/** error = 멈추라는 말이 안 닿은 로봇 */
interface Stopped { ok?: boolean; error?: string }

// app '' = 이 viz 에게. 안 적으면 기준 ★ 의 것이 되어, 노드가 내는 토픽 (group) 도 그 로봇에게만 간다
type Mine = SrfViz.CallOptions & { app: '' };
export type RtsHost = {
  callService(name: 'rts/go', request: object, options: Mine): Promise<{ refused?: Record<string, string>; placed?: number; map?: boolean }>;
  callService(name: 'rts/stop' | 'rts/stop_all', request: object, options: Mine): Promise<Stopped>;
  callService(name: 'rts/status', request: object, options: Mine): Promise<Record<string, Drive>>;
  callService(name: 'group/status', request: object, options: Mine): Promise<Record<string, string[]>>;
  callService(name: 'group/save', request: object, options: Mine): Promise<{ ok?: boolean; error?: string }>;
  subscribe(name: 'srf/apps', callback: (message: { data: string }, origin: string) => void, options?: SrfViz.TopicOptions): () => void;
  selectAllTargets(): void;
} & SrfViz.Host;

/** 다른 플러그인 (GroupPlugin.ts) 이 쓰는 것. 로봇은 이름으로 */
export interface RtsApi {
  chosen(): string[];
  choose(names: string[], what: SrfViz.Said): void;
  stop(names: string[]): void;
}

const LIVE_MS = 5000;  // srf/apps 소식이 이만큼 없으면 끊긴 로봇 (srf-viz Apps 탭과 같다)
const PICK_PX = 14;    // 클릭이 로봇에서 이만큼 (화면 px) 안이면 그 로봇
const PICK_M = 0.25;   // … 또는 이만큼 (m) 안
const DRAG_PX = 5;     // 이보다 덜 끌면 클릭
const AIM_M = 0.15;    // 오른쪽 끌기가 이보다 길면 도착 방향
const SELECT = '#ffd84a';
const ROUTE = '#5ad1ff';
const STATE: Record<string, (drive: Drive) => SrfViz.Said> = {
  going: ({ queue }) => t('multi-control-ws.rts.on_the_way_places_left', queue?.length ?? 0),
  failed: () => t('multi-control-ws.rts.failed'),
  stopped: () => t('multi-control-ws.fleet.stopped'),
  unstopped: () => t('multi-control-ws.rts.the_stop_did_not_arrive'),
  taken: () => t('multi-control-ws.rts.a_mission_took_it_over'),
};

const nameOf = (tag: string) => tag.split('#')[0];

/** srf/apps 로 소식이 오는 로봇: 꼬리표 "이름#id" → 마지막 소식 (이 viz 는 뺀다) */
export class Heard {
  private readonly at = new Map<string, number>();

  constructor(host: Pick<RtsHost, 'subscribe'>) {
    host.subscribe('srf/apps', ({ data }, origin) => {
      try {
        const { app } = JSON.parse(data);
        if (app && app !== 'viz' && origin) this.at.set(origin, Date.now());
      } catch { /* 못 읽은 소식 */ }
    }, { allOrigins: true });
  }

  has(tag: string) { return this.at.has(tag); }
  live(tag: string) { return Date.now() - (this.at.get(tag) ?? 0) < LIVE_MS; }
  /** 이름 → 지금 붙어 있는 꼬리표: 다시 켠 로봇은 id 가 바뀌어 옛 꼬리표가 남는다. 가장 최근 것 */
  tagsOf(names: string[]) {
    const best = new Map<string, string>();
    for (const [tag, at] of this.at) {
      const name = nameOf(tag);
      if (names.includes(name) && this.live(tag) && (this.at.get(best.get(name) ?? '') ?? 0) < at) best.set(name, tag);
    }
    return [...best.values()];
  }
}

/**
 * RTS 조작 (2D 지도, 여러 로봇): 지도 위쪽 "RTS" 단추로 켠다. 목표는 viz 중앙 서버의 RtsNode (viz/nodes/rts) 가 로봇마다 navigate_to_pose 로 보낸다.
 *   왼쪽 클릭 = 로봇 고르기 (빈 곳 = 풀기) · 왼쪽 끌기 = 상자 안 로봇 · Shift = 더하기 · 빼기
 *   오른쪽 클릭 = 고른 로봇들이 그 점 둘레에 살짝 떨어져 모인다 (자리는 서버가 지도 빈 칸 · 다른 로봇을 피해 정한다) · 끌기 = 도착 방향 · Shift = 경유지 이어 붙이기
 *   S = 고른 로봇 정지 · Esc = 전체 정지 (RTS 목표 모두 + 미션) · Shift+숫자 = 무리 저장 · 숫자 = 무리 고르기 (무리는 서버의 GroupNode 가 가진다)
 *   고른 로봇 하나 (마지막에 고른 것) 를 기준 ★ 으로 한다: 다른 패널이 그 로봇을 보인다. 사람이 ★ 을 바꾸면 그 로봇을 고른다.
 *   켜져 있는 동안 왼쪽 끌기는 상자 고르기라, 지도 옮기기는 가운데 단추 끌기.
 *   로봇들이 같은 지도 (Fleet 의 공유 지도) 위에 있다고 본다. 로봇마다 다른 지도면 같은 점이 다른 곳이다.
 */
export class RtsPlugin implements SrfViz.PluginDefinition {
  private readonly chosen = new Set<string>();       // 꼬리표
  private readonly poses = new Map<string, Pose>();  // 꼬리표 → 지도 좌표 (이 화면에 그린 로봇만)
  private readonly heard: Heard;
  private primary = '';                              // 고른 것 가운데 기준 ★ 으로 하는 것
  private syncing = false;                           // ★ 을 이쪽에서 바꾸는 중
  private groups: Record<string, string[]> = {};
  private drives: Record<string, Drive> = {};
  private view: SrfViz.View2d | null = null;         // 마지막 2D 그리기의 것
  private box: Drag | null = null;                   // 왼쪽 끌기
  private aim: Drag | null = null;                   // 오른쪽 끌기
  private canvas: HTMLCanvasElement | null = null;   // 오른쪽을 누른 지도
  private message: SrfViz.Said = '';
  private bad = false;
  private panel: Rts | null = null;                  // 보이는 동안

  readonly menu: SrfViz.PluginMenu<Rts> = {
    title: t('multi-control-ws.rts.rts_several_apps'), allApps: true,
    // 2D 지도는 대상인 로봇만 그린다: 안 보이는 로봇은 누를 수 없으니, 붙은 로봇을 모두 대상에 넣는 단추 (showAll)
    factory: ({ window }) => Object.assign(window.document.createElement(defineRts(window)) as Rts,
      { stop: () => void this.stopChosen(), stopAll: () => void this.stopAll(), showAll: () => this.host.selectAllTargets() }),
    connected: (_, panel) => { this.panel = panel; this.show(); },
    disconnected: () => { this.panel = null; },
  };

  readonly overlays: SrfViz.Overlay[] = [
    { key: 'rts', label: t('multi-control-ws.rts.rts_several_apps'), tool: 'RTS', visible: false, order: 90, draw2d: (context, view) => this.drawRobot(context, view) },
    { once: true, order: 91, draw2d: (context, view) => this.drawDrag(context, view) },
  ];

  readonly api: RtsApi = {
    chosen: () => (this.on() ? [...this.chosen].map(nameOf) : []),
    choose: (names, what) => {
      if (this.turnOn()) this.choose(names, what);
      else this.answer(t('multi-control-ws.rts.open_the_2d_map_and'), true);
    },
    stop: (names) => {
      const tags = this.heard.tagsOf(names);
      if (tags.length) void this.stop(tags);
      else this.answer(t('multi-control-ws.rts.no_app_of_it_is'), true);
    },
  };

  constructor(private readonly host: RtsHost) {
    this.heard = new Heard(host);
    host.references.subscribe(() => this.onReference());
    host.addMapTool({
      active: () => this.on(),
      down: (world, { shiftKey }) => { this.box = { a: world, b: world, shift: shiftKey }; },
      move: (world) => { if (this.box) this.box.b = world; },
      up: (world) => { const { box } = this; this.box = null; if (box) this.pick(box.a, world, box.shift); },
      cancel: () => { this.box = null; },
    });
    this.listenRight();
    host.window.addEventListener('keydown', (event) => this.key(event), { capture: true });
    host.window.setInterval(() => this.refresh(), 500);
  }

  private on() { return this.host.settings.rts === true; }
  private label(tag: string) { return this.host.appLabel(tag) || tag; }
  private live(tag: string) { return this.heard.live(tag) && this.poses.has(tag); }
  private answer(text: SrfViz.Said, bad = false) { this.message = text; this.bad = bad; this.show(); }

  private async refresh() {
    if (!this.on()) return;
    for (const tag of [...this.chosen]) if (!this.heard.has(tag)) this.chosen.delete(tag);
    const { host } = this;
    this.drives = await host.callService('rts/status', {}, { timeoutMs: 3000, app: '' }).catch(() => null) ?? this.drives;  // viz 가 다시 붙는 중이면 다음 번에
    this.groups = await host.callService('group/status', {}, { timeoutMs: 3000, app: '' }).catch(() => null) ?? this.groups;
    this.show();
  }

  private show() {
    this.star();
    const { chosen } = this;
    this.panel?.show({
      chosen: chosen.size ? t('multi-control-ws.rts.chosen_right_click_the_map', chosen.size, [...chosen].map((tag) => this.label(tag)).join(', ')) : t('multi-control-ws.rts.nothing_is_chosen'),
      // 다시 켠 로봇의 옛 꼬리표는 보이지 않는다
      notes: Object.entries(this.drives).filter(([tag, { state }]) => state && state !== 'done' && this.heard.has(tag)).map(([tag, drive]) => ({
        text: t((tr) => `${this.label(tag)}: ${tr(STATE[drive.state]?.(drive) ?? drive.state)}${drive.why ? ` — ${tr(told(drive.why))}` : ''}`),
        bad: drive.state === 'failed' || drive.state === 'unstopped',
      })),
      message: this.message, bad: this.bad,
    });
  }

  // ---- 기준 ★ ----
  /** ★ 만 바꾼다 (코어가 대상에 넣는다). 다른 대상은 빼지 않는다: 빼면 코어가 그 로봇에게 teleop 0 을 보내, 가는 중인 로봇이 잠깐 선다 */
  private star() {
    if (!this.on() || !this.chosen.size) return;
    if (!this.chosen.has(this.primary)) [this.primary] = this.chosen;
    if (this.host.reference() === this.primary) return;
    this.syncing = true;
    try { this.host.setReference(this.primary); } finally { this.syncing = false; }
  }

  /** 사람이 ★ 을 바꿨다: 그 로봇을 고른다 (이미 고른 로봇이면 고르기는 그대로) */
  private onReference() {
    const tag = this.host.reference();
    if (this.syncing || !this.on() || !this.heard.has(tag)) return;
    if (!this.chosen.has(tag)) { this.chosen.clear(); this.chosen.add(tag); }
    this.primary = tag;
    this.show();
  }

  // ---- 고르기 ----
  private near(at: Spot) {
    let best = '', least = Math.max(PICK_M, PICK_PX / (this.view?.scale ?? 50));
    for (const [tag, pose] of this.poses) {
      const distance = Math.hypot(pose.x - at.x, pose.y - at.y);
      if (distance <= least && this.live(tag)) { best = tag; least = distance; }
    }
    return best ? [best] : [];
  }

  private pick(a: Spot, b: Spot, shift: boolean) {
    const { chosen } = this, click = Math.hypot(a.x - b.x, a.y - b.y) * (this.view?.scale ?? 50) < DRAG_PX;
    const between = (one: number, other: number, value: number) => value >= Math.min(one, other) && value <= Math.max(one, other);
    const hits = click ? this.near(b) : [...this.poses].filter(([tag, { x, y }]) => this.live(tag) && between(a.x, b.x, x) && between(a.y, b.y, y)).map(([tag]) => tag);
    if (!shift) chosen.clear();
    for (const tag of hits) if (shift && click && chosen.has(tag)) chosen.delete(tag); else chosen.add(tag);  // Shift+클릭 = 빼기
    if (click && hits.length && chosen.has(hits[0])) [this.primary] = hits;  // 상자면 앞의 ★ 그대로
    this.show();
  }

  private choose(names: string[], what: SrfViz.Said) {
    const { chosen } = this;
    chosen.clear();
    for (const tag of this.heard.tagsOf(names)) chosen.add(tag);
    this.primary = [...chosen][0] ?? '';
    const missing = names.length - chosen.size;
    this.answer(t('multi-control-ws.rts.chosen_apps_left_out', what, chosen.size, missing), missing > 0);
  }

  // shortcut: 꺼져 있으면 2D 지도 위쪽 RTS 단추를 대신 누른다 (코어에 표시를 켜는 플러그인 API 가 없다)
  private turnOn() {
    if (!this.on()) this.host.window.document.querySelector<HTMLElement>('[data-setting="rts"]')?.click();
    return this.on();
  }

  // ---- 오른쪽 클릭 · 끌기 = 이동 ----
  // shortcut: 코어는 왼쪽 단추만 지도 도구에 넘기고 다른 단추는 지도 옮기기로 쓴다. 켜져 있으면 오른쪽 단추를 캡처 단계에서 먼저 받는다 (코어에 오른쪽 단추 도구가 생기면 그리로 옮긴다)
  private listenRight() {
    const { window } = this.host, on = (type: 'pointerdown' | 'pointermove' | 'pointerup', run: (event: PointerEvent) => void) => window.addEventListener(type, run, { capture: true });
    on('pointerdown', (event) => {
      if (event.button !== 2 || !this.on() || !(event.target instanceof window.HTMLCanvasElement) || !event.target.closest('srf-viz-map-scene')) return;
      this.canvas = event.target;
      const world = this.worldOf(event);
      if (!world) return;
      event.preventDefault();
      event.stopImmediatePropagation();
      this.aim = { a: world, b: world, shift: event.shiftKey };
    });
    on('pointermove', (event) => { if (this.aim) this.aim.b = this.worldOf(event) ?? this.aim.b; });
    on('pointerup', (event) => {
      const { aim } = this;
      if (!aim || event.button !== 2) return;
      this.aim = null;
      void this.go(aim);
    });
    window.addEventListener('blur', () => { this.aim = null; });  // 창을 떠났다: 아무것도 보내지 않는다
  }

  private worldOf({ clientX, clientY }: PointerEvent) {
    const { left, top } = this.canvas!.getBoundingClientRect();
    return this.view?.screenToWorld(clientX - left, clientY - top);
  }

  private yawOf({ a, b }: Drag) { return Math.hypot(b.x - a.x, b.y - a.y) > AIM_M ? Math.atan2(b.y - a.y, b.x - a.x) : null; }

  /** 로봇마다 떠나는 자리 (경유지면 줄의 마지막 점) 와 찍은 점 · 방향 */
  private async go(aim: Drag) {
    const { a, shift } = aim;
    const robots = [...this.chosen].filter((tag) => this.live(tag)).map((tag) => {
      const { x, y, yaw } = (shift ? this.drives[tag]?.queue?.at(-1) : null) ?? this.poses.get(tag)!;
      return { app: tag, x, y, yaw };
    });
    if (!robots.length) { this.answer(t('multi-control-ws.rts.nothing_is_chosen'), true); return; }
    try {
      const { refused = {}, placed = 0, map } = await this.host.callService('rts/go', { append: shift, gather: { x: a.x, y: a.y, yaw: this.yawOf(aim) }, robots }, { timeoutMs: 10000, app: '' });
      const at = [placed, a.x.toFixed(2), a.y.toFixed(2)], sent = shift ? t('multi-control-ws.rts.added_a_stop_apps', ...at) : t('multi-control-ws.rts.apps_gather_around', ...at);
      const why = Object.entries(refused);
      if (why.length) this.answer(t((tr) => why.map(([tag, text]) => `${this.label(tag)}: ${tr(told(text))}`).join(' · ')), true);
      else if (map === false) this.answer(t((tr) => `${tr(sent)}. ${tr('multi-control-ws.rts.no_map_yet_walls_are')}`), true);
      else this.answer(sent);
    } catch (error) {
      this.answer(t((tr) => `${tr('multi-control-ws.rts.not_sent')}: ${(error as Error).message}`), true);
    }
  }

  // ---- 정지 ----
  private async stopChosen() {
    if (this.chosen.size) await this.stop([...this.chosen]);
    else this.answer(t('multi-control-ws.rts.nothing_is_chosen'), true);
  }

  private async stop(apps: string[]) { await this.told(this.host.callService('rts/stop', { apps }, { timeoutMs: 5000, app: '' }), t('multi-control-ws.rts.stopped_apps', apps.length)); }

  private async stopAll() {
    const done = t('multi-control-ws.rts.stopped_every_rts_goal_and');
    if (await this.told(this.host.callService('rts/stop_all', {}, { timeoutMs: 5000, app: '' }), done)) this.host.toast(done);
  }

  /** 멈췄으면 true, 아니면 안 닿은 로봇을 보인다 */
  private async told(asked: Promise<Stopped>, done: SrfViz.Said) {
    const reply = await asked.catch((error: Error): Stopped => ({ error: error.message }));
    this.answer(reply.ok ? done : t((tr) => `${tr('multi-control-ws.rts.not_stopped')}: ${tr(told(reply.error ?? ''))}`), !reply.ok);
    return reply.ok === true;
  }

  // ---- 글쇠: 켜져 있을 때만. S 는 고른 로봇이 있을 때만 (없으면 teleop 의 뒤로) ----
  private key(event: KeyboardEvent) {
    const { window } = this.host, { target } = event;
    if (!this.on() || event.ctrlKey || event.metaKey || event.altKey) return;
    if ([window.HTMLInputElement, window.HTMLSelectElement, window.HTMLTextAreaElement].some((kind) => target instanceof kind)) return;
    if (event.key === 'Escape' && window.document.querySelector<HTMLElement>('srf-viz-topic-window')?.hidden !== false) { void this.stopAll(); return; }  // 토픽 창이 떠 있으면 Esc 는 창 닫기 (코어)
    if (event.key.toLowerCase() === 's' && this.chosen.size) {
      event.preventDefault();
      event.stopImmediatePropagation();
      if (!event.repeat) void this.stopChosen();
      return;
    }
    const id = /^Digit([1-9])$/.exec(event.code)?.[1];
    if (!id) return;
    if (event.shiftKey) void this.save(id);  // shortcut: Ctrl+숫자는 브라우저가 탭 옮기기로 먼저 가져간다
    else if (this.groups[id]) this.choose(this.groups[id], t('multi-control-ws.group.group', id));
  }

  private async save(id: string) {
    const robots = [...new Set([...this.chosen].map(nameOf))];
    const reply = await this.host.callService('group/save', { id: Number(id), robots }, { timeoutMs: 5000, app: '' }).catch((error: Error) => ({ ok: false, error: error.message }));
    if (!reply.ok) this.answer(reply.error ? told(reply.error) : t('multi-control-ws.group.not_saved'), true);
    else this.answer(robots.length ? t('multi-control-ws.group.group_is_now', id, robots.join(', ')) : t('multi-control-ws.group.group_is_empty_now', id));
  }

  // ---- 그리기 ----
  /** App 마다: 자세를 받아 두고, 고른 표시와 남은 곳들 */
  private drawRobot(context: CanvasRenderingContext2D, view: SrfViz.View2d) {
    this.view = view;
    const { host } = this, tag = host.drawingApp()?.origin, pose = host.robotPose();
    if (!tag || !pose) return;
    this.poses.set(tag, pose);
    const at = view.worldToScreen(pose.x, pose.y), queue = this.drives[tag]?.queue ?? [];
    if (queue.length) {
      context.save();
      context.setLineDash([6, 4]);
      Object.assign(context, { strokeStyle: ROUTE, lineWidth: 1.5 });
      context.beginPath();
      context.moveTo(at.x, at.y);
      for (const place of queue) { const { x, y } = view.worldToScreen(place.x, place.y); context.lineTo(x, y); }
      context.stroke();
      context.restore();
      for (const place of queue) this.arrow(context, view, place, place.yaw, ROUTE);
    }
    if (this.chosen.has(tag)) this.circle(context, at, Math.max(12, 0.24 * view.scale), 2.5, SELECT);
  }

  /** 한 번만: 고르기 상자, 오른쪽으로 찍은 점 (끌면 방향) */
  private drawDrag(context: CanvasRenderingContext2D, view: SrfViz.View2d) {
    if (!this.on()) return;
    this.view = view;
    const { box, aim } = this;
    if (box) {
      const a = view.worldToScreen(box.a.x, box.a.y), b = view.worldToScreen(box.b.x, box.b.y), sides = [a.x, a.y, b.x - a.x, b.y - a.y] as const;
      Object.assign(context, { strokeStyle: SELECT, lineWidth: 1, fillStyle: 'rgba(255, 216, 74, 0.08)' });
      context.fillRect(...sides);
      context.strokeRect(...sides);
    }
    if (!aim) return;
    const yaw = this.yawOf(aim);
    if (yaw === null) this.circle(context, view.worldToScreen(aim.a.x, aim.a.y), 6, 2, SELECT);
    else this.arrow(context, view, aim.a, yaw, SELECT);
  }

  private circle(context: CanvasRenderingContext2D, { x, y }: Spot, radius: number, lineWidth: number, strokeStyle: string) {
    Object.assign(context, { strokeStyle, lineWidth });
    context.beginPath();
    context.arc(x, y, radius, 0, Math.PI * 2);
    context.stroke();
  }

  private arrow(context: CanvasRenderingContext2D, view: SrfViz.View2d, { x, y }: Spot, yaw: number, color: string) {
    const from = view.worldToScreen(x, y), to = view.worldToScreen(x + 0.25 * Math.cos(yaw), y + 0.25 * Math.sin(yaw));
    this.circle(context, from, 4, 2, color);
    context.beginPath();
    context.moveTo(from.x, from.y);
    context.lineTo(to.x, to.y);
    context.stroke();
  }
}
