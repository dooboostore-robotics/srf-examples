// 가운데의 3D 마당: 드론 · 갈 자리 · 유령 (미리 보기) · 자취 · 가까운 짝. 고르기와 보내기는 부르는 쪽 (Swarm.ts) 이 정한다
export interface Drone {
  p: number[];
  v: number;
  led: number[] | null;    // LED 에서 읽은 색 | null = 모른다
  asked: number[] | null;  // 시킨 색
  battery: number | null;  // 0 ~ 1
  voltage: number | null;
  dark: number;
  goal: number[] | null;
  home: number[] | null;
  leader: string;
  age: number;
  when: number;
  trail: (number[] & { when: number })[];
  error: number;
}
export interface Ghost { points: number[][]; colors?: number[][]; paths?: number[][][] | false }
export interface State {
  drones: Map<string, Drone>;
  selected: Set<string>;
  hover: string;
  layers: Record<'trails' | 'goals' | 'squads' | 'names' | 'homes', boolean>;
  ghost: Ghost | null;
  close: { pair: string[] } | null;
  gap: number;
  percent(v: number | null): string;
  level(name: string, d: Drone): number;
}
type Cam = Record<'x' | 'y' | 'z' | 'yaw' | 'pitch' | 'distance', number>;

export const LEADER_COLORS: Record<string, string> = { leader1: '#ff9a3c', leader2: '#4aa3ff' };
const NO_LEADER = '#ff5252';
export const leaderColor = (name: string) => LEADER_COLORS[name] || (name ? '#9fe870' : NO_LEADER);
const css = (c: number[], a = 1) => `rgba(${c.map((v) => Math.round(Math.max(0, Math.min(1, v)) * 255)).join()},${a})`;
const DARK = [.55, .6, .7];
export const FENCE = 20;  // m: 화면이 보낼 수 있는 가장 먼 곳

export class Field {
  wide = 1;
  high = 1;
  cam: Cam = { x: 0, y: 0, z: 3.2, yaw: 0, pitch: .3, distance: 20 };  // yaw 0 = 북 (+y) 을 본다
  box: { x: number; y: number; x2: number; y2: number } | null = null;
  marks: { at: number[]; when: number; color: string }[] = [];
  private focal = 1;
  private clean = false;
  private fly: { from: Cam; to: Cam; when: number } | null = null;
  private g: CanvasRenderingContext2D;
  constructor(private canvas: HTMLCanvasElement, private state: State) { this.g = canvas.getContext('2d')!; }
  // 그쪽에서 보되, 드론과 점검한 쇼의 길이 모두 들어오게
  look(name: 'audience' | 'slant' | 'top', extra: number[][] = []) {
    const pitch = { audience: .04, slant: .3, top: 1.5 }[name], points = [...[...this.state.drones.values()].map((d) => d.p), ...extra];
    if (!points.length) return;
    const low = [0, 1, 2].map((i) => Math.min(...points.map((p) => p[i]))), high = [0, 1, 2].map((i) => Math.max(...points.map((p) => p[i]))), size = high.map((v, i) => v - low[i]);
    const tall = name === 'top' ? size[1] : size[2] + size[1] * Math.sin(pitch), fit = Math.max(tall / this.high, size[0] / this.wide) * this.focal;  // 앞쪽은 더 크게 보이니 깊이의 절반을 물러선다
    const at = { x: (low[0] + high[0]) / 2, y: (low[1] + high[1]) / 2, z: (low[2] + high[2]) / 2, yaw: 0, pitch, distance: Math.max(8, fit * 1.6 + (name === 'top' ? size[2] : size[1]) / 2) };
    this.clean = name === 'audience';  // 관객이 볼 그대로: 운영 표시 없이
    this.fly = { from: { ...this.cam }, to: at, when: performance.now() };
  }
  private eye() {
    const { cam } = this, c = Math.cos(cam.pitch), s = Math.sin(cam.pitch), f = [Math.sin(cam.yaw) * c, Math.cos(cam.yaw) * c, -s];
    return { f, r: [Math.cos(cam.yaw), -Math.sin(cam.yaw), 0], u: [Math.sin(cam.yaw) * s, Math.cos(cam.yaw) * s, c], o: [cam.x - f[0] * cam.distance, cam.y - f[1] * cam.distance, cam.z - f[2] * cam.distance] };
  }
  private project(e: ReturnType<Field['eye']>, p: number[]) {
    const x = p[0] - e.o[0], y = p[1] - e.o[1], z = p[2] - e.o[2], depth = x * e.f[0] + y * e.f[1] + z * e.f[2];
    if (depth < .2) return null;
    const k = this.focal / depth;
    return { x: this.wide / 2 + k * (x * e.r[0] + y * e.r[1]), y: this.high / 2 - k * (x * e.u[0] + y * e.u[1] + z * e.u[2]), k, depth };
  }
  // 화면의 점 → 높이 z 의 평평한 면
  plane(x: number, y: number, z = 0) {
    const e = this.eye(), a = (x - this.wide / 2) / this.focal, b = (this.high / 2 - y) / this.focal, d = [0, 1, 2].map((i) => e.f[i] + a * e.r[i] + b * e.u[i]);
    const k = (z - e.o[2]) / d[2];
    return d[2] === 0 || !(k > 0) || k > 400 ? null : [e.o[0] + d[0] * k, e.o[1] + d[1] * k];
  }
  spots() { const e = this.eye(); return [...this.state.drones].flatMap(([name, d]) => { const p = this.project(e, d.p); return p ? [{ name, d, p }] : []; }); }
  nearest(x: number, y: number, far = 16): { name: string; d: Drone } | undefined { return this.spots().map((o) => ({ ...o, far: Math.hypot(o.p.x - x, o.p.y - y) })).filter((o) => o.far < Math.max(far, o.p.k * .25)).sort((a, b) => a.far - b.far)[0]; }

  draw() {
    const { canvas, g, state, cam } = this, r = canvas.parentElement!.getBoundingClientRect();
    if (!r.width || !r.height) return;
    const ratio = Math.min(2, window.devicePixelRatio || 1), w = Math.round(r.width * ratio), h = Math.round(r.height * ratio), now = performance.now();
    if (canvas.width !== w || canvas.height !== h) canvas.width = w, canvas.height = h;
    this.wide = r.width; this.high = r.height; this.focal = r.height * 1.15;
    if (this.fly) { const s = Math.min(1, (now - this.fly.when) / 450), k = s * s * (3 - 2 * s); for (const key of Object.keys(this.fly.to) as (keyof Cam)[]) cam[key] = this.fly.from[key] + (this.fly.to[key] - this.fly.from[key]) * k; if (s === 1) this.fly = null; }
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    const sky = g.createLinearGradient(0, 0, 0, this.high);
    sky.addColorStop(0, '#04060c'); sky.addColorStop(1, '#0a101d');
    g.fillStyle = sky; g.fillRect(0, 0, this.wide, this.high);
    const e = this.eye(), P = (p: number[]) => this.project(e, p), line = (a: number[], b: number[]) => { const p = P(a), q = P(b); if (p && q) g.moveTo(p.x, p.y), g.lineTo(q.x, q.y); };
    // 바닥: 1 칸 2 m, 울타리
    g.lineWidth = 1; g.strokeStyle = '#1d2a44'; g.beginPath();
    for (let i = -FENCE; i <= FENCE; i += 2) for (let k = -FENCE; k < FENCE; k += 4) line([i, k, 0], [i, k + 4, 0]), line([k, i, 0], [k + 4, i, 0]);
    g.stroke();
    g.strokeStyle = '#3a4d72'; g.setLineDash([6, 5]); g.beginPath();
    for (let k = -FENCE; k < FENCE; k += 5) line([k, -FENCE, 0], [k + 5, -FENCE, 0]), line([k, FENCE, 0], [k + 5, FENCE, 0]), line([-FENCE, k, 0], [-FENCE, k + 5, 0]), line([FENCE, k, 0], [FENCE, k + 5, 0]);
    g.stroke(); g.setLineDash([]);
    if (state.layers.homes && !this.clean) { g.strokeStyle = '#33507d'; for (const d of state.drones.values()) { const p = d.home && P([d.home[0], d.home[1], 0]); if (p) { g.beginPath(); g.ellipse(p.x, p.y, p.k * .2, p.k * .2 * Math.max(.08, Math.sin(cam.pitch)), 0, 0, 7); g.stroke(); } } }
    for (let i = this.marks.length - 1; i >= 0; i--) {
      const m = this.marks[i], age = (now - m.when) / 700, p = P(m.at);
      if (age > 1) { this.marks.splice(i, 1); continue; }
      if (p) { g.strokeStyle = m.color; g.lineWidth = 2; g.beginPath(); g.ellipse(p.x, p.y, p.k * (1 - age), p.k * (1 - age) * Math.max(.15, Math.sin(cam.pitch)), 0, 0, 7); g.stroke(); }
    }
    // 유령: 미리 보기의 그 때 자리와 길
    const { ghost } = state;
    if (ghost) {
      g.lineWidth = 1;
      if (ghost.paths) { g.strokeStyle = 'rgba(140,190,255,.16)'; g.beginPath(); for (const path of ghost.paths) for (let i = 1; i < path.length; i++) line(path[i - 1], path[i]); g.stroke(); }
      ghost.points.forEach((p, i) => { const q = P(p); if (!q) return; const s = Math.max(2.5, q.k * .11); g.strokeStyle = css(ghost.colors?.[i] || [.6, .8, 1], .95); g.beginPath(); g.arc(q.x, q.y, s, 0, 7); g.stroke(); });
    }
    const few = state.selected.size <= 12;  // 많이 고르면 표시를 옅게: 그림이 보여야 한다
    const list = [...state.drones].flatMap(([name, d]) => { const p = P(d.p); return p ? [{ name, d, p }] : []; }).sort((a, b) => b.p.depth - a.p.depth);
    if (state.layers.trails) for (const { d } of list) { g.lineWidth = 1.5; for (let i = 1; i < d.trail.length; i++) { const p = P(d.trail[i - 1]), q = P(d.trail[i]); if (p && q) { g.strokeStyle = css(d.led || DARK, .4 * i / d.trail.length); g.beginPath(); g.moveTo(p.x, p.y); g.lineTo(q.x, q.y); g.stroke(); } } }
    if (state.layers.goals && !this.clean) { g.lineWidth = 1; for (const { d } of list) { const q = d.goal && P(d.goal), p = P(d.p); if (!q || !p || Math.hypot(q.x - p.x, q.y - p.y) < 3) continue; g.strokeStyle = 'rgba(160,185,225,.45)'; g.beginPath(); g.moveTo(p.x, p.y); g.lineTo(q.x, q.y); g.stroke(); g.strokeRect(q.x - 3, q.y - 3, 6, 6); } }
    for (const { name, d, p } of list) {
      const picked = state.selected.has(name), size = Math.max(2.4, p.k * .11), level = state.level(name, d);
      if ((picked && few && !this.clean) || state.hover === name) { const f = P([d.p[0], d.p[1], 0]); if (f) { g.strokeStyle = 'rgba(96,255,150,.35)'; g.lineWidth = 1; g.beginPath(); g.moveTo(p.x, p.y); g.lineTo(f.x, f.y); g.stroke(); g.beginPath(); g.arc(f.x, f.y, 2, 0, 7); g.stroke(); } }
      const lit = d.led && Math.max(...d.led) > .02;  // 드론이 LED 에서 읽어 준 색만 빛난다. 꺼짐 = 빈 동그라미, 모름 = 점선 동그라미
      if (!lit || !d.led) { g.strokeStyle = css(DARK, 1); g.lineWidth = 1.5; if (!d.led) g.setLineDash([3, 3]); g.beginPath(); g.arc(p.x, p.y, size, 0, 7); g.stroke(); g.setLineDash([]); }
      else {
      const glow = g.createRadialGradient(p.x, p.y, 0, p.x, p.y, size * 4);
      glow.addColorStop(0, css(d.led, .8)); glow.addColorStop(.35, css(d.led, .22)); glow.addColorStop(1, css(d.led, 0));
      g.fillStyle = glow; g.beginPath(); g.arc(p.x, p.y, size * 4, 0, 7); g.fill();
      g.fillStyle = css(d.led.map((v) => .5 + .5 * v)); g.beginPath(); g.arc(p.x, p.y, size, 0, 7); g.fill();
      }
      if (this.clean && state.hover !== name && !level) continue;
      if (state.layers.squads) { g.strokeStyle = leaderColor(d.leader); g.lineWidth = 1.5; g.beginPath(); g.arc(p.x, p.y, size + 3, -.9, .9); g.stroke(); }
      if (picked) { g.strokeStyle = few ? '#60ff96' : 'rgba(96,255,150,.4)'; g.lineWidth = few ? 1.5 : 1; const s = size + 6, c = s * .5; g.beginPath(); for (const [a, b] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) g.moveTo(p.x + a * s, p.y + b * (s - c)), g.lineTo(p.x + a * s, p.y + b * s), g.lineTo(p.x + a * (s - c), p.y + b * s); g.stroke(); }
      if (level) { g.fillStyle = level === 2 ? '#ff5252' : '#ffc247'; g.font = 'bold 12px system-ui'; g.fillText(level === 2 ? '✕' : '!', p.x + size + 5, p.y - size - 3); }
      if (state.layers.names || state.hover === name) { g.fillStyle = 'rgba(220,232,250,.9)'; g.font = '11px ui-monospace, monospace'; g.fillText(name.replace(/^\D+/, ''), p.x + size + 6, p.y + 4); }
    }
    if (state.close) { const [a, b] = state.close.pair.map((n) => state.drones.get(n)), p = a && P(a.p), q = b && P(b.p); if (p && q) { g.strokeStyle = '#ff5252'; g.lineWidth = 2; g.beginPath(); g.moveTo(p.x, p.y); g.lineTo(q.x, q.y); g.stroke(); } }
    if (this.box) { const b = this.box; g.strokeStyle = '#60ff96'; g.fillStyle = 'rgba(96,255,150,.1)'; g.lineWidth = 1; g.beginPath(); g.rect(Math.min(b.x, b.x2), Math.min(b.y, b.y2), Math.abs(b.x2 - b.x), Math.abs(b.y2 - b.y)); g.fill(); g.stroke(); }
  }
}
