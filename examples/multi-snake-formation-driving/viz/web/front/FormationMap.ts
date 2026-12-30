// <snake-formation-map>: the main tab. The common map, the start area, the chargers and the robots with their numbers. Also where an initial pose is picked
import { elementDefine, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t, tr, type Said } from 'srf-viz/i18n';
import { stateOf } from './state.ts';
import { colorOf, type LabMap, type Picking, type Pose, type Robot, type Status } from './types.ts';

export interface FormationMap extends HTMLElement {
  setMap(map: LabMap): void;
  show(status: Status): void;
  /** what the robots see around them, under everything but the map */
  showSeen(costmaps: Costmap[], scans: Scan[]): void;
  /** what the next press on the map gives. A drag gives where the robot looks */
  pick(what: Picking): void;
  /** heading: only when it was dragged */
  picked(what: NonNullable<Picking>, at: Point, heading?: number): void;
}
type Point = { x: number; y: number };
/** corner = the lower left corner in the map */
export type Costmap = { image: HTMLCanvasElement; corner: Pose; resolution: number; alpha: number };

/** points: where the lidar of a robot hits something, in the map */
export type Scan = { points: Point[]; color: string };

export default (w: Window) => {
  const tagName = 'snake-formation-map';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class FormationMapImpl extends w.HTMLElement implements FormationMap {
    picked!: FormationMap['picked'];
    @query('canvas') private canvas!: HTMLCanvasElement;
    @query('.hint') private hint!: HTMLElement;
    private map: LabMap | null = null;
    private floor: HTMLCanvasElement | null = null;
    private status: Status | null = null;
    private costmaps: Costmap[] = [];
    private scans: Scan[] = [];
    private trails = new Map<string, Point[]>();
    private view = { x: 0, y: 0, scale: 0 };  // the middle of the screen in the map, px per m
    private picking: Picking = null;
    private draft: { from: Point; to: Point } | null = null;
    private pointers = new Map<number, Point>();
    private asked = false;

    @onConnectedBody
    render() {
      return `
        <style>
          snake-formation-map { position: absolute; inset: 0; display: block; background: var(--bg); }
          snake-formation-map canvas { width: 100%; height: 100%; display: block; touch-action: none; }
          snake-formation-map canvas.picking { cursor: crosshair; }
          snake-formation-map .hint { position: absolute; left: 50%; top: 12px; transform: translateX(-50%); padding: 6px 12px; border-radius: 6px; background: var(--accent); color: #08130d; font-size: 13px; font-weight: 600; max-width: 90%; }
          snake-formation-map .hint:empty { display: none; }
        </style>
        <canvas></canvas><div class="hint"></div>
      `;
    }

    @onConnectedAfter
    start() {
      new ResizeObserver(() => { this.fit(); this.redraw(); }).observe(this);
      const at = (event: PointerEvent | WheelEvent) => { const box = this.canvas.getBoundingClientRect(); return { x: event.clientX - box.left, y: event.clientY - box.top }; };
      this.canvas.addEventListener('pointerdown', (event) => {
        this.canvas.setPointerCapture(event.pointerId);
        this.pointers.set(event.pointerId, at(event));
        if (this.picking) { const from = this.world(at(event)); this.draft = { from, to: from }; this.redraw(); }
      });
      this.canvas.addEventListener('pointermove', (event) => {
        const before = this.pointers.get(event.pointerId);
        if (!before) return;
        const now = at(event);
        if (this.draft) { this.draft.to = this.world(now); this.redraw(); return; }
        const other = [...this.pointers].find(([id]) => id !== event.pointerId)?.[1];
        if (other) this.zoom(other, Math.hypot(now.x - other.x, now.y - other.y) / Math.max(1, Math.hypot(before.x - other.x, before.y - other.y)));
        else { this.view.x -= (now.x - before.x) / this.view.scale; this.view.y += (now.y - before.y) / this.view.scale; }
        this.pointers.set(event.pointerId, now);
        this.redraw();
      });
      const up = (event: PointerEvent) => {
        this.pointers.delete(event.pointerId);
        const { draft, picking } = this;
        this.draft = null;
        if (!draft || !picking || event.type === 'pointercancel') return;
        this.picked(picking, draft.from, this.heading(draft));
      };
      this.canvas.addEventListener('pointerup', up);
      this.canvas.addEventListener('pointercancel', up);
      this.canvas.addEventListener('wheel', (event) => { event.preventDefault(); this.zoom(at(event), Math.exp(-event.deltaY / 500)); this.redraw(); }, { passive: false });
    }

    setMap(map: LabMap) {
      this.map = map;
      const floor = this.floor = w.document.createElement('canvas');
      floor.width = map.width;
      floor.height = map.height;
      const context = floor.getContext('2d')!, image = context.createImageData(map.width, map.height);
      let cell = 0;
      for (let i = 0; i < map.cells.length; i += 2) {
        const [r, g, b] = map.cells[i] < 0 ? [18, 24, 33] : map.cells[i] > 50 ? [196, 208, 224] : [36, 46, 61];
        for (let n = map.cells[i + 1]; n > 0; --n, ++cell) {
          const at = ((map.height - 1 - Math.floor(cell / map.width)) * map.width + (cell % map.width)) * 4;
          image.data[at] = r; image.data[at + 1] = g; image.data[at + 2] = b; image.data[at + 3] = 255;
        }
      }
      context.putImageData(image, 0, 0);
      this.fit();
      this.redraw();
    }

    show(status: Status) {
      this.status = status;
      for (const { app, pose } of status.robots) {
        if (!pose) continue;
        const trail = this.trails.get(app) ?? [], last = trail.at(-1);
        const moved = last ? Math.hypot(pose.x - last.x, pose.y - last.y) : 1;
        if (moved > 1) trail.length = 0;  // it was put somewhere else
        if (moved > 0.03) trail.push(pose);
        if (trail.length > 300) trail.shift();
        this.trails.set(app, trail);
      }
      this.redraw();
    }

    showSeen(costmaps: Costmap[], scans: Scan[]) {
      this.costmaps = costmaps;
      this.scans = scans;
      this.redraw();
    }

    pick(what: Picking) {
      this.picking = what;
      this.draft = null;
      this.canvas.classList.toggle('picking', what !== null);
      say(this.hint, what ? t(`multi-snake-formation-driving.map.${what.what === 'place' ? 'press_the_place' : 'press_and_drag'}`, what.robot.name) : '');
      this.redraw();
    }

    /** none when the finger only trembled */
    private heading({ from, to }: { from: Point; to: Point }) {
      const dx = to.x - from.x, dy = to.y - from.y;
      return Math.hypot(dx, dy) * this.view.scale > 12 ? Math.atan2(dy, dx) : undefined;
    }

    private world = ({ x, y }: Point): Point => ({ x: this.view.x + (x - this.clientWidth / 2) / this.view.scale, y: this.view.y - (y - this.clientHeight / 2) / this.view.scale });
    private screen = (x: number, y: number): Point => ({ x: this.clientWidth / 2 + (x - this.view.x) * this.view.scale, y: this.clientHeight / 2 - (y - this.view.y) * this.view.scale });

    private zoom(at: Point, factor: number) {
      const fixed = this.world(at);
      this.view.scale = Math.min(400, Math.max(10, this.view.scale * factor));
      const now = this.world(at);
      this.view.x += fixed.x - now.x;
      this.view.y += fixed.y - now.y;
    }

    private fit() {
      if (!this.map || !this.clientWidth) return;
      const width = this.map.width * this.map.resolution, height = this.map.height * this.map.resolution;
      this.view = { x: this.map.x + width / 2, y: this.map.y + height / 2, scale: Math.min(this.clientWidth / width, this.clientHeight / height) * 0.97 };
    }

    private redraw() {
      if (this.asked) return;
      this.asked = true;
      w.requestAnimationFrame(() => { this.asked = false; this.draw(); });
    }

    private draw() {
      const { canvas, map, floor, status } = this, ratio = w.devicePixelRatio || 1, width = this.clientWidth, height = this.clientHeight;
      if (!width || !map || !floor) return;
      if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) { canvas.width = Math.round(width * ratio); canvas.height = Math.round(height * ratio); }
      const c = canvas.getContext('2d')!;
      c.setTransform(ratio, 0, 0, ratio, 0, 0);
      c.clearRect(0, 0, width, height);
      const corner = this.screen(map.x, map.y + map.height * map.resolution), px = map.resolution * this.view.scale;
      c.imageSmoothingEnabled = false;
      c.drawImage(floor, corner.x, corner.y, map.width * px, map.height * px);
      for (const { image, corner: at, resolution, alpha } of this.costmaps) {
        const p = this.screen(at.x, at.y), cell = resolution * this.view.scale;
        c.save();
        c.globalAlpha = alpha;
        c.translate(p.x, p.y);
        c.rotate(-at.yaw);
        c.scale(cell, -cell);
        c.drawImage(image, 0, 0);
        c.restore();
      }
      for (const { points, color } of this.scans) {
        c.fillStyle = color;
        for (const point of points) { const p = this.screen(point.x, point.y); c.fillRect(p.x - 1.5, p.y - 1.5, 3, 3); }
      }
      c.textAlign = 'center';
      c.textBaseline = 'middle';

      for (const { kind, polygon } of map.zones) {
        if (kind === 'island') continue;
        c.beginPath();
        for (const [x, y] of polygon) { const p = this.screen(x, y); c.lineTo(p.x, p.y); }
        c.closePath();
        c.fillStyle = kind === 'start' ? 'rgba(90,169,255,.14)' : 'rgba(255,255,255,.07)';
        c.fill();
        c.strokeStyle = kind === 'start' ? 'rgba(90,169,255,.8)' : 'rgba(255,255,255,.18)';
        c.lineWidth = 1.5;
        c.setLineDash(kind === 'start' ? [7, 5] : []);
        c.stroke();
        c.setLineDash([]);
        if (kind !== 'start') continue;
        const left = Math.min(...polygon.map(([x]) => x)), top = Math.max(...polygon.map(([, y]) => y)), at = this.screen(left, top);
        c.fillStyle = '#8cc3ff';
        c.font = '600 13px system-ui';
        c.textAlign = 'left';
        c.fillText(tr('multi-snake-formation-driving.map.start_area'), at.x + 8, at.y + 24);
        c.textAlign = 'center';
      }

      const size = Math.max(22, 0.5 * this.view.scale);
      for (const charger of status?.chargers ?? []) {
        const p = this.screen(charger.x, charger.y);
        c.fillStyle = charger.robot ? 'rgba(255,179,107,.28)' : 'rgba(84,209,140,.12)';
        c.strokeStyle = charger.robot ? '#ffb36b' : '#54d18c';
        c.lineWidth = 2;
        c.beginPath();
        c.roundRect(p.x - size / 2, p.y - size / 2, size, size, 5);
        c.fill();
        c.stroke();
        c.fillStyle = c.strokeStyle;
        c.font = '700 13px system-ui';
        c.fillText(`⚡${charger.name}`, p.x, p.y - size / 2 - 10);
      }

      const robots = status?.robots ?? [], placed = robots.filter((robot) => robot.pose);  // where its tf says, as on the 2D map
      c.lineJoin = 'round';
      for (const robot of placed) {
        const trail = this.trails.get(robot.app) ?? [];
        c.beginPath();
        for (const point of trail) { const p = this.screen(point.x, point.y); c.lineTo(p.x, p.y); }
        c.strokeStyle = colorOf(robot.number);
        c.globalAlpha = 0.35;
        c.lineWidth = 3;
        c.stroke();
        if (robot.home) {
          const p = this.screen(robot.home.x, robot.home.y);
          c.beginPath();
          c.arc(p.x, p.y, 0.2 * this.view.scale, 0, Math.PI * 2);
          c.globalAlpha = 0.8;
          c.lineWidth = 1.5;
          c.setLineDash([3, 3]);
          c.stroke();
          c.setLineDash([]);
        }
        c.globalAlpha = 1;
      }
      for (const robot of placed) {  // where it goes and the way there
        const color = colorOf(robot.number), text = robot.number ? String(robot.number) : robot.name;
        if (robot.place && robot.heading !== undefined) this.drawHeading(c, this.screen(robot.place.x, robot.place.y), robot.heading, color);
        if (!robot.way?.length) {
          if (robot.place) this.drawFlag(c, this.screen(robot.place.x, robot.place.y), color, text);  // the way there is blocked
          continue;
        }
        const end = robot.way.at(-1)!, start = this.screen(robot.pose!.x, robot.pose!.y);
        for (const [style, wide] of [['#0c0f14', 7], [color, 4]] as const) {
          c.beginPath();
          c.moveTo(start.x, start.y);
          for (const [x, y] of robot.way) { const p = this.screen(x, y); c.lineTo(p.x, p.y); }
          c.strokeStyle = style;
          c.lineWidth = wide;
          c.stroke();
        }
        this.drawFlag(c, this.screen(end[0], end[1]), color, text);
      }
      for (const robot of placed) {  // who follows whom
        const ahead = robot.number && placed.find((other) => other.number === robot.number! - 1);
        if (!ahead) continue;
        const from = this.screen(robot.pose!.x, robot.pose!.y), to = this.screen(ahead.pose!.x, ahead.pose!.y);
        c.beginPath();
        c.moveTo(from.x, from.y);
        c.lineTo(to.x, to.y);
        c.strokeStyle = 'rgba(215,224,236,.55)';
        c.lineWidth = 1.5;
        c.setLineDash([4, 4]);
        c.stroke();
        c.setLineDash([]);
      }
      for (const robot of placed) this.drawLabel(c, robot.pose!, colorOf(robot.number), [robot.name, tr(...stateOf(robot, status!))], (robot.number ?? 0) % 2 === 1);
      for (const robot of placed) this.drawRobot(c, robot.pose!, colorOf(robot.number), robot.number ? String(robot.number) : '–');
      if (this.draft && this.picking) {
        const { from } = this.draft, { robot, what } = this.picking, heading = this.heading(this.draft), p = this.screen(from.x, from.y);
        if (what === 'pose') this.drawRobot(c, { ...from, yaw: heading ?? 0 }, '#ffffff', String(robot.number || '–'));
        else {
          if (heading !== undefined) this.drawHeading(c, p, heading, '#ffffff');
          this.drawFlag(c, p, '#ffffff', robot.number ? String(robot.number) : robot.name);
        }
      }
    }

    private drawHeading(c: CanvasRenderingContext2D, p: Point, yaw: number, color: string) {
      const tip = (angle: number, far: number) => [p.x + far * Math.cos(yaw + angle), p.y - far * Math.sin(yaw + angle)] as const;
      c.beginPath();
      c.moveTo(...tip(0, 34));
      c.lineTo(...tip(0.42, 20));
      c.lineTo(...tip(0, 23));
      c.lineTo(...tip(-0.42, 20));
      c.closePath();
      c.moveTo(p.x, p.y);
      c.lineTo(...tip(0, 24));
      c.lineWidth = 5;
      c.strokeStyle = '#0c0f14';
      c.stroke();
      c.lineWidth = 3;
      c.strokeStyle = c.fillStyle = color;
      c.stroke();
      c.fill();
    }

    private drawFlag(c: CanvasRenderingContext2D, p: Point, color: string, text: string) {
      c.font = '800 15px system-ui';
      const wide = c.measureText(text).width + 16;
      c.strokeStyle = '#0c0f14';
      c.lineWidth = 2;
      c.fillStyle = color;
      c.beginPath();
      c.arc(p.x, p.y, 6, 0, Math.PI * 2);
      c.rect(p.x - 1.5, p.y - 40, 3, 40);
      c.rect(p.x, p.y - 42, wide, 22);
      c.stroke();
      c.fill();
      c.fillStyle = '#0c0f14';
      c.fillText(text, p.x + wide / 2, p.y - 30);
    }

    private drawRobot(c: CanvasRenderingContext2D, { x, y, yaw }: Pose, color: string, number: string) {
      const p = this.screen(x, y), r = Math.max(11, 0.2 * this.view.scale);
      const tip = (angle: number, far: number) => [p.x + far * Math.cos(yaw + angle), p.y - far * Math.sin(yaw + angle)] as const;
      c.beginPath();
      c.moveTo(...tip(0, r * 1.75));
      c.lineTo(...tip(0.62, r));
      c.lineTo(...tip(-0.62, r));
      c.closePath();
      c.fillStyle = color;
      c.fill();
      c.beginPath();
      c.arc(p.x, p.y, r, 0, Math.PI * 2);
      c.fill();
      c.lineWidth = 2;
      c.strokeStyle = '#0c0f14';
      c.stroke();
      c.fillStyle = '#0c0f14';
      c.font = `800 ${Math.round(r * 1.1)}px system-ui`;
      c.fillText(number, p.x, p.y + 1);
    }

    /** Beside the way the robot drives, and neighbours in the line on opposite sides, so that the labels do not cover the line */
    private drawLabel(c: CanvasRenderingContext2D, { x, y, yaw }: Pose, color: string, lines: string[], first: boolean) {
      const p = this.screen(x, y), far = Math.max(11, 0.2 * this.view.scale) + 8, side = first ? -1 : 1;
      c.font = '700 12px system-ui';
      const wide = Math.max(...lines.map((line) => c.measureText(line).width)) + 12, high = 16 * lines.length + 4;
      const upright = Math.abs(Math.sin(yaw)) > 0.7;
      const at = upright ? { x: p.x + side * (far + wide / 2), y: p.y } : { x: p.x, y: p.y + side * (far + high / 2) };
      c.fillStyle = 'rgba(12,15,20,.82)';
      c.beginPath();
      c.roundRect(at.x - wide / 2, at.y - high / 2, wide, high, 5);
      c.fill();
      lines.forEach((line, i) => {
        c.fillStyle = i ? color : '#d7e0ec';
        c.fillText(line, at.x, at.y - high / 2 + 10 + 16 * i);
      });
    }
  }

  return tagName;
};
