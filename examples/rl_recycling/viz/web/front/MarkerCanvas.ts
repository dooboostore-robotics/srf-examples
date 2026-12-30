// The map of the mission-marker editor on its canvas. MissionMap.ts holds what is drawn (Scene) and handles the clicks
import { t, tr } from 'srf-viz/i18n';
import { AREAS, BINS, SPOTS, areaOf, searchPoints, towards, yawOf, zoneName, type CellPath, type Marker, type Picking, type Place, type Point, type Preview, type Zone } from './markers.ts';

type Grid = SrfViz.Messages[8];
export interface Scene {
  zones: Zone[];
  markers: Marker[];
  picking: Picking | null;
  hover: Point | null;
  cellPlan: CellPath | null;
  /** 탐색 점을 도는 길 */
  searchPreview: Preview | null;
  /** 내가 찍은 시작 → 끝 */
  goalPreview: Preview | null;
  on(layer: string): boolean;
  grid(): Grid | undefined;
  /** Nav2 planner 가 마지막으로 낸 경로, 지웠으면 없다 */
  plan(): SrfViz.Messages[9] | undefined;
  robot(): Point | null | undefined;
}

export class MarkerCanvas {
  /** 화면 가운데의 지도 좌표 · px/m */
  readonly cam = { x: 0, y: 0, scale: 80, fitted: false };
  private readonly context: CanvasRenderingContext2D;
  private image?: HTMLCanvasElement;
  private imageOf?: Grid;

  constructor(private readonly canvas: HTMLCanvasElement, private readonly scene: Scene) { this.context = canvas.getContext('2d')!; }

  private at({ x, y }: Point): Point { return { x: this.canvas.width / 2 + (x - this.cam.x) * this.cam.scale, y: this.canvas.height / 2 - (y - this.cam.y) * this.cam.scale }; }
  toWorld(sx: number, sy: number): Point { return { x: this.cam.x + (sx - this.canvas.width / 2) / this.cam.scale, y: this.cam.y - (sy - this.canvas.height / 2) / this.cam.scale }; }

  fit() {
    const grid = this.scene.grid(), { cam, canvas } = this;
    if (!grid?.width || !canvas.width) return;
    const w = grid.width * grid.resolution, h = grid.height * grid.resolution;
    cam.x = grid.origin.position.x + w / 2;
    cam.y = grid.origin.position.y + h / 2;
    cam.scale = Math.max(10, 0.9 * Math.min(canvas.width / w, canvas.height / h));
    cam.fitted = true;
  }

  draw() {
    const { canvas, context, scene } = this, { width, height } = canvas.getBoundingClientRect();
    if (!width || !height) return;  // 탭이 안 보일 때
    if (canvas.width !== Math.round(width) || canvas.height !== Math.round(height)) canvas.width = Math.round(width), canvas.height = Math.round(height);
    context.fillStyle = '#0b0e13';
    context.fillRect(0, 0, canvas.width, canvas.height);
    this.drawGrid();
    this.drawAreas();
    this.drawBins();
    this.drawSearch();
    this.drawPreview(scene.searchPreview, 'search', 'rgba(80, 220, 140, 0.95)', '#ff7ab6');
    this.drawPreview(scene.goalPreview, 'goal', 'rgba(34, 211, 238, 0.95)', '#a5f3fc');
    this.drawCellPlan();
    this.drawPlan();
    this.drawRobot();
    for (const spot of SPOTS) {
      const marker = spot.find(scene.markers);
      if (marker && scene.on(spot.key === 'start' ? 'start' : 'approach')) this.arrow(marker.pose.position, yawOf(marker.pose.orientation), spot.color, marker.name);
    }
    this.drawPicking();
  }

  private line(points: Point[], color: string, width: number, dash: number[] = []) {
    const { context } = this;
    context.strokeStyle = color;
    context.lineWidth = width;
    context.setLineDash(dash);
    context.beginPath();
    points.forEach((point, i) => { const { x, y } = this.at(point); if (i) context.lineTo(x, y); else context.moveTo(x, y); });
    context.stroke();
    context.setLineDash([]);
  }

  private dot({ x, y }: Point, radius: number) {
    this.context.beginPath();
    this.context.arc(x, y, radius, 0, Math.PI * 2);
    this.context.fill();
  }

  private text(text: string, x: number, y: number, font = '12px sans-serif') {
    this.context.font = font;
    this.context.fillText(text, x, y);
  }

  private arrow(place: Point, yaw: number, color: string, label: SrfViz.Said) {
    const { context } = this, s = this.at(place), length = Math.max(18, 0.3 * this.cam.scale);
    const e = { x: s.x + Math.cos(yaw) * length, y: s.y - Math.sin(yaw) * length }, head = 8, a = Math.atan2(e.y - s.y, e.x - s.x);
    context.strokeStyle = context.fillStyle = color;
    context.lineWidth = 3;
    this.dot(s, 6);
    context.beginPath();
    context.moveTo(s.x, s.y);
    context.lineTo(e.x, e.y);
    context.stroke();
    context.beginPath();
    context.moveTo(e.x, e.y);
    context.lineTo(e.x - head * Math.cos(a - 0.5), e.y - head * Math.sin(a - 0.5));
    context.lineTo(e.x - head * Math.cos(a + 0.5), e.y - head * Math.sin(a + 0.5));
    context.closePath();
    context.fill();
    if (label) this.text(tr(label), s.x + 8, s.y + 18, '13px sans-serif');
  }

  private gridImage(grid: Grid) {
    if (this.imageOf === grid) return this.image!;
    const image = document.createElement('canvas');
    image.width = grid.width;
    image.height = grid.height;
    const context = image.getContext('2d')!, pixels = context.createImageData(grid.width, grid.height);
    for (let i = 0; i < grid.width * grid.height; ++i) {
      const value = grid.data[i];
      pixels.data.set(value < 0 ? [0, 0, 0, 0] : value >= 65 ? [28, 34, 44, 255] : [150, 160, 172, 255], i * 4);
    }
    context.putImageData(pixels, 0, 0);
    this.imageOf = grid;
    return this.image = image;
  }

  private drawGrid() {
    const { context, cam } = this, grid = this.scene.grid();
    if (!grid?.width) {
      context.fillStyle = '#8a94a6';
      this.text(tr('rl_recycling.mission.no_map_load_one_in'), 16, 24, '14px sans-serif');
      return;
    }
    if (!cam.fitted) this.fit();
    const origin = this.at(grid.origin.position);
    context.save();
    context.translate(origin.x, origin.y);
    context.scale(cam.scale, -cam.scale);
    context.imageSmoothingEnabled = false;
    context.drawImage(this.gridImage(grid), 0, 0, grid.width * grid.resolution, grid.height * grid.resolution);
    context.restore();
  }

  private box({ pose: { position: { x, y } }, size }: Zone, stroke: string, fill: string, lineWidth: number) {
    const { context, cam } = this, corner = this.at({ x: x - size.x / 2, y: y + size.y / 2 });
    context.fillStyle = fill;
    context.fillRect(corner.x, corner.y, size.x * cam.scale, size.y * cam.scale);
    context.strokeStyle = stroke;
    context.lineWidth = lineWidth;
    context.strokeRect(corner.x, corner.y, size.x * cam.scale, size.y * cam.scale);
    return corner;
  }

  private drawAreas() {
    for (const zone of this.scene.zones) {
      if (!this.scene.on(zone.kind)) continue;
      if (zone.kind === 'gate' && zone.shape === 'path' && zone.polygon?.length >= 2) {  // 게이트 선: 두 점 + 선
        const ends = [zone.polygon[0], zone.polygon[zone.polygon.length - 1]], [a, b] = ends.map((end) => this.at(end));
        this.line(ends, AREAS.gate.stroke, 3);
        this.context.fillStyle = AREAS.gate.stroke;
        this.dot(a, 5);
        this.dot(b, 5);
        this.text(zone.name, (a.x + b.x) / 2 + 6, (a.y + b.y) / 2 - 6);
        continue;
      }
      const area = areaOf(zone);
      if (!area || zone.shape !== 'box') continue;
      const cell = zone.kind === 'cell', corner = this.box(zone, area.stroke, area.fill, cell ? 3 : 2);
      this.context.fillStyle = area.stroke;
      this.text(zone.name, corner.x + 4, corner.y + (cell ? 14 : -4));
    }
  }

  private drawBins() {
    if (!this.scene.on('bin')) return;
    for (const zone of this.scene.zones) {
      if (zone.kind !== 'bin') continue;
      const { x, y } = this.box(zone, 'rgba(92, 200, 120, 0.95)', 'rgba(92, 200, 120, 0.25)', 2), bin = BINS.find((one) => zoneName(one) === zone.name);
      this.context.fillStyle = '#e8edf5';
      this.text(zone.name, x + 4, y + 16, '13px sans-serif');
      this.text(`tag=${zone.properties?.tag} ${zone.properties?.category}${bin ? ` (${tr(bin.label)})` : ''}`, x + 4, y + 32, '13px sans-serif');
    }
  }

  // 탐색 점을 번호 순으로 잇고, 점마다 번호 · 바라볼 쪽
  private drawSearch() {
    const points = this.scene.on('search') ? searchPoints(this.scene.markers) : [];
    if (points.length > 1) this.line(points.map(({ pose }) => pose.position), 'rgba(195, 139, 255, 0.7)', 2, [4, 4]);
    points.forEach(({ pose }, i) => this.arrow(pose.position, yawOf(pose.orientation), '#c38bff', String(i + 1)));
  }

  // 예상 경로: bt_navigator 진짜 경로 (선) + 보낸 웨이포인트 (화살표) + 막힌 구간 (빨강 점선)
  private drawPreview(preview: Preview | null, layer: 'search' | 'goal', pathColor: string, pointColor: string) {
    if (!preview) return;
    const { on } = this.scene, { start, waypoints, path, blocked } = preview;
    if (path?.length && on(`${layer}_path`)) this.line(path.map(([x, y]) => ({ x, y })), pathColor, 3);
    if (blocked && on('blocked')) {
      const points = [start, ...waypoints], ends = [points[blocked.from + 1], points[blocked.to + 1]], [a, b] = ends.map((end) => this.at(end));
      this.line(ends, '#ff4d4d', 3, [6, 5]);
      this.context.fillStyle = '#ff4d4d';
      this.text(tr('rl_recycling.common.blocked'), (a.x + b.x) / 2 + 6, (a.y + b.y) / 2 - 6, 'bold 12px sans-serif');
    }
    if (on(`${layer}_wp`)) {
      this.arrow(start, start.yaw, pointColor, t('rl_recycling.mission.start'));
      waypoints.forEach((point, i) => this.arrow(point, point.yaw, pointColor, `${i + 1} ${point.name || ''}`));
    }
  }

  // nav_cell_planner 웨이포인트 (게이트 가운데들 → 목표): 로봇 자리부터 점선
  private drawCellPlan() {
    const { cellPlan, on } = this.scene, robot = this.scene.robot();
    if (!cellPlan || !on('goal_wp')) return;
    const { waypoints } = cellPlan;
    this.line([...(robot ? [robot] : []), ...waypoints], '#ff7ab6', 2.5, [8, 5]);
    waypoints.forEach((point, i) => this.arrow(point, point.yaw, '#ff7ab6', i + 1 === waypoints.length ? t('rl_recycling.mission.goal') : String(i + 1)));
  }

  // 주황빨강 — 지도 화면 Plan 과 같은 색
  private drawPlan() {
    const plan = this.scene.plan();
    if (plan?.poses?.length && this.scene.on('plan')) this.line(plan.poses.map(({ pose }) => pose.position), '#ff3d00', 2);
  }

  // 로봇 중심 (base_link = 두 바퀴 축 가운데 · 제자리 회전 중심) — 몸통 상자 가운데는 6.4 cm 뒤
  private drawRobot() {
    const { context } = this, robot = this.scene.robot();
    if (!robot) return;
    const at = this.at(robot);
    context.fillStyle = '#ffeb3b';
    context.strokeStyle = '#000';
    context.lineWidth = 1.5;
    this.dot(at, 4);
    context.stroke();
    this.text('base_link', at.x + 6, at.y - 6, 'bold 11px sans-serif');
  }

  private drawPicking() {
    const { context } = this, { picking, hover } = this.scene, color = '#ffb02e';
    if (picking?.start) this.arrow(picking.start, picking.start.yaw, color, t('rl_recycling.mission.start'));  // 예상 경로: 찍어 둔 시작
    if (!picking?.first) return;
    const { first } = picking;
    if (!picking.area && !picking.bin && hover) {
      this.arrow(first, towards(first, hover), color, '');
      return;
    }
    const s = this.at(first);
    context.fillStyle = color;
    this.dot(s, 5);
    if (!hover) return;
    if (picking.area === AREAS.gate) {  // 게이트 = 선
      this.line([first, hover], color, 3, [6, 4]);
      return;
    }
    const e = this.at(hover);
    context.setLineDash([6, 4]);
    context.strokeStyle = color;
    context.strokeRect(Math.min(s.x, e.x), Math.min(s.y, e.y), Math.abs(e.x - s.x), Math.abs(e.y - s.y));
    context.setLineDash([]);
  }
}
