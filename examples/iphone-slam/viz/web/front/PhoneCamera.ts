// <iphone-slam-camera>: the picture and the point cloud next to each other (전면 카메라가 옆으로 누워 있어 둘 다 세워 그린다). The cloud turns by dragging
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { liveOf, type Cloud } from './cloud.ts';

export type Image = SrfViz.Messages[17];

export interface PhoneCamera extends HTMLElement {
  /** its tab is the one in front */
  active(): boolean;
  color(image: Image): Promise<void>;
  points(cloud: Cloud): void;
}

const HOME = 1.2;  // m: 이만큼 앞을 중심으로 돌려 본다

export default (w: Window) => {
  const tagName = 'iphone-slam-camera';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class PhoneCameraImpl extends w.HTMLElement implements PhoneCamera {
    active!: PhoneCamera['active'];
    @query('.color canvas') private colorCanvas!: HTMLCanvasElement;
    @query('.color .info') private colorInfo!: HTMLElement;
    @query('.points canvas') private pointsCanvas!: HTMLCanvasElement;
    @query('.points .info') private pointsInfo!: HTMLElement;
    @query('button') private reset!: HTMLButtonElement;
    private decoding = false;
    private last?: Cloud;
    private waiting = false;
    private readonly orbit = { yaw: 0, pitch: 0, distance: HOME };

    @onConnectedBody
    render() {
      return `
        <style>
          iphone-slam-camera { display: flex; gap: 10px; height: 100%; padding: 10px; box-sizing: border-box; }
          iphone-slam-camera > div { flex: 1; min-width: 0; display: flex; flex-direction: column; gap: 6px; }
          iphone-slam-camera .head { font-size: 12px; display: flex; justify-content: space-between; align-items: center; gap: 8px; min-height: 24px; font-variant-numeric: tabular-nums; }
          iphone-slam-camera .info { opacity: .65; margin-left: auto; }
          iphone-slam-camera canvas { flex: 1; min-height: 0; width: 100%; object-fit: contain; background: #000; border: 1px solid #263041; }
          iphone-slam-camera .points canvas { cursor: grab; touch-action: none; }
        </style>
        <div class="color"><div class="head"><span>RGB</span><span class="info">${t('iphone-slam.phone_points.waiting')}</span></div><canvas></canvas></div>
        <div class="points">
          <div class="head"><span>${t('iphone-slam.phone_points.point_cloud_drag_to_turn')}</span><button type="button">${t('iphone-slam.phone_points.reset_view')}</button><span class="info">${t('iphone-slam.phone_points.waiting')}</span></div>
          <canvas width="540" height="720"></canvas>
        </div>
      `;
    }

    @onConnectedAfter
    turning() {
      say(this.reset, t('iphone-slam.phone_points.as_the_camera_sees_it'), 'title');
      const canvas = this.pointsCanvas, { orbit } = this;
      let grab: [number, number] | null = null;
      canvas.addEventListener('pointerdown', (e) => { grab = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
      canvas.addEventListener('pointermove', (e) => {
        if (!grab) return;
        orbit.yaw += (e.clientX - grab[0]) * 0.006, orbit.pitch -= (e.clientY - grab[1]) * 0.006, grab = [e.clientX, e.clientY], this.redraw();
      });
      canvas.addEventListener('pointerup', () => { grab = null; });
      canvas.addEventListener('wheel', (e) => { e.preventDefault(); orbit.distance = Math.min(6, Math.max(0.2, orbit.distance * Math.exp(e.deltaY * 0.001))), this.redraw(); }, { passive: false });
      canvas.addEventListener('dblclick', () => this.onReset());
    }

    @eventClickDelegateLight('button')
    onReset() {
      Object.assign(this.orbit, { yaw: 0, pitch: 0, distance: HOME });
      this.redraw();
    }

    async color(image: Image) {
      if (this.decoding || !this.active() || image.encoding !== 'jpeg') return;
      this.decoding = true;
      try {
        const bitmap = await createImageBitmap(new Blob([image.data as BlobPart], { type: 'image/jpeg' }));
        const width = bitmap.width / 2, height = bitmap.height / 2, canvas = this.colorCanvas, c = canvas.getContext('2d')!;
        if (canvas.width !== height || canvas.height !== width) canvas.width = height, canvas.height = width;
        c.setTransform(0, 1, -1, 0, height, 0);  // 시계 방향 90°: 영상의 왼쪽이 위로
        c.drawImage(bitmap, 0, 0, width, height);
        c.setTransform(1, 0, 0, 1, 0, 0);
        this.colorInfo.textContent = `${bitmap.width}×${bitmap.height} · ${(image.data.length / 1024).toFixed(0)} KB`;
        bitmap.close();
      } catch { say(this.colorInfo, t('iphone-slam.phone_points.the_jpeg_cannot_be_decoded')); } finally { this.decoding = false; }
    }

    points(cloud: Cloud) {
      this.last = cloud;
      this.redraw();
    }

    private redraw() {
      if (this.waiting) return;
      this.waiting = true;
      requestAnimationFrame(() => { this.waiting = false; this.draw(); });
    }

    // 카메라 축 (x 영상 오른쪽 · y 아래 · z 앞) → 세운 화면 (오른쪽 = −y, 아래 = x)
    private draw() {
      if (!this.last || !this.active()) return;
      const live = liveOf(this.last), { orbit } = this;
      if (!live) { say(this.pointsInfo, t('iphone-slam.phone_points.unknown_point_format')); return; }
      const { width: W, height: H } = this.pointsCanvas, context = this.pointsCanvas.getContext('2d')!, image = context.createImageData(W, H);
      const px = new Uint32Array(image.data.buffer).fill(0xff000000), depth = new Float32Array(W * H).fill(Infinity);
      const cy = Math.cos(orbit.yaw), sy = Math.sin(orbit.yaw), cp = Math.cos(orbit.pitch), sp = Math.sin(orbit.pitch), focal = H * 0.9;
      const { local, rgb8 } = live;
      for (let i = 0; i < live.count * 3; i += 3) {
        const x0 = -local[i + 1], y0 = local[i], z0 = local[i + 2] - HOME;
        const x = cy * x0 + sy * z0, z1 = cy * z0 - sy * x0, y = cp * y0 - sp * z1, z = sp * y0 + cp * z1 + orbit.distance;
        if (z < 0.05) continue;
        const u = (focal * x / z + W / 2) | 0, v = (focal * y / z + H / 2) | 0;
        if (u < 0 || v < 0 || u >= W - 1 || v >= H - 1) continue;
        const c = 0xff000000 | rgb8[i + 2] << 16 | rgb8[i + 1] << 8 | rgb8[i];
        for (const at of [v * W + u, v * W + u + 1, v * W + W + u, v * W + W + u + 1]) if (z < depth[at]) depth[at] = z, px[at] = c;
      }
      context.putImageData(image, 0, 0);
      say(this.pointsInfo, t('iphone-slam.phone_points.points', live.count.toLocaleString()));
    }
  }

  return tagName;
};
