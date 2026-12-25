// 1) 'iPhone 카메라' 탭: 색 영상과 점 구름을 나란히 (전면 카메라가 옆으로 누워 있어 둘 다 세워 그린다)
// 2) 3D 탭: 폰이 지금 보는 점 구름 (pointcloud). 받은 장마다 한 번 풀고, 폰의 프레임을 map 으로 옮겨 그린다 (realsense-srf realsense.js 의 drawLivePoints 와 같은 방식)
import { tr } from '../i18n.js';

const TOPIC = 'pointcloud';

function unpack(cloud) {
  const field = (name) => cloud.fields.find((f) => f.name === name);
  const fx = field('x'), fy = field('y'), fz = field('z'), frgb = field('rgb');
  const count = cloud.width * cloud.height, step = cloud.point_step;
  if (!fx || !fy || !fz || !step || cloud.is_bigendian || cloud.data.length < count * step) return null;
  const view = new DataView(cloud.data.buffer, cloud.data.byteOffset, cloud.data.byteLength);
  const local = new Float32Array(count * 3), rgb8 = new Uint8Array(count * 3);
  let n = 0;
  for (let k = 0; k < count; ++k) {
    const at = k * step, x = view.getFloat32(at + fx.offset, true), y = view.getFloat32(at + fy.offset, true), z = view.getFloat32(at + fz.offset, true);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
    const rgb = frgb ? view.getUint32(at + frgb.offset, true) : 0xb4b4b4;
    local.set([x, y, z], n * 3), rgb8.set([(rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255], n * 3), ++n;
  }
  return { local, rgb8, count: n, world: new Float32Array(n * 3), pose: '' };
}

function draw(host, info) {
  const cloud = host.latest(TOPIC);
  if (!cloud || !cloud.fields) return;
  const pose = host.frameTransform3d(cloud.header.frame);
  if (!pose) return;
  if (cloud._live === undefined) cloud._live = unpack(cloud);
  const live = cloud._live;
  if (!live || !live.count) return;
  const key = JSON.stringify(pose);
  if (live.pose !== key) {
    const { r, t } = pose, { local, world } = live;
    for (let i = 0; i < live.count * 3; i += 3) {
      const x = local[i], y = local[i + 1], z = local[i + 2];
      world[i] = r[0] * x + r[1] * y + r[2] * z + t[0];
      world[i + 1] = r[3] * x + r[4] * y + r[5] * z + t[1];
      world[i + 2] = r[6] * x + r[7] * y + r[8] * z + t[2];
    }
    live.pose = key;
  }
  info.drawPoints?.({ key: 'phone_points', xyz: live.world, color: live.rgb8, channels: 3, count: live.count, frame: { x: 0, y: 0, z: 0, yaw: 0 }, size: [14, 1.5, 4] });
}

const COLOR = 'color_image/compressed';
const STYLE = `
.phone-camera { display:flex; gap:10px; height:100%; padding:10px; box-sizing:border-box; }
.phone-camera > div { flex:1; min-width:0; display:flex; flex-direction:column; gap:6px; }
.phone-camera .head { font-size:12px; display:flex; justify-content:space-between; gap:8px; font-variant-numeric:tabular-nums; }
.phone-camera .head { align-items:center; min-height:24px; }
.phone-camera .head span:last-child { opacity:.65; margin-left:auto; }
.phone-camera canvas { flex:1; min-height:0; width:100%; object-fit:contain; background:#000; border:1px solid #263041; }
.phone-camera canvas.orbit { cursor:grab; touch-action:none; }`;

function pane(parent, name) {
  const box = document.createElement('div'), head = document.createElement('div'), title = document.createElement('span'), info = document.createElement('span');
  const canvas = document.createElement('canvas');
  head.className = 'head', title.textContent = name, info.textContent = tr('iphone-slam.phone_points.waiting');
  head.append(title, info), box.append(head, canvas), parent.append(box);
  return { canvas, info, context: canvas.getContext('2d') };
}

function initCamera(host) {
  const style = document.createElement('style');
  style.textContent = STYLE;
  document.head.append(style);
  const view = host.addView({ id: 'phone_camera', title: tr('iphone-slam.phone_points.iphone_camera'), robots: 'none' });
  const root = document.createElement('div');
  root.className = 'phone-camera';
  view.panel.append(root);
  const active = () => view.panel.classList.contains('active');
  // 탭을 열면 두 토픽을 받는다: iPhone 탭은 자기가 안 보이면 색 영상 구독을 끄고, 왼쪽 목록에서 앱별로 꺼 둔 것도 있을 수 있다 (0.3 초 뒤: 그 탭이 끈 다음에)
  let shown = false;
  const listen = () => {
    const now = active();
    if (now && !shown) setTimeout(() => {
      for (const name of [COLOR, TOPIC]) for (const app of ['', ...(host.topicInfo(name)?.muted || [])]) host.rpc('topic/subscribe', app ? { name, app } : { name }).catch(() => {});
    }, 300);
    shown = now;
  };
  new MutationObserver(listen).observe(view.panel, { attributes: true, attributeFilter: ['class'] });
  listen();
  const color = pane(root, 'RGB'), points = pane(root, tr('iphone-slam.phone_points.point_cloud_drag_to_turn'));

  let decoding = false;
  host.registerTopic?.({ name: COLOR, kind: 17, qos: 'sensor', source: 'iPhone' }).catch(() => {});
  host.onTopic(COLOR, async (image) => {
    if (decoding || !active() || image.encoding !== 'jpeg') return;
    decoding = true;
    try {
      const bitmap = await createImageBitmap(new Blob([image.data], { type: 'image/jpeg' }));
      const w = bitmap.width / 2, h = bitmap.height / 2, c = color.context;
      if (color.canvas.width !== h || color.canvas.height !== w) color.canvas.width = h, color.canvas.height = w;
      c.setTransform(0, 1, -1, 0, h, 0);  // 시계 방향 90°: 영상의 왼쪽이 위로
      c.drawImage(bitmap, 0, 0, w, h);
      c.setTransform(1, 0, 0, 1, 0, 0);
      color.info.textContent = `${bitmap.width}×${bitmap.height} · ${(image.data.length / 1024).toFixed(0)} KB`;
      bitmap.close();
    } catch { color.info.textContent = tr('iphone-slam.phone_points.the_jpeg_cannot_be_decoded'); } finally { decoding = false; }
  });

  // 점 구름: 카메라 축 (x 영상 오른쪽 · y 아래 · z 앞) → 세운 화면 (오른쪽 = −y, 아래 = x), 1.2 m 앞을 중심으로 돌려 본다
  const HOME = 1.2, orbit = { yaw: 0, pitch: 0, distance: HOME };
  let last = null, waiting = false;
  points.canvas.width = 540, points.canvas.height = 720, points.canvas.classList.add('orbit');
  function render() {
    waiting = false;
    if (!last || !active()) return;
    if (last._live === undefined) last._live = unpack(last);
    const live = last._live;
    if (!live) return void (points.info.textContent = tr('iphone-slam.phone_points.unknown_point_format'));
    const W = points.canvas.width, H = points.canvas.height, image = points.context.createImageData(W, H);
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
    points.context.putImageData(image, 0, 0);
    points.info.textContent = tr('iphone-slam.phone_points.points', live.count.toLocaleString());
  }
  const redraw = () => { if (!waiting) waiting = true, requestAnimationFrame(render); };
  host.onTopic(TOPIC, (cloud) => { last = cloud; redraw(); }, { kind: 21, qos: 'sensor' });
  let grab = null;
  points.canvas.addEventListener('pointerdown', (e) => { grab = [e.clientX, e.clientY]; points.canvas.setPointerCapture(e.pointerId); });
  points.canvas.addEventListener('pointermove', (e) => {
    if (!grab) return;
    orbit.yaw += (e.clientX - grab[0]) * 0.006, orbit.pitch -= (e.clientY - grab[1]) * 0.006, grab = [e.clientX, e.clientY], redraw();
  });
  points.canvas.addEventListener('pointerup', () => { grab = null; });
  points.canvas.addEventListener('wheel', (e) => { e.preventDefault(); orbit.distance = Math.min(6, Math.max(0.2, orbit.distance * Math.exp(e.deltaY * 0.001))), redraw(); }, { passive: false });
  const reset = () => { orbit.yaw = orbit.pitch = 0, orbit.distance = HOME, redraw(); };
  points.canvas.addEventListener('dblclick', reset);
  const button = document.createElement('button');
  button.textContent = tr('iphone-slam.phone_points.reset_view'), button.title = tr('iphone-slam.phone_points.as_the_camera_sees_it');
  button.addEventListener('click', reset);
  points.info.before(button);
}

export function init(host) {
  initCamera(host);
  host.addOverlay({ key: 'phone_points', topics: [TOPIC], label: tr('iphone-slam.phone_points.iphone_point_cloud_what_it'), tool: 'Points', color: '#4fc3f7', order: 21, draw2d() {}, draw3d: (ctx, info) => draw(host, info) });
}
