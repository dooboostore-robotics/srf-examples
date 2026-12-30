import { t } from 'srf-viz/i18n';
import { liveOf, type Cloud } from './cloud.ts';
import definePhoneCamera, { type Image, type PhoneCamera } from './PhoneCamera.ts';

// 1) 'iPhone 카메라' 탭: 색 영상과 점 구름을 나란히 (PhoneCamera.ts)
// 2) 3D 탭: 폰이 지금 보는 점 구름 (pointcloud). 받은 장마다 한 번 풀고, 폰의 프레임을 map 으로 옮겨 그린다 (realsense-srf viz/web/front/index.ts 의 drawLivePoints 와 같은 방식)
const COLOR = 'color_image/compressed', TOPIC = 'pointcloud';
type PhoneHost = {
  onTopic(name: typeof COLOR, callback: (image: Image) => void): () => void;
  onTopic(name: typeof TOPIC, callback: (cloud: Cloud) => void, options: SrfViz.TopicOptions): () => void;
  latest(name: typeof TOPIC): Cloud | undefined;
  topicInfo(name: string): { muted?: string[] } | undefined;
} & SrfViz.Host;

function drawPoints(host: PhoneHost, info: SrfViz.View3d) {
  const cloud = host.latest(TOPIC);
  if (!cloud || !cloud.fields) return;
  const pose = host.frameTransform3d(cloud.header.frame);
  if (!pose) return;
  const live = liveOf(cloud);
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

function camera(host: PhoneHost) {
  const view = host.addView({ id: 'phone_camera', title: t('iphone-slam.phone_points.iphone_camera'), apps: 'none' });
  const phone = document.createElement(definePhoneCamera(window)) as PhoneCamera;
  phone.active = () => view.panel.classList.contains('active');
  view.panel.append(phone);
  // 탭을 열면 두 토픽을 받는다: iPhone 탭은 자기가 안 보이면 색 영상 구독을 끄고, 왼쪽 목록에서 앱별로 꺼 둔 것도 있을 수 있다 (0.3 초 뒤: 그 탭이 끈 다음에)
  let shown = false;
  const listen = () => {
    const now = phone.active();
    if (now && !shown) setTimeout(() => {
      for (const name of [COLOR, TOPIC]) for (const app of ['', ...(host.topicInfo(name)?.muted ?? [])]) host.rpc('topic/subscribe', app ? { name, app } : { name }).catch(() => {});
    }, 300);
    shown = now;
  };
  new MutationObserver(listen).observe(view.panel, { attributes: true, attributeFilter: ['class'] });
  listen();
  host.registerTopic({ name: COLOR, kind: 17, qos: 'sensor', source: 'iPhone' }).catch(() => {});
  host.onTopic(COLOR, (image) => phone.color(image));
  host.onTopic(TOPIC, (cloud) => phone.points(cloud), { kind: 21, qos: 'sensor' });
}

export const plugins = {
  phone_points(host: PhoneHost) {
    camera(host);
    host.addOverlay({ key: 'phone_points', topics: [TOPIC], label: t('iphone-slam.phone_points.iphone_point_cloud_what_it'), tool: 'Points', color: '#4fc3f7', order: 21, draw2d() {}, draw3d: (_context, info) => drawPoints(host, info) });
  },
};
