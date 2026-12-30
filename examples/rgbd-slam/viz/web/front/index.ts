import { t } from 'srf-viz/i18n';
import { drawSlamConfig, watchSlamConfig } from 'srf-map';
import defineHandheld, { type Handheld } from './Handheld.ts';

// 테스트 패널 (rgbd_slam_real): 시작 → 5 초 뒤 그 자리에서 SLAM · 기록을 새로 시작, 끝 → 기록을 닫는다. 화면은 Handheld.ts
type HandheldHost = {
  onTopic(name: `handheld/${string}`, callback: (message: { data: string }) => void): () => void;
  rpc(method: 'handheld/start' | 'handheld/stop'): Promise<{ ok?: boolean; error?: string }>;
} & Parameters<typeof watchSlamConfig>[0];

export const plugins = {
  handheld(host: HandheldHost) {
    const body = host.addPanel(t('rgbd-slam.handheld.panel'));
    const handheld = document.createElement(defineHandheld(window)) as Handheld;
    handheld.call = async (method) => {
      const reply = await host.rpc(`handheld/${method}`).catch((error: Error) => ({ error: error.message }));
      if (reply?.error) host.toast(reply.error);
    };
    const setup = document.createElement('div');
    body.append(handheld, setup);
    watchSlamConfig(host, body, (config) => drawSlamConfig(setup, config, { slow: 25 }));  // 25 아래면 빨갛게: 장 사이가 벌어지면 돌기를 놓친다
    host.onTopic('handheld/rates', ({ data }) => handheld.rates(data));
    host.onTopic('handheld/phone_align', ({ data }) => handheld.align(data));
    host.onTopic('handheld/session', ({ data }) => handheld.session(data));
  },
};
