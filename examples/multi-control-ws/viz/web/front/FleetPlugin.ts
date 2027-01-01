import { t } from 'srf-viz/i18n';
import defineFleet, { type Fleet, type Reply, type Status } from './Fleet.ts';

export type FleetHost = {
  callService(name: 'fleet/status', request: object): Promise<Status>;
  callService(name: `fleet/${string}`, request: object): Promise<Reply>;
} & SrfViz.Host;

/**
 * 미션 패널 (viz 중앙 서버의 배차 · 교통 관제 — viz/nodes/dispatcher · traffic_scheduler): lessons 21 의 재배정 미션. 화면은 Fleet.ts
 *   로봇이 붙으면 배차가 공유 지도 (artifacts/viz/maps) 를 넣고 출발점에서 localization 을 켠다 → 준비.
 *   계획: keep (J17 을 처음 담당이 그대로) · reassign (가장 빨리 끝낼 로봇, 담당이 바뀌면 인계 초를 더한다). 시작하면 주문마다 정한 시각에 보낸다.
 *   교통: 로봇마다 그래프 경로를 정점 하나씩 — 다음 정점 · 공용 구간 (C · E · D · W) 을 다른 로봇이 쓰면 기다린다.
 */
export class FleetPlugin implements SrfViz.PluginDefinition {
  private timer = 0;  // 보이는 동안

  readonly menu: SrfViz.PluginMenu<Fleet> = {
    title: t('multi-control-ws.fleet.fleet_mission'), allApps: true,
    factory: ({ window }) => Object.assign(window.document.createElement(defineFleet(window)) as Fleet, { call: (method: string, params: object = {}) => this.host.callService(`fleet/${method}`, params) }),
    connected: ({ window }, fleet) => {
      this.timer = window.setInterval(() => this.refresh(fleet), 500);
      this.refresh(fleet);
    },
    disconnected: ({ window }) => window.clearInterval(this.timer),
  };

  constructor(private readonly host: FleetHost) {
    // 이 패널 밖에서도: srf-viz 의 Apps 카드 · 대상 목록 · 로봇 표가 끊겼다고 표시한 것에 붉은 테두리
    const { document } = host.window, style = document.createElement('style');
    style.textContent = `
      .apps-card.stale { border: 2px solid var(--danger, #e66); filter: none; }
      .target-row:has(> .target-dot.off), .view-app:has(.dot.off), .app-panel > summary:has(> .dot.off) { outline: 2px solid var(--danger, #e66); outline-offset: -2px; border-radius: 4px; }
    `;
    document.head.append(style);
  }

  private async refresh(fleet: Fleet) {
    const status = await this.host.callService('fleet/status', {}).catch(() => undefined);  // viz 가 다시 붙는 중
    if (status !== undefined) fleet.show(status);
  }
}
