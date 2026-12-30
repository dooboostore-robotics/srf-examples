import { t } from 'srf-viz/i18n';
import defineDetection, { type Detection } from './Detection.ts';
import defineMissionMap, { type MissionMap } from './MissionMap.ts';
import definePolicy, { type Policy } from './Policy.ts';
import defineRecycle, { type Recycle } from './Recycle.ts';
import defineSkills, { type Skills } from './Skills.ts';

/** The element with its host: it starts by itself once it is on the page */
const made = <T extends HTMLElement & { host: SrfViz.Host }>(define: (w: Window) => string, host: T['host']) => Object.assign(document.createElement(define(window)) as T, { host });

export const plugins = {
  // 분리수거 패널: 시작 · 중지와 미션 정책
  recycle(host: Recycle['host']) {
    host.addPanel(t('rl_recycling.recycle.recycling')).append(made<Recycle>(defineRecycle, host));
  },
  // 미션 패널 (스킬) 과 가운데 '미션 마커' 탭 (지도에 경기장 설정을 찍는다)
  mission(host: Skills['host'] & MissionMap['host']) {
    const map = made<MissionMap>(defineMissionMap, host);
    host.addPanel(t('rl_recycling.mission.mission')).append(Object.assign(made<Skills>(defineSkills, host), { map }));
    host.addView({ id: 'mission_marker', title: t('rl_recycling.mission.mission_markers') }).panel.append(map);
  },
  // 학습한 정책 (주행 · 집기) 과 검출 서버
  rl(host: Policy['host'] & Detection['host']) {
    host.addPanel(t('rl_recycling.rl.learned_policy_rl')).append(made<Policy>(definePolicy, host));
    host.addPanel(t('rl_recycling.rl.detection_server')).append(made<Detection>(defineDetection, host));
  },
};
