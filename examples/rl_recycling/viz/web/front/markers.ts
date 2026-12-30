// What the mission-marker editor puts on the map and how it is stored: markers and zones of the map's markers.yaml (map_marker node, srf_msgs/MapMarkers)
//     회수통 영역 (구역)   bin_<태그>           kind bin      tag · category        — 두 모서리 클릭
//     회수통 앞 자리 (마커) bin_<태그>_approach  kind approach role=bin_approach · tag · category — Nav2 로 갈 목표 자세 (자리 → 바라볼 쪽)
//     로봇 출발점 (마커)    robot_home           kind home     role=start — 지도를 불러올 때 이 자리를 initialpose 로 (srf map_catalog)
//     셀 · 게이트 (구역)    cell_N · gate_N     — 셀 테두리는 costmap 벽, 게이트와 겹친 곳만 열린다 (셀 사이는 게이트로만)
import { t } from 'srf-viz/i18n';

export type MapMarkers = SrfViz.Messages[19];
export type Marker = MapMarkers['markers'][number];
export type Zone = MapMarkers['zones'][number];
export interface Point { x: number; y: number }
export interface Place extends Point { yaw: number }

export const BINS = [
  { tag: 30, category: 'can', label: t('rl_recycling.mission.can') },
  { tag: 31, category: 'pet', label: t('rl_recycling.mission.pet_bottle') },
  { tag: 32, category: 'paper', label: t('rl_recycling.mission.paper_carton') },
];
export type Bin = (typeof BINS)[number];
export const BIN_HEIGHT = 0.25;  // 상자 높이 (m) — 표시·3D 용
export const zoneName = ({ tag }: Bin) => `bin_${tag}`;

/** 자리 + 바라볼 쪽 하나 */
export interface Spot { key: string; label: SrfViz.Said; name: string; kind: string; color: string; properties: Record<string, string>; find(markers: Marker[]): Marker | undefined }
export const SPOTS: Spot[] = [
  ...BINS.map(({ tag, category, label }) => ({
    key: `a${tag}`, label: t('rl_recycling.mission.in_front_of_the_bin', label), name: `bin_${tag}_approach`, kind: 'approach', color: '#ff8c42',
    properties: { role: 'bin_approach', tag: String(tag), category },
    find: (markers: Marker[]) => markers.find((marker) => marker.name === `bin_${tag}_approach`),
  })),
  {
    key: 'start', label: t('rl_recycling.mission.robot_start'), name: 'robot_home', kind: 'home', color: '#5cc8ff', properties: { role: 'start' },
    find: (markers) => markers.find((marker) => marker.properties.role === 'start'),  // map_catalog 는 이름이 아니라 role=start 로 찾는다
  },
];
// 셀 (구역 box, 두 모서리) · 게이트 (구역 path, 두 점 = 선): 게이트는 "이 선을 따라 지나라" — nav_cell_planner 가 두 점을 웨이포인트로 찍는다
export const AREAS = {
  cell: { kind: 'cell', label: t('rl_recycling.mission.cell'), stroke: 'rgba(120, 170, 255, 0.95)', fill: 'rgba(120, 170, 255, 0.06)' },
  gate: { kind: 'gate', label: t('rl_recycling.mission.gate'), stroke: 'rgba(255, 209, 102, 0.95)', fill: 'rgba(255, 209, 102, 0.35)' },
};
export type Area = (typeof AREAS)[keyof typeof AREAS];
export const areaOf = ({ kind }: Zone): Area | undefined => AREAS[kind as keyof typeof AREAS];
/** 셀 이동의 목표 (저장하지 않는다) */
export const TARGET = { label: t('rl_recycling.mission.cell_goal') };

/** 지도에 찍는 중인 것. start = 예상 경로의 시작, first = 지금 것의 첫 클릭 */
export interface Picking { area?: Area; bin?: Bin; spot?: Spot; target?: boolean; search?: boolean; preview?: boolean; start?: Place; first: Point | null }

/** nav_cell/plan · goto · preview 의 답 (nav_cell_planner). blocked = 막힌 구간 */
export interface CellPath {
  ok: boolean; error?: string; accepted?: boolean; cells: string[]; gates: string[]; waypoints: (Place & { name?: string })[];
  path?: [number, number][]; path_error?: string; blocked?: { from: number; to: number };
}
export type Preview = CellPath & { start: Place };

export const yawOf = ({ x, y, z, w }: Marker['pose']['orientation']) => Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
export const towards = (from: Point, to: Point) => Math.atan2(to.y - from.y, to.x - from.x);

// 탐색 경로 = 마커 search_1, search_2, … (kind search, 자리 + 바라볼 쪽) 번호 순 — mission 이 이 순서로 돈다
export const searchNo = ({ name }: Marker) => Number(name.slice(7));
export const searchPoints = (markers: Marker[]) => markers.filter(({ kind, name }) => kind === 'search' && /^search_\d+$/.test(name)).sort((a, b) => searchNo(a) - searchNo(b));
