// What formation/map and formation/status answer (viz/nodes/control_room_node.cpp, viz/formation/formation.cpp)
export interface Pose { x: number; y: number; yaw: number }
export interface LabMap {
  name: string; width: number; height: number; resolution: number; x: number; y: number;
  /** [value, how many cells, …] from the bottom left, row by row */
  cells: number[];
  zones: { name: string; kind: string; polygon: [number, number][] }[];
}
export interface Robot {
  app: string; name: string; map: boolean;
  pose?: Pose; home?: Pose; goal?: Pose;
  state: 'waiting' | 'formation' | 'returning' | 'charging' | 'charged' | 'homing' | 'going';
  /** the driving mode. true = number 1 chooses where it goes and the others follow, false = only to the place picked on the map */
  automatic: boolean; place?: Pose;
  /** where it looks at the place, if that was picked too */
  heading?: number;
  /** from the robot to the place it goes to. A robot that follows another one has none */
  way?: [number, number][];
  number?: number; detail?: string;
  /** m between the back of the robot ahead and the front of this one */
  gap?: number;
}
export interface Charger extends Pose { name: string; robot: string }
/** what the next press on the map gives: the initial pose of the robot or the place it goes to, or nothing */
export type Picking = { robot: Robot; what: 'pose' | 'place' } | null;
export interface Status { running: boolean; blocked: string; note: string; robots: Robot[]; chargers: Charger[];
  /** App → why the map did not reach it */
  map_errors: Record<string, string>;
  /** App → how full the battery is, %. A robot that does not tell it is not here */
  batteries: Record<string, number>;
}
export interface Reply { ok: boolean; error: string }

/** the same steps as the OpenCR panel */
export const batteryColor = (percent: number) => (percent >= 50 ? '#54d18c' : percent >= 25 ? '#ffb36b' : '#ff6b6b');

const COLORS = ['#54d18c', '#5aa9ff', '#ffb36b', '#c58cff', '#ff8fa3', '#5fd7d7'];
/** the scan of a robot. Without a number: another color for each, by its place in the list */
const UNNUMBERED = ['#ffe066', '#ff6ad5', '#7dff6a', '#4de1ff', '#ff7a3d', '#d9b3ff'];
export const scanColorOf = (number = 0, place = 0) => (number > 0 ? colorOf(number) : UNNUMBERED[place % UNNUMBERED.length]);
export const colorOf = (number = 0) => (number > 0 ? COLORS[(number - 1) % COLORS.length] : '#8a97a8');
