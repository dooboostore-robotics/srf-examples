import { t } from 'srf-viz/i18n';
import { DeviceStatus } from 'srf-viz/device_status';
import { BOARDS, type Board, type State } from './Joints.ts';
import defineLegs, { type Ask, type Body, type Legs, type Limits, type Pose, type Walk } from './Legs.ts';

const POSE = 12;  // geometry_msgs/PoseStamped on the wire
const NODE = 'walk_controller', POLICY = 'policy', FEET = 'feet', SHAPE = 'shape', SPEED = 'speed', STEP = { 1: 'step_length', 2: 'pairs.step_length' };
const DEGREES = 180 / Math.PI;
type Answer = { success: boolean; message: string };
type PoseStamped = { pose: { position: { z: number }; orientation: { x: number; y: number; z: number; w: number } } };

export type LegsHost = {
  /** the walk controller of the App (★): what it says when it cannot, e.g. under an E-STOP */
  callService(name: `legs/${Ask}`): Promise<Answer>;
  /** of the poses node */
  callService(name: 'legs/pose', params: { name: Pose }): Promise<Answer>;
  getParameters(node: string, names: string[]): Promise<{ values?: Record<string, number | string> }>;
  setParameters(node: string, parameters: Record<string, number | string>): Promise<{ results?: SrfViz.ParameterResult[] }>;
  subscribe(name: 'diagnostics', callback: (message: SrfViz.Messages[10]) => void): () => void;
  subscribe(name: 'pick_status', callback: (message: { data: string }) => void): () => void;
  subscribe(name: 'joint_states', callback: (message: State) => void): () => void;
  subscribe(name: 'body_pose_state', callback: (message: PoseStamped) => void): () => void;
} & SrfViz.Host;

/** The tab "Legs": stand up, sit down, how high and how tilted it stands, poses and little shows, and to pick up what is in front and put it on its back. Walking is in "Teleop" */
export class LegsPlugin implements SrfViz.PluginDefinition {
  readonly menu: SrfViz.PluginMenu<Legs>;

  constructor(private readonly host: LegsHost, limits: Limits) {
    const panel = host.window.document.createElement(defineLegs(host.window)) as Legs;
    panel.limits = limits;
    const why = (answer: Promise<Answer>) => answer.then(({ success, message }) => success ? '' : message, (error: Error) => error.message);
    panel.ask = (what) => why(host.callService(`legs/${what}`));
    panel.pose = (name) => why(host.callService('legs/pose', { name }));
    panel.hold = (body) => this.hold(body);
    let feet: Walk['feet'] = 2;  // each way to walk has its own step
    let asked = 0, known = false;  // an App that has just started does not answer yet: asked again while it tells how it stands
    const readWalk = () => (asked = Date.now(), host.getParameters(NODE, [POLICY, FEET, SHAPE, SPEED, STEP[1], STEP[2]])).then(({ values }) => {
      known = Boolean(values?.[FEET]);
      if (!values?.[FEET]) return panel.showWalk(null);
      feet = values[FEET] as Walk['feet'];
      panel.showWalk({ policy: values[POLICY] as Walk['policy'], feet, shape: values[SHAPE] as Walk['shape'], step: Number(values[STEP[feet]]), speed: Number(values[SPEED]) });
    }, () => { known = false; panel.showWalk(null); });
    panel.walk = (walk) => host.setParameters(NODE, walk.policy ? { [POLICY]: walk.policy } : walk.feet ? { [FEET]: walk.feet } : walk.step ? { [STEP[feet]]: walk.step } : walk.speed ? { [SPEED]: walk.speed } : { [SHAPE]: walk.shape! })
      .then(({ results }) => results?.[0]?.successful ? '' : results?.[0]?.reason || '?', (error: Error) => error.message).finally(readWalk);
    host.subscribe('body_pose_state', ({ pose }) => {
      panel.show(read(pose));
      if (!known && Date.now() - asked > 2000) readWalk();
    });
    host.subscribe('joint_states', (state) => panel.showJoints(state));
    for (const board of Object.keys(BOARDS) as Board[]) {
      const status = new DeviceStatus(host, `OpenCR ${board}`, () => panel.showBoard(board, { current: Number(status.value('supply_current')), limit: Number(status.value('supply_limit')) }));
    }
    const walking = new DeviceStatus(host, 'Walk', () => panel.showWalking({ step: Number(walking.value('step_length')), speed: Number(walking.value('speed')), shape: String(walking.value('shape')), blocked: String(walking.value('blocked') ?? ''), height: Number(walking.value('step')), learned: walking.value('learned') === 'ready' }));
    host.subscribe('pick_status', ({ data }) => panel.showPick(String(data || '')));
    host.references.subscribe(() => { panel.show(null); panel.showWalking(null); panel.showJoints(null); for (const board of Object.keys(BOARDS) as Board[]) panel.showBoard(board, null); panel.showPick(''); readWalk(); });
    this.menu = { title: t('chameleon.legs.title'), factory: panel };
  }

  /** body_pose: the plate over the floor, as the walk controller takes it */
  private hold({ height, roll, pitch, yaw }: Body) {
    const out = new this.host.Writer(), [r, p, y] = [roll, pitch, yaw].map((angle) => angle / DEGREES / 2);
    const [cr, sr, cp, sp, cy, sy] = [Math.cos(r), Math.sin(r), Math.cos(p), Math.sin(p), Math.cos(y), Math.sin(y)];
    out.f64(0), out.str('base_footprint');
    for (const value of [0, 0, height / 100]) out.f64(value);
    for (const value of [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy]) out.f64(value);
    this.host.publish('body_pose', POSE, out.result(), { moves: true });
  }
}

function read({ position, orientation: { x, y, z, w } }: PoseStamped['pose']): Body {
  return {
    height: position.z * 100,
    roll: Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * DEGREES,
    pitch: Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))) * DEGREES,
    yaw: Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * DEGREES,
  };
}
