import { t } from 'srf-viz/i18n';
import defineLegs, { type Ask, type Body, type Legs, type Pose, type Walk } from './Legs.ts';

const POSE = 12;  // geometry_msgs/PoseStamped on the wire
const NODE = 'controller_manager', FEET = 'walk_controller.feet', SHAPE = 'walk_controller.shape', SPEED = 'walk_controller.speed', STEP = { 1: 'walk_controller.step_length', 2: 'walk_controller.pairs.step_length' };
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
  subscribe(name: 'pick_status', callback: (message: { data: string }) => void): () => void;
  subscribe(name: 'body_pose_state', callback: (message: PoseStamped) => void): () => void;
} & SrfViz.Host;

/** The tab "Legs": stand up, sit down, how high and how tilted it stands, poses and little shows, and to pick up what is in front and put it on its back. Walking is in "Teleop" */
export class LegsPlugin implements SrfViz.PluginDefinition {
  readonly menu: SrfViz.PluginMenu<Legs>;

  constructor(private readonly host: LegsHost) {
    const panel = host.window.document.createElement(defineLegs(host.window)) as Legs;
    const why = (answer: Promise<Answer>) => answer.then(({ success, message }) => success ? '' : message, (error: Error) => error.message);
    panel.ask = (what) => why(host.callService(`legs/${what}`));
    panel.pose = (name) => why(host.callService('legs/pose', { name }));
    panel.hold = (body) => this.hold(body);
    let feet: Walk['feet'] = 2;  // each way to walk has its own step
    const readWalk = () => host.getParameters(NODE, [FEET, SHAPE, SPEED, STEP[1], STEP[2]]).then(({ values }) => {
      if (!values?.[FEET]) return panel.showWalk(null);
      feet = values[FEET] as Walk['feet'];
      panel.showWalk({ feet, shape: values[SHAPE] as Walk['shape'], step: Number(values[STEP[feet]]), speed: Number(values[SPEED]) });
    }, () => panel.showWalk(null));
    panel.walk = (walk) => host.setParameters(NODE, walk.feet ? { [FEET]: walk.feet } : walk.step ? { [STEP[feet]]: walk.step } : walk.speed ? { [SPEED]: walk.speed } : { [SHAPE]: walk.shape! })
      .then(({ results }) => results?.[0]?.successful ? '' : results?.[0]?.reason || '?', (error: Error) => error.message).finally(readWalk);
    host.subscribe('body_pose_state', ({ pose }) => panel.show(read(pose)));
    host.subscribe('pick_status', ({ data }) => panel.showPick(String(data || '')));
    host.references.subscribe(() => { panel.show(null); panel.showPick(''); readWalk(); });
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
