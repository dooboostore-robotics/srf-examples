// The tab "Move the arms by phone": the IMU of both iPhones, start and stop of the node iphone_imu_arm_teleop, and the arms as they go (viz/web/iphone_imu_arm_teleop_web_plugin.hpp)
import { t, tr } from 'srf-viz/i18n';
import { Scene3d } from 'srf-viz/scene3d';
import { ArmWays, GHOST, NO_WAY, type ArmMover } from 'openarm-srf';
import definePhoneMotion, { type PhoneMotion } from './PhoneMotion.ts';
import defineTeleop, { DIALS, type Teleop } from './Teleop.ts';

type Answer = Promise<{ error?: string }>;
type TeleopHost = {
  onTopic(name: 'diagnostics', callback: (message: SrfViz.Messages[10]) => void): () => void;
  onTopic(name: `${string}/target_joint_states`, callback: (message: SrfViz.Messages[7]) => void): () => void;
  latest(name: 'joint_states'): SrfViz.Messages[7] | undefined;
  onTopic(name: `${string}/target_pose`, callback: (message: SrfViz.Messages[12]) => void): () => void;
  onTopic(name: `${string}/imu/data`, callback: (message: SrfViz.Messages[5]) => void): () => void;
  rpc(method: 'teleop/start' | 'teleop/stop'): Answer;
} & SrfViz.Host;

const NODE = 'iPhone arm teleop';  // its name on `diagnostics`
const SILENT_MS = 3000, GOAL_MS = 500;
const WAY_POINTS = 24;
const GOAL_COLORS = { left: '#ffb347', right: '#4fc3f7' }, AXES = ['#ff6b6b', '#54d18c', '#6aa9ff'];

/** entry.options: phone → the controller of its arm (configs/teleop.yaml). mover: that of the OpenArm panel, whose moves are shown here too */
export function teleopTab(host: TeleopHost, entry: { options: Record<string, string> }, mover: () => ArmMover | null) {
  const view = host.addView({ id: 'iphone_imu_arm_teleop', title: t('teleop.title') });
  const teleop = document.createElement(defineTeleop(window)) as Teleop;
  const scene = new Scene3d({ yaw: -1.57, pitch: 1.2, distance: 1.45, tx: 0, ty: 0, tz: 0.42 });  // from behind the arms: left is left
  scene.lookOnly();
  const ways = new ArmWays(scene, host);
  /** where each phone wants the hand of its arm */
  const goals = new Map<'left' | 'right', { pose: SrfViz.Messages[12]['pose']; at: number }>();
  /** the joints each arm is on its way to, and why it cannot get where the phone points ('' = it can) */
  const targets = new Map<'left' | 'right', { joints: Map<string, number>; at: number }>(), unreachable = new Map<'left' | 'right', string>();
  const sideOf = (controller: string) => (controller.startsWith('left') ? 'left' : 'right');
  const phones = new Map(Object.entries(entry.options).map(([phone, controller]) => {
    const motion = document.createElement(definePhoneMotion(window)) as PhoneMotion;
    motion.phone = phone;
    motion.arm = t(controller.startsWith('left') ? 'openarm-srf.arms.left' : 'openarm-srf.arms.right');
    host.onTopic(`${phone}/target_pose`, ({ pose }) => goals.set(sideOf(controller), { pose, at: performance.now() }));
    host.onTopic(`${phone}/target_joint_states`, ({ names, positions }) => targets.set(sideOf(controller), { joints: new Map(names.map((name, i) => [name, positions[i]])), at: performance.now() }));
    host.onTopic(`${phone}/imu/data`, (message) => motion.imu(message));
    return [phone, motion] as const;
  }));
  const done = (answer: Answer) => answer.then(({ error }) => error ?? '', (error: Error) => error.message);
  teleop.phones = [...phones.values()];
  teleop.arms = scene.canvas;
  teleop.start = async () => { const why = await done(host.rpc('teleop/start')); return why && t('teleop.not_started', why); };
  teleop.stop = async () => { const why = await done(host.rpc('teleop/stop')); return why && t('teleop.not_stopped', why); };
  teleop.set = async (dial, value) => {
    const { results } = await host.setParameters('iphone_imu_arm_teleop', { [dial]: value }).catch((error: Error) => ({ results: [{ successful: false, reason: error.message }] }));
    return results?.[0]?.successful ? '' : t('teleop.not_set', results?.[0]?.reason ?? '');
  };
  view.panel.append(teleop);

  let heardAt = -Infinity;
  host.onTopic('diagnostics', (message) => {
    const status = message.status.find(({ name }) => name === NODE);
    if (!status) return;
    heardAt = performance.now();
    const get = (key: string) => status.values.find((value) => value.key === key)?.value ?? '-', at = status.message.indexOf(': ');
    const arms = (which: (phone: string) => boolean) => [...phones].filter(([phone]) => which(phone)).map(([, { arm }]) => arm);
    const waiting = arms((phone) => get(`${phone}/waiting`) === 'true'), stands = (phone: string) => !['', '-'].includes(get(`${phone}/blocked`)), blocked = arms(stands), slow = arms((phone) => get(`${phone}/slow`) === 'true' && !stands(phone));
    const step = (phone: string) => (get(`${phone}/waiting`) === 'true' ? '-' : get(`${phone}/calibration`)), calibrating = arms((phone) => !['-', 'done'].includes(step(phone)));
    teleop.show(get('state') === 'active', at < 0 ? '' : status.message.slice(at + 2), { waiting, calibrating, blocked, slow });
    for (const { name } of DIALS) teleop.dial(name, get(name) === '-' ? null : Number(get(name)), Number(get(`${name}_limit`)) || undefined);
    for (const [phone, controller] of Object.entries(entry.options)) unreachable.set(sideOf(controller), get(`${phone}/unreachable`) === '-' ? '' : get(`${phone}/unreachable`));
    for (const [phone, motion] of phones) motion.turned(get(`${phone}/turned`)), motion.calibration(step(phone), Number(get(`${phone}/calibration_left`)) || 0);
  });
  const forget = () => {
    heardAt = -Infinity;
    teleop.show(null, '');
    for (const { name } of DIALS) teleop.dial(name, null);
    for (const motion of phones.values()) motion.turned('-'), motion.calibration('-', 0);
  };
  setInterval(() => {
    for (const motion of phones.values()) motion.tick();
    if (performance.now() - heardAt > SILENT_MS) forget();
  }, 1000);
  window.addEventListener('app-reference', () => { forget(); for (const motion of phones.values()) motion.imu(null); });

  /** the point the phone wants, its axes, and how far the hand is from it */
  const drawGoal = (side: 'left' | 'right', { position: p, orientation: q }: SrfViz.Messages[12]['pose'], hand: number[]) => {
    const { context } = scene, no = !!unreachable.get(side), color = no ? `rgb(${NO_WAY})` : GOAL_COLORS[side], point = [p.x, p.y, p.z], goal = scene.project(point);
    if (!goal) return;
    const axes = [
      [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y + q.w * q.z), 2 * (q.x * q.z - q.w * q.y)],
      [2 * (q.x * q.y - q.w * q.z), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z + q.w * q.x)],
      [2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)],
    ];
    context.setLineDash([5, 4]);
    scene.line([scene.project(hand), goal], color, 2);
    context.setLineDash([]);
    axes.forEach((axis, i) => scene.line([goal, scene.project(axis.map((value, k) => point[k] + 0.09 * value))], AXES[i], 3));
    context.fillStyle = color;
    context.beginPath();
    context.arc(goal.x, goal.y, 8, 0, 2 * Math.PI);
    context.fill();
    context.font = '600 13px system-ui, sans-serif';
    context.fillText(tr(no ? 'teleop.goal_no_way' : 'teleop.goal', tr(`openarm-srf.arms.${side}`), Math.round(100 * Math.hypot(...point.map((value, i) => value - hand[i])))), goal.x + 14, goal.y - 12);
  };

  /** the arm where it is going, see-through, and the way of its hand: every joint goes as fast as the others and stands when it is there, as the node moves them */
  const drawWay = (side: 'left' | 'right', target: Map<string, number>, links: NonNullable<ReturnType<TeleopHost['urdfTransforms']>>) => {
    const state = host.latest('joint_states');
    if (!state) return;
    const now = new Map(state.names.map((name, i) => [name, state.positions[i]])), most = Math.max(...[...target].map(([name, to]) => Math.abs(to - (now.get(name) ?? to))));
    if (most < 0.03) return;
    const at = (part: number) => host.urdfTransforms(new Map([...now, ...[...target].map(([name, to]) => { const from = now.get(name) ?? to; return [name, from + Math.max(-most * part, Math.min(most * part, to - from))] as const; })]))!;
    const color = unreachable.get(side) ? NO_WAY : GHOST;
    ways.ghost(target, links, color);
    scene.line(Array.from({ length: WAY_POINTS + 1 }, (_, i) => { const hand = at(i / WAY_POINTS).get(`openarm_${side}_hand_tcp`)!; return scene.project([hand[0][3], hand[1][3], hand[2][3]]); }), `rgb(${color})`, 3);
  };

  const draw = () => {
    requestAnimationFrame(draw);
    if (!scene.begin()) return;
    scene.parts(host.urdfVisuals());
    const links = host.urdfTransforms();
    ways.mover = mover();
    if (links) ways.draw(links);
    if (links) for (const [side, { joints, at }] of targets) if (performance.now() - at < GOAL_MS) drawWay(side, joints, links);
    for (const [side, { pose, at }] of goals) {
      const hand = links?.get(`openarm_${side}_hand_tcp`);
      if (hand && performance.now() - at < GOAL_MS) drawGoal(side, pose, [hand[0][3], hand[1][3], hand[2][3]]);
    }
  };
  requestAnimationFrame(draw);
}
