// <chameleon-legs>: the buttons "Stand up" and "Sit down", "Pick up" and "Put on the back", poses and little shows, and how the body is held while it stands: height, tilt, twist. What they do goes out through ask, pose and hold
import { elementDefine, eventChangeDelegateLight, eventClickDelegateLight, eventInputDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import defineJoints, { type Board, type Joints, type State } from './Joints.ts';

const DEGREES = 180 / Math.PI;
/** cm above the floor, degrees. scale: from m and rad, which the limits are in */
export const WAYS = [
  { name: 'height', level: 12.4, unit: ' cm', scale: 100 },
  { name: 'pitch', level: 0, unit: '°', scale: DEGREES },
  { name: 'roll', level: 0, unit: '°', scale: DEGREES },
  { name: 'yaw', level: 0, unit: '°', scale: DEGREES },
] as const;
/** How far each way goes: what the App gave when it registered the plugin (BodyLimits) */
export type Limits = Readonly<Record<`${'min' | 'max'}_${(typeof WAYS)[number]['name']}`, string>>;
export type Body = Record<(typeof WAYS)[number]['name'], number>;

/** Where the feet go when it walks. auto: wide where there is room */
const SHAPES = ['wide', 'narrow', 'auto'] as const;
export type Shape = (typeof SHAPES)[number];
/** Who says where the feet go when a person drives forward: the gait of the App, or what ml/rl_walk has learned */
const POLICIES = ['gait', 'rl'] as const;
export type Policy = (typeof POLICIES)[number];
/** How it walks: how many feet step at a time, where they go, how far a foot goes in one step (m), and how fast it moves, the share of the fastest */
export type Walk = { policy: Policy; feet: 1 | 2; shape: Shape; step: number; speed: number };

export type Ask = 'stand' | 'sit' | 'pick' | 'stow' | 'pick_stop';
/** of the poses node. Poses: it stays like that. Shows: level again at the end */
const POSES = ['tall', 'low', 'bow', 'look_up', 'lean_left', 'lean_right', 'twist_left', 'twist_right'] as const, SHOWS = ['wave', 'salute', 'push_ups', 'shake'] as const;
/** With music: the two buzzers. Dances on four feet, and shows on the floor, where all four legs are arms */
const DANCES = ['retro', 'ballad', 'band', 'latin', 'edm', 'wiggle'] as const, FLOOR = ['ripple', 'swim', 'superman', 'bird', 'crab'] as const;
export type Pose = 'level' | (typeof POSES)[number] | (typeof SHOWS)[number] | (typeof DANCES)[number] | (typeof FLOOR)[number];
/** of the pick node */
const PHASES = ['idle', 'look', 'near', 'aim', 'pick', 'holding', 'stow', 'stowed', 'failed', 'stopped'];
const WALL = 0.2;  // m: from here on it is no step any more
const BUSY = ['look', 'near', 'aim', 'pick', 'stow'];

export interface Legs extends HTMLElement {
  limits: Limits;
  /** '' when it is done, else why not */
  ask(what: Ask): Promise<string>;
  /** '' when it is done, else why not */
  pose(name: Pose): Promise<string>;
  hold(body: Body): void;
  /** '' when it is done, else why not */
  walk(walk: Partial<Walk>): Promise<string>;
  /** as the walk controller has it. null = not known */
  showWalk(walk: Walk | null): void;
  /** how it walks at this moment, from the joints: not what is set. blocked: why it does not go on ('' = it does), height: of what is ahead (m). null = nobody says so */
  showWalking(now: { step: number; speed: number; shape: string; blocked: string; height: number; learned: boolean } | null): void;
  /** how the body is now, from the joints. null = nobody says so */
  show(now: Body | null): void;
  /** joint_states as it came. null = nobody says so */
  showJoints(state: State | null): void;
  showBoard: Joints['showBoard'];
  /** pick_status: "<phase>" or "<phase>: <why>". '' = nobody says so: without a depth camera it cannot pick */
  showPick(status: string): void;
}

export default (w: Window) => {
  const tagName = 'chameleon-legs';
  if (w.customElements.get(tagName)) return tagName;
  const joints = defineJoints(w);

  @elementDefine(tagName, { window: w })
  class LegsImpl extends w.HTMLElement implements Legs {
    limits!: Limits;
    ask!: Legs['ask'];
    pose!: Legs['pose'];
    hold!: Legs['hold'];
    walk!: Legs['walk'];
    private walks: Walk | null = null;
    private now: Body | null = null;
    private picks = '';
    @query(joints) private joints!: Joints;
    @query('.picks') private picking!: HTMLElement;
    @query('.answer') private answer!: HTMLElement;

    @onConnectedBody
    render() {
      return `
        <style>
          chameleon-legs .btn-row { margin-top: 6px; }
          chameleon-legs button:disabled { background: transparent; border-color: var(--line); color: var(--muted); opacity: 0.6; cursor: default; }
          chameleon-legs .field { grid-template-columns: 96px minmax(0, 1fr) 64px; margin-top: 6px; }
          chameleon-legs select { grid-column: 2 / -1; }
          chameleon-legs .value { text-align: right; white-space: nowrap; }
          chameleon-legs .blocked { margin: 6px 0 0; color: var(--warn); }
          chameleon-legs .blocked:empty { display: none; }
          chameleon-legs .walking { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 8px; margin: 10px 0 4px; padding: 8px 10px; border: 1px solid var(--line); border-radius: 6px; }
          chameleon-legs .walking dt { color: var(--muted); }
          chameleon-legs .walking dd { margin: 2px 0 0; font-weight: 600; font-variant-numeric: tabular-nums; white-space: nowrap; }
        </style>
        <div class="btn-row">
          <button type="button" class="stand primary">${t('chameleon.legs.stand')}</button>
          <button type="button" class="sit">${t('chameleon.legs.sit')}</button>
        </div>
        <div class="btn-row">
          <button type="button" class="pick primary">${t('chameleon.pick.button')}</button>
          <button type="button" class="stow primary">${t('chameleon.pick.stow_button')}</button>
          <button type="button" class="pick_stop">${t('chameleon.pick.stop_button')}</button>
        </div>
        <p class="picks" role="status"></p>
        <p class="answer" role="status">${t('chameleon.legs.hint')}</p>
        <dl class="walking">${(['step', 'speed', 'shape'] as const).map((name) => `<div><dt>${t(`chameleon.walking.${name}`)}</dt><dd data-walking="${name}">–</dd></div>`).join('')}</dl>
        <p class="blocked" role="status"></p>
        <div class="field"><label for="chameleon-policy">${t('chameleon.walk.policy')}</label><select id="chameleon-policy" class="policy">${POLICIES.map((name) => `<option value="${name}"></option>`).join('')}</select></div>
        <div class="field"><label for="chameleon-feet">${t('chameleon.walk.feet')}</label><select id="chameleon-feet" class="feet">${[1, 2].map((feet) => `<option value="${feet}"></option>`).join('')}</select></div>
        <div class="field"><label for="chameleon-shape">${t('chameleon.walk.shape')}</label><select id="chameleon-shape" class="shape">${SHAPES.map((name) => `<option value="${name}"></option>`).join('')}</select></div>
        <div class="field"><label for="chameleon-step">${t('chameleon.walk.step')}</label><input type="range" id="chameleon-step" class="step" min="2" max="26" step="0.5" value="22"><output class="value"></output></div>
        <div class="field"><label for="chameleon-speed">${t('chameleon.walk.speed')}</label><input type="range" id="chameleon-speed" class="speed" min="30" max="100" step="5" value="100"><output class="value"></output></div>
        <div class="btn-row"><button type="button" class="stop danger">${t('chameleon.pose.stop')}</button></div>
        ${[SHOWS, DANCES, FLOOR, POSES.slice(0, 4), POSES.slice(4)].map((row) => `<div class="btn-row">${row.map((name) => `<button type="button" class="pose" data-pose="${name}">${t(`chameleon.pose.${name}`)}</button>`).join('')}</div>`).join('')}
        <${joints}></${joints}>
        ${WAYS.map(({ name, level, scale }) => `<div class="field"><label for="chameleon-${name}">${t(`chameleon.legs.${name}`)}</label><input type="range" id="chameleon-${name}" name="${name}" min="${(Number(this.limits[`min_${name}`]) * scale).toFixed(1)}" max="${(Number(this.limits[`max_${name}`]) * scale).toFixed(1)}" step="0.1" value="${level}"><output class="value"></output></div>`).join('')}
        <div class="btn-row"><button type="button" class="pose level" data-pose="level">${t('chameleon.legs.level')}</button></div>
        <p class="muted">${t('chameleon.legs.hold_hint')}</p>
      `;
    }

    @onConnectedAfter
    fill() {
      this.show(this.now);
      this.showWalk(this.walks);
      this.showPick(this.picks);
    }

    show(now: Body | null) {
      this.now = now;
      for (const { name, unit } of WAYS) {
        const value = this.querySelector<HTMLElement>(`[name=${name}] + .value`);
        if (value) value.textContent = now ? `${now[name].toFixed(1)}${unit}` : '–';
      }
    }

    showWalking(now: Parameters<Legs['showWalking']>[0]) {
      const cell = (name: string) => this.querySelector<HTMLElement>(`[data-walking=${name}]`);
      const [step, speed, shape] = ['step', 'speed', 'shape'].map(cell);
      const learned = this.querySelector<HTMLOptionElement>('.policy option[value=rl]');
      if (!step || !speed || !shape || !learned) return;
      learned.disabled = !now?.learned, say(learned, t(now?.learned ? 'chameleon.walk.rl' : 'chameleon.walk.rl_none'));
      step.textContent = now ? `${(now.step * 100).toFixed(1)} cm` : '–', speed.textContent = now ? `${(now.speed * 100).toFixed(0)} cm/s` : '–';
      say(shape, now ? t(`chameleon.walk.${now.shape}`) : '–');
      const blocked = this.querySelector<HTMLElement>('.blocked'), high = now?.height ?? 0, reason = now?.blocked === 'step' ? high > WALL ? 'wall' : high > 0 ? 'up' : 'down' : now?.blocked;
      if (blocked) say(blocked, reason ? t(`chameleon.blocked.${reason}`, Math.round(Math.abs(high) * 100)) : '');
    }

    showJoints(state: State | null) { this.joints?.show(state); }

    showBoard(board: Board, supply: { current: number; limit: number } | null) { this.joints?.showBoard(board, supply); }

    showWalk(walks: Walk | null) {
      this.walks = walks;
      const policy = this.querySelector<HTMLSelectElement>('.policy'), feet = this.querySelector<HTMLSelectElement>('.feet'), shape = this.querySelector<HTMLSelectElement>('.shape'), step = this.querySelector<HTMLInputElement>('.step'), speed = this.querySelector<HTMLInputElement>('.speed');
      if (!policy || !feet || !shape || !step || !speed) return;
      say(policy.options[0], t('chameleon.walk.gait'));
      for (const [control, name] of [[policy, 'policy'], [feet, 'feet'], [shape, 'shape'], [step, 'step'], [speed, 'speed']] as const) say(control, t(`chameleon.walk.${name}_what`), 'title');
      ['feet_1', 'feet_2', ...SHAPES].forEach((name, i) => say([...feet.options, ...shape.options][i], t(`chameleon.walk.${name}`)));
      policy.disabled = !walks;
      feet.disabled = shape.disabled = step.disabled = speed.disabled = !walks || walks.policy === 'rl';  // what it has learned has its own steps
      step.max = walks?.feet === 1 ? '16' : '26';  // cm, as kLongestStep and kLongestPairs of engine/walk/gait.hpp
      if (walks) policy.value = walks.policy, feet.value = String(walks.feet), shape.value = walks.shape, step.value = String(walks.step * 100), speed.value = String(Math.round(walks.speed * 100));
      this.walkText();
    }

    private walkText() {
      for (const [name, text] of [['step', (value: number) => `${value.toFixed(1)} cm`], ['speed', (value: number) => `${value} %`]] as const)
        this.querySelector<HTMLElement>(`.${name} + .value`)!.textContent = this.walks ? text(Number(this.querySelector<HTMLInputElement>(`.${name}`)!.value)) : '–';
    }

    @eventInputDelegateLight('.step, .speed')
    onSlide() { this.walkText(); }

    @eventChangeDelegateLight('.policy, .feet, .shape, .step, .speed')
    async onWalk(event: Event) {
      const { value, className } = event.target as HTMLInputElement;
      const why = await this.walk(className === 'policy' ? { policy: value as Policy } : className === 'feet' ? { feet: Number(value) as Walk['feet'] } : className === 'shape' ? { shape: value as Shape } : className === 'step' ? { step: Number(value) / 100 } : { speed: Number(value) / 100 });
      say(this.answer, why ? t('chameleon.legs.no', t(why)) : '');
    }

    showPick(status: string) {
      this.picks = status;
      if (!this.picking) return;
      const [phase, ...why] = status.split(': '), known = PHASES.includes(phase), busy = BUSY.includes(phase);
      say(this.picking, known ? t(`chameleon.pick.${phase}`, t(why.join(': '))) : t('chameleon.pick.none'));
      this.button('pick').disabled = !known || busy || phase === 'holding';
      this.button('stow').disabled = phase !== 'holding';
      this.button('pick_stop').disabled = !busy;
      for (const button of this.querySelectorAll<HTMLButtonElement>('.pose')) button.disabled = ['pick', 'holding', 'stow'].includes(phase);  // it has it in its hand. Before that a pose ends the search, as it ends another show
    }

    @eventClickDelegateLight('.pick')
    onPick() { return this.go('pick'); }

    @eventClickDelegateLight('.stow')
    onStow() { return this.go('stow'); }

    @eventClickDelegateLight('.pick_stop')
    onPickStop() { return this.go('pick_stop'); }

    /** whatever it does by itself: picking up, or a show */
    @eventClickDelegateLight('.stop')
    async onStop() {
      if (!this.button('pick_stop').disabled) return this.go('pick_stop');
      const why = await this.pose('level');
      say(this.answer, why ? t('chameleon.legs.no', t(why)) : '');
    }

    @eventClickDelegateLight('.stand')
    onStand() { return this.go('stand'); }

    @eventClickDelegateLight('.sit')
    onSit() { return this.go('sit'); }

    @eventInputDelegateLight('[type=range][name]')
    onDrag() { this.hold(Object.fromEntries(WAYS.map(({ name }) => [name, Number(this.slider(name).value)])) as Body); }

    @eventClickDelegateLight('.pose')
    async onPose(event: Event) {
      const name = (event.target as HTMLElement).closest<HTMLElement>('.pose')!.dataset.pose as Pose, why = await this.pose(name);
      if (!why) this.reset();
      say(this.answer, why ? t('chameleon.legs.no', t(why)) : '');
    }

    private button(name: Ask) { return this.querySelector<HTMLButtonElement>(`button.${name}`)!; }
    private slider(name: string) { return this.querySelector<HTMLInputElement>(`[name=${name}]`)!; }
    private reset() { for (const { name, level } of WAYS) this.slider(name).value = String(level); }

    private async go(what: Ask) {
      const why = await this.ask(what);
      if (!why) this.reset();  // both begin level
      say(this.answer, why ? t('chameleon.legs.no', t(why)) : what === 'stand' || what === 'sit' ? t(`chameleon.legs.${what}_done`) : '');
    }
  }

  return tagName;
};
