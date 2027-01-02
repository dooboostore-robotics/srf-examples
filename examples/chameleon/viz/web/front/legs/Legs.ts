// <chameleon-legs>: the buttons "Stand up" and "Sit down", "Pick up" and "Put on the back", poses and little shows, and how the body is held while it stands: height, tilt, twist. What they do goes out through ask, pose and hold
import { elementDefine, eventChangeDelegateLight, eventClickDelegateLight, eventInputDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';

/** cm above the floor, degrees. The limits are those of the walk controller (kHighest, kMostTilt, kMostTwist) */
export const WAYS = [
  { name: 'height', min: 6, max: 20, level: 12.4, unit: ' cm' },
  { name: 'pitch', min: -15, max: 15, level: 0, unit: '°' },
  { name: 'roll', min: -15, max: 15, level: 0, unit: '°' },
  { name: 'yaw', min: -25, max: 25, level: 0, unit: '°' },
] as const;
export type Body = Record<(typeof WAYS)[number]['name'], number>;

/** Where the feet go when it walks. auto: wide where there is room */
const SHAPES = ['wide', 'narrow', 'auto'] as const;
export type Shape = (typeof SHAPES)[number];
/** How it walks: how many feet step at a time, where they go, how far a foot goes in one step (m), and how fast it moves, the share of the fastest */
export type Walk = { feet: 1 | 2; shape: Shape; step: number; speed: number };

export type Ask = 'stand' | 'sit' | 'pick' | 'stow' | 'pick_stop';
/** of the poses node. Poses: it stays like that. Shows: level again at the end */
const POSES = ['tall', 'low', 'bow', 'look_up', 'lean_left', 'lean_right', 'twist_left', 'twist_right'] as const, SHOWS = ['wave', 'salute', 'push_ups', 'shake'] as const;
/** With music: the two buzzers. Dances on four feet, and shows on the floor, where all four legs are arms */
const DANCES = ['disco', 'waltz', 'rock', 'tango', 'trot'] as const, FLOOR = ['ripple', 'swim', 'superman', 'bird', 'crab'] as const;
export type Pose = 'level' | (typeof POSES)[number] | (typeof SHOWS)[number] | (typeof DANCES)[number] | (typeof FLOOR)[number];
/** of the pick node */
const PHASES = ['idle', 'look', 'near', 'aim', 'pick', 'holding', 'stow', 'stowed', 'failed', 'stopped'];
const BUSY = ['look', 'near', 'aim', 'pick', 'stow'];

export interface Legs extends HTMLElement {
  /** '' when it is done, else why not */
  ask(what: Ask): Promise<string>;
  /** '' when it is done, else why not */
  pose(name: Pose): Promise<string>;
  hold(body: Body): void;
  /** '' when it is done, else why not */
  walk(walk: Partial<Walk>): Promise<string>;
  /** as the walk controller has it. null = not known */
  showWalk(walk: Walk | null): void;
  /** how the body is now, from the joints. null = nobody says so */
  show(now: Body | null): void;
  /** pick_status: "<phase>" or "<phase>: <why>". '' = nobody says so: without a depth camera it cannot pick */
  showPick(status: string): void;
}

export default (w: Window) => {
  const tagName = 'chameleon-legs';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class LegsImpl extends w.HTMLElement implements Legs {
    ask!: Legs['ask'];
    pose!: Legs['pose'];
    hold!: Legs['hold'];
    walk!: Legs['walk'];
    private walks: Walk | null = null;
    private now: Body | null = null;
    private picks = '';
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
        <div class="field"><label for="chameleon-feet">${t('chameleon.walk.feet')}</label><select id="chameleon-feet" class="feet">${[1, 2].map((feet) => `<option value="${feet}"></option>`).join('')}</select></div>
        <div class="field"><label for="chameleon-shape">${t('chameleon.walk.shape')}</label><select id="chameleon-shape" class="shape">${SHAPES.map((name) => `<option value="${name}"></option>`).join('')}</select></div>
        <div class="field"><label for="chameleon-step">${t('chameleon.walk.step')}</label><input type="range" id="chameleon-step" class="step" min="2" max="10" step="0.5" value="5"><output class="value"></output></div>
        <div class="field"><label for="chameleon-speed">${t('chameleon.walk.speed')}</label><input type="range" id="chameleon-speed" class="speed" min="30" max="100" step="5" value="100"><output class="value"></output></div>
        ${[SHOWS, DANCES, FLOOR, POSES.slice(0, 4), POSES.slice(4)].map((row) => `<div class="btn-row">${row.map((name) => `<button type="button" class="pose" data-pose="${name}">${t(`chameleon.pose.${name}`)}</button>`).join('')}</div>`).join('')}
        ${WAYS.map(({ name, min, max, level }) => `<div class="field"><label for="chameleon-${name}">${t(`chameleon.legs.${name}`)}</label><input type="range" id="chameleon-${name}" name="${name}" min="${min}" max="${max}" step="0.1" value="${level}"><output class="value"></output></div>`).join('')}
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

    showWalk(walks: Walk | null) {
      this.walks = walks;
      const feet = this.querySelector<HTMLSelectElement>('.feet'), shape = this.querySelector<HTMLSelectElement>('.shape'), step = this.querySelector<HTMLInputElement>('.step'), speed = this.querySelector<HTMLInputElement>('.speed');
      if (!feet || !shape || !step || !speed) return;
      for (const [control, name] of [[feet, 'feet'], [shape, 'shape'], [step, 'step'], [speed, 'speed']] as const) say(control, t(`chameleon.walk.${name}_what`), 'title');
      ['feet_1', 'feet_2', ...SHAPES].forEach((name, i) => say([...feet.options, ...shape.options][i], t(`chameleon.walk.${name}`)));
      feet.disabled = shape.disabled = step.disabled = speed.disabled = !walks;
      if (walks) feet.value = String(walks.feet), shape.value = walks.shape, step.value = String(walks.step * 100), speed.value = String(Math.round(walks.speed * 100));
      this.walkText();
    }

    private walkText() {
      for (const [name, text] of [['step', (value: number) => `${value.toFixed(1)} cm`], ['speed', (value: number) => `${value} %`]] as const)
        this.querySelector<HTMLElement>(`.${name} + .value`)!.textContent = this.walks ? text(Number(this.querySelector<HTMLInputElement>(`.${name}`)!.value)) : '–';
    }

    @eventInputDelegateLight('.step, .speed')
    onSlide() { this.walkText(); }

    @eventChangeDelegateLight('.feet, .shape, .step, .speed')
    async onWalk(event: Event) {
      const { value, className } = event.target as HTMLInputElement;
      const why = await this.walk(className === 'feet' ? { feet: Number(value) as Walk['feet'] } : className === 'shape' ? { shape: value as Shape } : className === 'step' ? { step: Number(value) / 100 } : { speed: Number(value) / 100 });
      say(this.answer, why ? t('chameleon.legs.no', why) : '');
    }

    showPick(status: string) {
      this.picks = status;
      if (!this.picking) return;
      const [phase, ...why] = status.split(': '), known = PHASES.includes(phase), busy = BUSY.includes(phase);
      say(this.picking, known ? t(`chameleon.pick.${phase}`, why.join(': ')) : t('chameleon.pick.none'));
      this.button('pick').disabled = !known || busy || phase === 'holding';
      this.button('stow').disabled = phase !== 'holding';
      this.button('pick_stop').disabled = !busy;
      for (const button of this.querySelectorAll<HTMLButtonElement>('.pose')) button.disabled = busy || phase === 'holding';
    }

    @eventClickDelegateLight('.pick')
    onPick() { return this.go('pick'); }

    @eventClickDelegateLight('.stow')
    onStow() { return this.go('stow'); }

    @eventClickDelegateLight('.pick_stop')
    onPickStop() { return this.go('pick_stop'); }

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
      say(this.answer, why ? t('chameleon.legs.no', why) : '');
    }

    private button(name: Ask) { return this.querySelector<HTMLButtonElement>(`button.${name}`)!; }
    private slider(name: string) { return this.querySelector<HTMLInputElement>(`[name=${name}]`)!; }
    private reset() { for (const { name, level } of WAYS) this.slider(name).value = String(level); }

    private async go(what: Ask) {
      const why = await this.ask(what);
      if (!why) this.reset();  // both begin level
      say(this.answer, why ? t('chameleon.legs.no', why) : what === 'stand' || what === 'sit' ? t(`chameleon.legs.${what}_done`) : '');
    }
  }

  return tagName;
};
