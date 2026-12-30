// <openarm-teleop>: the tab. Whether the arms follow the phones, the two buttons, and side by side the left phone, the arms and the right phone
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { setLevel } from 'srf-viz/util';
import type { PhoneMotion } from './PhoneMotion.ts';

/** the parameters of the node that a person sets here */
export const DIALS = [
  { name: 'sensitivity', label: t('teleop.sensitivity'), min: 0.2, max: 2, step: 0.1, unit: '×' },
  { name: 'max_speed', label: t('teleop.max_speed'), min: 0.1, max: 0.9, step: 0.05, unit: ' rad/s' },
] as const;
export type Dial = (typeof DIALS)[number]['name'];

/** arms that wait for their phone (waiting), whose phone has not shown yet which way is ahead (calibrating), that would touch something (blocked), that go slowly because something is near (slow) */
export type Standing = Record<(typeof STANDING)[number], SrfViz.Said[]>;
const STANDING = ['waiting', 'calibrating', 'blocked', 'slow'] as const;

export interface Teleop extends HTMLElement {
  /** what went wrong, '' = done */
  set(dial: Dial, value: number): Promise<SrfViz.Said>;
  /** what the node has now, null = it says nothing. most: as far as it takes */
  dial(dial: Dial, value: number | null, most?: number): void;
  /** both answer what went wrong, '' = done. These, the phones and the arms are set before the element is on the page */
  start(): Promise<SrfViz.Said>;
  stop(): Promise<SrfViz.Said>;
  phones: PhoneMotion[];
  arms: HTMLElement;
  /** on: do the arms follow? null = nobody says so. why: the reason they do not. arms: those that stand, and why */
  show(on: boolean | null, why: SrfViz.Said, arms?: Standing): void;
}

export default (w: Window) => {
  const tagName = 'openarm-teleop';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class TeleopImpl extends w.HTMLElement implements Teleop {
    start!: Teleop['start'];
    stop!: Teleop['stop'];
    set!: Teleop['set'];
    phones: PhoneMotion[] = [];
    arms!: HTMLElement;
    private on: boolean | null = null;
    private busy = false;
    /** what was asked and not done. It stays until the next press or until the arms begin or cease to follow; a stop that failed until the next press only: it may be the arms of another App */
    private failed: { by: 'start' | 'stop' | 'set'; problem: SrfViz.Said } | null = null;
    private said: boolean | null = null;  // the last that the node said
    private held: Dial | null = null;  // on its way to the node: what the node says now is old

    @onConnectedBody
    render() {
      return `
        <style>
          openarm-teleop { display: flex; flex-direction: column; height: 100%; }
          openarm-teleop .bar { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 12px; padding: 12px 16px; border-bottom: 1px solid #1d2733; }
          openarm-teleop .bar > div { flex: 1; min-width: 14em; }
          openarm-teleop .state { font-size: 16px; }
          openarm-teleop .problem { color: #ffb36b; overflow-wrap: anywhere; }
          openarm-teleop .problem:empty { display: none; }
          openarm-teleop .bar button { padding: 10px 20px; font-weight: 600; }
          openarm-teleop .start:not(:disabled) { background: #1f6f4a; border-color: #54d18c; }
          openarm-teleop label { display: grid; grid-template-columns: auto auto; justify-content: space-between; gap: 2px 10px; width: 170px; }
          openarm-teleop label input { grid-column: 1 / -1; width: 100%; margin: 0; }
          openarm-teleop label output { font-variant-numeric: tabular-nums; }
          openarm-teleop .main { flex: 1; min-height: 0; display: grid; grid-template-columns: minmax(260px, 330px) 1fr minmax(260px, 330px); }
          openarm-teleop .arms { min-width: 0; min-height: 0; border: solid #1d2733; border-width: 0 1px; }
          @media (max-width: 1000px) {
            openarm-teleop { height: auto; min-height: 100%; }
            openarm-teleop .main { grid-template-columns: 1fr; }
            openarm-teleop .arms { order: -1; height: 55vh; border-width: 0 0 1px; }
          }
        </style>
        <div class="bar">
          <div><b class="state" role="status"></b><div class="problem" role="alert"></div></div>
          ${DIALS.map(({ name, label, min, max, step }) => `<label><span>${label}</span><output></output><input type="range" name="${name}" min="${min}" max="${max}" step="${step}" disabled></label>`).join('')}
          <button type="button" class="start">${t('teleop.start')}</button>
          <button type="button" class="stop danger">${t('teleop.stop')}</button>
        </div>
        <div class="main"><div class="arms"></div></div>
      `;
    }

    @onConnectedAfter
    fill() {
      const [first, ...others] = this.phones, arms = this.querySelector('.arms')!;
      arms.append(this.arms);
      arms.before(first);
      arms.after(...others);
      for (const { name } of DIALS) {
        const slider = this.slider(name);
        slider.addEventListener('input', () => this.write(name));
        slider.addEventListener('change', async () => {
          this.held = name;
          const problem = await this.set(name, Number(slider.value));
          if (this.failed?.by !== 'stop') this.fail('set', problem);
          this.held = null;
        });
      }
      this.show(null, '');
    }

    show(on: boolean | null, why: SrfViz.Said, arms?: Standing) {
      this.on = on;
      if (on !== null) {
        if (this.said !== null && this.said !== on && this.failed?.by !== 'stop') this.failed = null;
        this.said = on;
      }
      const state = this.querySelector<HTMLElement>('.state');
      if (!state) return;
      setLevel(state, t(on === null ? 'teleop.unknown' : !on ? 'teleop.off' : arms?.calibrating.length ? 'teleop.learning' : 'teleop.on'), on === null ? 'bad' : on && !arms?.calibrating.length ? 'ok' : '');
      if (this.failed) this.problem(this.failed.problem);
      else if (on) this.problem(t((tr) => STANDING.flatMap((why) => (arms?.[why] ?? []).map((arm) => tr(`teleop.${why}`, tr(arm)))).join('  ')));
      else if (why) this.problem(why);
      this.querySelector<HTMLButtonElement>('.start')!.disabled = this.busy || on !== false;  // "stop" can always be pressed
    }

    private slider(dial: Dial) { return this.querySelector<HTMLInputElement>(`[name=${dial}]`)!; }
    private write(dial: Dial) {
      const slider = this.slider(dial), { unit } = DIALS.find(({ name }) => name === dial)!;
      say(slider.parentElement!.querySelector('output')!, slider.disabled ? '-' : Number(slider.value).toFixed(2) + unit);
    }
    dial(dial: Dial, value: number | null, most?: number) {
      const slider = this.slider(dial);
      if (!slider || this.held === dial || slider.matches(':active')) return;
      slider.disabled = value === null;
      if (most) slider.max = String(most);
      if (value !== null) slider.value = String(value);
      this.write(dial);
    }

    private fail(by: 'start' | 'stop' | 'set', problem: SrfViz.Said) {
      this.failed = problem ? { by, problem } : null;
      this.problem(problem);
    }
    private problem(text: SrfViz.Said) { setLevel(this.querySelector<HTMLElement>('.problem')!, text, ''); }

    @eventClickDelegateLight('.start')
    async onStart() {
      if (this.busy || this.on !== false) return;
      this.busy = true;
      this.fail('start', '');
      this.show(this.on, '');
      const problem = await this.start();
      this.busy = false;
      if (this.failed?.by !== 'stop') this.fail('start', problem);
      this.show(this.on, '');
    }

    @eventClickDelegateLight('.stop')
    async onStop() { this.fail('stop', await this.stop()); }
  }

  return tagName;
};
