// <chameleon-joints>: what hangs on each OpenCR: how much the board gives to its motors, and where each joint of its two legs is and the current of its motor (diagnostics and joint_states)
import { elementDefine, onConnectedBody } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';

/** the boards as they are called in diagnostics, and the legs on each */
export const BOARDS = { left: ['FL', 'RL'], right: ['FR', 'RR'] } as const;
export type Board = keyof typeof BOARDS;
const JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint'] as const;
const STALL = 2.3;      // A: an XM430-W350 that is blocked, at 12 V. It cannot give more
const HIGH = 0.5 * STALL, TOO_HIGH = 0.75 * STALL;  // yellow, red
const DRAW_MS = 200;    // slow enough to read
const SILENT_MS = 1000;

/** positions: rad, of the gripper m. efforts: A */
export type State = { names: readonly string[]; positions: readonly number[]; efforts: readonly number[] };
export interface Joints extends HTMLElement {
  /** joint_states as it came. null = nobody says so */
  show(state: State | null): void;
  /** A, the most the board gave since the last time, and the most it can. null = nobody says so */
  showBoard(board: Board, supply: { current: number; limit: number } | null): void;
}

export default (w: Window) => {
  const tagName = 'chameleon-joints';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class JointsImpl extends w.HTMLElement implements Joints {
    private most = new Map<string, number>();  // the highest current since it was drawn: a short peak is seen too
    private drawn = 0;
    private silent = 0;

    @onConnectedBody
    render() {
      return `
        <style>
          chameleon-joints section { margin-top: 10px; padding: 8px 10px; border: 1px solid var(--line); border-radius: 6px; }
          chameleon-joints .board { display: flex; justify-content: space-between; margin-bottom: 4px; font-variant-numeric: tabular-nums; }
          chameleon-joints .supply { margin-bottom: 8px; }
          chameleon-joints table { width: 100%; table-layout: fixed; border-collapse: collapse; font-variant-numeric: tabular-nums; }
          chameleon-joints th { color: var(--muted); font-weight: normal; text-align: left; }
          chameleon-joints thead th, chameleon-joints td { text-align: right; white-space: nowrap; }
          chameleon-joints td { padding: 3px 0 3px 8px; }
          chameleon-joints td span { display: block; }
          chameleon-joints .amperes { color: var(--muted); }
          chameleon-joints meter { display: block; width: 100%; height: 8px; }
        </style>
        ${(Object.keys(BOARDS) as Board[]).map((board) => `<section data-board="${board}">
        <div class="board"><strong>${t(`chameleon.joints.${board}`)}</strong><span class="total">–</span></div>
        <meter class="supply" min="0" value="0" aria-hidden="true"></meter>
        <table>
          <thead><tr><th scope="col"></th>${BOARDS[board].map((leg) => `<th scope="col">${t(`chameleon.joints.${leg}`)}</th>`).join('')}</tr></thead>
          <tbody>${JOINTS.map((joint) => `<tr><th scope="row">${t(`chameleon.joints.${joint}`)}</th>${BOARDS[board].map((leg) =>
            `<td data-joint="${leg}_${joint}"><span class="place">–</span><span class="amperes">–</span><meter min="0" max="${STALL}" low="${HIGH}" high="${TOO_HIGH}" optimum="0" value="0" aria-hidden="true"></meter></td>`).join('')}</tr>`).join('')}</tbody>
        </table></section>`).join('')}
        <p class="muted">${t('chameleon.joints.hint')}</p>
      `;
    }

    show(state: State | null) {
      w.clearTimeout(this.silent);
      if (state) this.silent = w.setTimeout(() => this.show(null), SILENT_MS);
      state?.names.forEach((name, i) => this.most.set(name, Math.max(this.most.get(name) ?? 0, Math.abs(state.efforts[i]))));
      if (state && Date.now() - this.drawn < DRAW_MS) return;
      this.drawn = Date.now();
      for (const cell of this.querySelectorAll<HTMLElement>('[data-joint]')) {
        const name = cell.dataset.joint!, at = state ? state.names.indexOf(name) : -1, place = state?.positions[at] ?? NaN, amperes = at < 0 ? NaN : this.most.get(name)!;  // NaN: this motor does not answer
        cell.querySelector('.place')!.textContent = !Number.isFinite(place) ? '–' : name.includes('gripper') ? `${(place * 1000).toFixed(1)} mm` : `${(place * 180 / Math.PI).toFixed(1)}°`;
        cell.querySelector('.amperes')!.textContent = Number.isFinite(amperes) ? `${amperes.toFixed(2)} A` : '–';
        cell.querySelector('meter')!.value = Number.isFinite(amperes) ? amperes : 0;
      }
      this.most.clear();
    }

    showBoard(board: Board, supply: { current: number; limit: number } | null) {
      const section = this.querySelector(`[data-board=${board}]`);
      if (!section) return;
      const known = supply !== null && Number.isFinite(supply.current), meter = section.querySelector<HTMLMeterElement>('.supply')!;
      say(section.querySelector<HTMLElement>('.total')!, known ? t('chameleon.joints.total', supply.current.toFixed(1), supply.limit.toFixed(1)) : '–');
      if (known) meter.max = supply.limit, meter.low = 0.6 * supply.limit, meter.high = 0.85 * supply.limit, meter.optimum = 0;
      meter.value = known ? supply.current : 0;
    }
  }

  return tagName;
};
