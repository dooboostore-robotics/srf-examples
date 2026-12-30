// <snake-formation-panel>: the tab on the right. Start, stop and back to the initial poses for all; a row for every robot with its number, initial pose, charging, taking the last number and coming back
import { elementDefine, eventClickDelegateLight, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t, type Said } from 'srf-viz/i18n';
import { element } from 'srf-viz/util';
import { stateOf } from './state.ts';
import { batteryColor, colorOf, type Charger, type Picking, type Reply, type Robot, type Status } from './types.ts';

export interface FormationPanel extends HTMLElement {
  /** formation/<method> of the gateway */
  call(method: string, params?: object): Promise<Reply>;
  /** calls, and shows why it was refused */
  ask(method: string, params?: object): Promise<void>;
  /** "Initial pose" or "Pick a goal" of a robot, null = it was pressed again */
  pick(what: Picking): void;
  show(status: Status): void;
  /** it was picked or given up */
  showPicking(what: Picking): void;
}
type Row = { root: HTMLElement; badge: HTMLElement; name: HTMLElement; battery: HTMLElement; state: HTMLElement; detail: HTMLElement; number: HTMLSelectElement; gap: HTMLInputElement; auto: HTMLButtonElement; place: HTMLButtonElement; pose: HTMLButtonElement; charge: HTMLButtonElement; take: HTMLButtonElement; back: HTMLButtonElement; robot: Robot };

// what the nodes say is English "text: names": only the text is translated
const told = (text: string): Said => { const at = text.indexOf(': '); return at < 0 ? t(text) : t((tr) => tr(text.slice(0, at)) + text.slice(at)); };

export default (w: Window) => {
  const tagName = 'snake-formation-panel';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class FormationPanelImpl extends w.HTMLElement implements FormationPanel {
    call!: FormationPanel['call'];
    pick!: FormationPanel['pick'];
    private rows = new Map<string, Row>();
    private picking: Picking = null;
    @query('.start') private startButton!: HTMLButtonElement;
    @query('.why') private why!: HTMLElement;
    @query('.message') private message!: HTMLElement;
    @query('.robots') private robots!: HTMLElement;
    @query('.chargers') private chargers!: HTMLElement;

    @onConnectedBody
    render() {
      return `
        <style>
          snake-formation-panel { display: block; font-size: 13px; }
          snake-formation-panel button { min-height: 34px; }
          snake-formation-panel button:disabled { opacity: .4; cursor: default; }
          snake-formation-panel .mission { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 6px; }
          snake-formation-panel .tools .on { border-color: var(--accent); color: var(--accent); }
          snake-formation-panel .stop { border-color: var(--bad); color: var(--bad); }
          snake-formation-panel .why { margin: 8px 0 0; color: var(--warn); }
          snake-formation-panel .why.ok { color: var(--accent); }
          snake-formation-panel .message { margin: 4px 0 0; color: var(--bad); overflow-wrap: anywhere; }
          snake-formation-panel .title { margin: 14px 0 6px; color: var(--muted); font-size: 12px; }
          snake-formation-panel .robot { border: 1px solid var(--line); border-radius: 8px; padding: 8px; margin-bottom: 6px; }
          snake-formation-panel .head { display: flex; align-items: center; gap: 8px; }
          snake-formation-panel .badge { width: 28px; height: 28px; border-radius: 50%; display: grid; place-items: center; color: #0c0f14; font-weight: 800; flex: none; }
          snake-formation-panel .who { flex: 1; min-width: 0; }
          snake-formation-panel .who b { display: block; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
          snake-formation-panel .battery { flex: none; font-weight: 600; font-variant-numeric: tabular-nums; }
          snake-formation-panel .state, snake-formation-panel .detail { color: var(--muted); font-size: 12px; }
          snake-formation-panel .detail { color: var(--warn); overflow-wrap: anywhere; }
          snake-formation-panel .detail:empty, snake-formation-panel .message:empty { display: none; }
          snake-formation-panel select { font: inherit; min-height: 34px; padding: 2px 6px; }
          snake-formation-panel .gap { display: flex; align-items: center; gap: 6px; margin-top: 8px; color: var(--muted); }
          snake-formation-panel .gap input { width: 72px; min-height: 34px; margin-left: auto; font: inherit; text-align: right; }
          snake-formation-panel .tools { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; margin-top: 8px; }
          snake-formation-panel .charger { display: flex; justify-content: space-between; padding: 5px 2px; border-bottom: 1px solid var(--line); }
        </style>
        <div class="mission">
          <button type="button" class="start primary">${t('multi-snake-formation-driving.panel.start')}</button>
          <button type="button" class="stop">${t('multi-snake-formation-driving.panel.stop')}</button>
          <button type="button" class="home">${t('multi-snake-formation-driving.panel.home')}</button>
        </div>
        <div class="why"></div>
        <div class="message"></div>
        <div class="title">${t('multi-snake-formation-driving.panel.robots')}</div>
        <div class="robots"></div>
        <div class="title">${t('multi-snake-formation-driving.panel.chargers')}</div>
        <div class="chargers"></div>
      `;
    }

    @eventClickDelegateLight('.start') onStart() { this.ask('start'); }
    @eventClickDelegateLight('.stop') onStop() { this.ask('stop'); }
    @eventClickDelegateLight('.home') onHome() { this.ask('home'); }

    async ask(method: string, params: object = {}) {
      const reply = await this.call(method, params).catch((error: Error) => ({ ok: false, error: error.message }));
      say(this.message, reply.ok ? '' : told(reply.error));
    }

    show(status: Status) {
      this.startButton.disabled = status.running || status.blocked !== '';
      this.why.classList.toggle('ok', status.running || !status.blocked);
      say(this.why, status.running ? (status.note ? told(status.note) : t('multi-snake-formation-driving.panel.running')) : status.blocked ? told(status.blocked) : t('multi-snake-formation-driving.panel.ready'));
      for (const [app, { root }] of this.rows) if (!status.robots.some((robot) => robot.app === app)) { root.remove(); this.rows.delete(app); }
      for (const robot of status.robots) this.showRobot(this.rows.get(robot.app) ?? this.addRow(robot), robot, status);
      this.showChargers(status.chargers);
    }

    showPicking(what: Picking) {
      this.picking = what;
      for (const { robot, pose, place } of this.rows.values()) { pose.classList.toggle('primary', this.isPicking(robot, 'pose')); place.classList.toggle('primary', this.isPicking(robot, 'place')); }
    }

    private isPicking({ app }: Robot, what: 'pose' | 'place') { return this.picking?.robot.app === app && this.picking.what === what; }

    private togglePick(robot: Robot, what: 'pose' | 'place') { this.pick(this.isPicking(robot, what) ? null : { robot, what }); }

    private addRow(robot: Robot): Row {
      const button = (text: Said, press: (row: Row) => void) => { const made = element('button', '', text); made.type = 'button'; made.addEventListener('click', () => press(row)); return made; };
      const row: Row = {
        root: element('div', 'robot'), badge: element('span', 'badge'), name: element('b'), battery: element('span', 'battery'), state: element('span', 'state'), detail: element('div', 'detail'), number: element('select'), gap: element('input'),
        pose: button(t('multi-snake-formation-driving.panel.initial_pose'), ({ robot }) => this.togglePick(robot, 'pose')),
        auto: button(t('multi-snake-formation-driving.panel.automatic'), ({ robot }) => { if (this.isPicking(robot, 'place')) this.pick(null); this.ask('go_by_itself', { app: robot.app }); }),
        place: button(t('multi-snake-formation-driving.panel.place'), ({ robot }) => this.togglePick(robot, 'place')),
        charge: button(t('multi-snake-formation-driving.panel.charge'), ({ robot }) => this.ask('charge', { app: robot.app })),
        take: button(t('multi-snake-formation-driving.panel.take_number'), ({ robot }) => this.ask('take_number', { app: robot.app })),
        back: button(t('multi-snake-formation-driving.panel.come_back'), ({ robot }) => this.ask('come_back', { app: robot.app })),
        robot,
      };
      say(row.number, t('multi-snake-formation-driving.panel.number'), 'title');
      say(row.battery, t('opencr-srf.common.battery'), 'title');
      say(row.auto, t('multi-snake-formation-driving.panel.automatic_hint'), 'title');
      say(row.place, t('multi-snake-formation-driving.panel.place_hint'), 'title');
      row.number.addEventListener('change', () => { this.ask('number', { app: row.robot.app, number: Number(row.number.value) }); row.number.blur(); });  // from now on it shows what the control room says
      Object.assign(row.gap, { type: 'number', min: '20', max: '200', step: '5' });
      row.gap.addEventListener('change', () => { if (row.gap.reportValidity() && row.gap.value) this.ask('gap', { app: row.robot.app, gap: Number(row.gap.value) / 100 }); });
      const gap = element('label', 'gap', t('multi-snake-formation-driving.panel.gap'));
      gap.append(row.gap, 'cm');
      const head = element('div', 'head'), who = element('div', 'who'), tools = element('div', 'tools');
      who.append(row.name, row.state);
      head.append(row.badge, who, row.battery, row.number);
      tools.append(row.auto, row.place, row.pose, row.charge, row.take, row.back);
      row.root.append(head, row.detail, gap, tools);
      this.rows.set(robot.app, row);
      this.robots.append(row.root);
      return row;
    }

    private showRobot(row: Row, robot: Robot, status: Status) {
      const { running, robots } = status;
      row.robot = robot;
      const number = robot.number ?? 0, away = robot.state === 'charging' || robot.state === 'charged';
      row.badge.textContent = number ? String(number) : '–';
      row.badge.style.background = colorOf(number);
      row.name.textContent = robot.name;
      const battery = status.batteries[robot.app];
      row.battery.textContent = battery === undefined ? '' : `🔋 ${battery}%`;
      row.battery.style.color = battery === undefined ? '' : batteryColor(battery);
      say(row.state, t(...stateOf(robot, status)));
      say(row.detail, status.map_errors[robot.app] ?? told(robot.state === 'waiting' ? '' : robot.detail ?? ''));
      if (row.number.options.length !== robots.length + 1) row.number.replaceChildren(new Option('–', '0'), ...robots.map((_, i) => new Option(String(i + 1), String(i + 1))));
      if (w.document.activeElement !== row.number) row.number.value = String(number);
      if (w.document.activeElement !== row.gap) row.gap.value = robot.gap === undefined ? '' : String(Math.round(robot.gap * 100));
      row.gap.disabled = robot.gap === undefined;
      row.number.disabled = away || (running && !number);
      for (const option of row.number.options) option.disabled = running && option.value !== '0' && Number(option.value) !== number;  // a robot can leave the line while it drives
      row.pose.disabled = running && robot.state !== 'waiting' && robot.state !== 'charged';
      for (const [button, on] of [[row.auto, robot.automatic], [row.place, !robot.automatic]] as const) { button.classList.toggle('on', on); button.setAttribute('aria-pressed', String(on)); }
      row.place.disabled = !robot.pose || !robot.home;
      row.charge.disabled = away || !robot.pose;
      row.take.disabled = !robot.pose || number > 0 || robot.state === 'charging' || robot.state === 'homing';
      row.back.disabled = !running || !number || robot.state !== 'waiting';
    }

    private showChargers(chargers: Charger[]) {
      this.chargers.replaceChildren(...chargers.map(({ name, robot }) => {
        const row = element('div', 'charger');
        row.append(element('span', '', `⚡ ${name}`), element('span', robot ? '' : 'muted', robot || t('multi-snake-formation-driving.panel.free')));
        return row;
      }));
    }
  }

  return tagName;
};
