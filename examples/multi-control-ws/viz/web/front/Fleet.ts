// <multi-control-ws-fleet>: the robots, the plan and the run, as FleetPlugin.ts hands them over. Plan, start, home and stop go out through call
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t, tr } from 'srf-viz/i18n';
import { elementOf } from 'srf-viz/util';

export interface Plan { policy: string; handoff: number; owner: string; predicted_last: number; jobs?: { order: string; robot: string; goal: string; release: number; predicted: number }[] }
interface Traffic { at?: string; heading?: string; order?: string; goal?: string; waiting?: string; mutexes?: string[] }
interface Robot { key: string; name: string; state: string; detail?: string; traffic?: Traffic | null }  // null: 아직 안 붙었다
interface Run { plan: Plan; sent?: Record<string, number>; arrived?: Record<string, number>; waiting?: Record<string, string>; handed?: Record<string, string>; finished: boolean; elapsed: number; folder: string }
export interface Status { error?: string; robots?: Robot[]; run?: Run }
export interface Reply extends Partial<Plan> { ok?: boolean; error?: string }

export interface Fleet extends HTMLElement {
  /** fleet/<method> of the gateway */
  call(method: string, params?: object): Promise<Reply | null>;
  show(status: Status | null): void;
}

const STATE: Record<string, SrfViz.Said> = { waiting: t('multi-control-ws.fleet.not_connected'), map: t('multi-control-ws.fleet.sending_the_map'), ready: t('multi-control-ws.fleet.ready'), error: t('multi-control-ws.fleet.error') };
// 노드가 주는 까닭은 영어 "글: 값" 이다: 글만 번역한다
const told = (text: string) => { const at = text.indexOf(': '); return at < 0 ? t(text) : t((tr) => tr(text.slice(0, at)) + text.slice(at)); };
const after = (seconds: number | undefined) => (seconds === undefined ? '-' : `+${Number(seconds).toFixed(1)}`);
// 미션에 있다가 끊겼다: 그 자리를 아직 막아 두고 있다. 한 번도 안 붙은 로봇은 자리가 없다
const lost = ({ state, traffic }: Robot) => state === 'waiting' && !!traffic?.at;

export default (w: Window) => {
  const tagName = 'multi-control-ws-fleet';
  if (w.customElements.get(tagName)) return tagName;
  const element = elementOf(w.document);

  @elementDefine(tagName, { window: w })
  class FleetImpl extends w.HTMLElement implements Fleet {
    call!: Fleet['call'];
    @query('.policy') private policy!: HTMLSelectElement;
    @query('.handoff') private handoff!: HTMLInputElement;
    @query('.message') private message!: HTMLElement;
    @query('.robots') private robots!: HTMLTableElement;
    @query('.plan-title') private planTitle!: HTMLElement;
    @query('.jobs') private jobs!: HTMLTableElement;
    @query('.run') private run!: HTMLElement;
    private drawn = '';

    @onConnectedBody
    render() {
      return `
        <style>
          multi-control-ws-fleet { display: block; overflow-wrap: anywhere; }  /* the folder of the record must not push the stop button out */
          multi-control-ws-fleet table { width: 100%; border-collapse: collapse; font-size: 12px; margin: 6px 0; }
          multi-control-ws-fleet th, multi-control-ws-fleet td { text-align: left; padding: 2px 4px; border-bottom: 1px solid var(--line); vertical-align: top; }
          multi-control-ws-fleet th { color: var(--muted); font-weight: 500; }
          multi-control-ws-fleet .ok { color: var(--ok, #4c9); }
          multi-control-ws-fleet .bad { color: var(--danger, #e66); }
          multi-control-ws-fleet .wait { color: var(--warn, #db4); }
          multi-control-ws-fleet tr.lost { outline: 2px solid var(--danger, #e66); outline-offset: -2px; }
          multi-control-ws-fleet .muted { color: var(--muted); font-size: 12px; }
          multi-control-ws-fleet .controls { display: flex; gap: 6px; align-items: center; flex-wrap: wrap; margin: 4px 0; }
          multi-control-ws-fleet select, multi-control-ws-fleet input { font: inherit; padding: 2px 4px; }
          multi-control-ws-fleet input { width: 56px; }
        </style>
        <div class="controls">
          <select class="policy"><option value="reassign"></option><option value="keep"></option></select>
          <span class="muted">${t('multi-control-ws.fleet.handover_s')}</span>
          <input class="handoff" type="number" min="0" max="60" value="3">
        </div>
        <div class="btn-row">
          <button type="button" class="show-plan">${t('multi-control-ws.fleet.show_the_plan')}</button>
          <button type="button" class="start">${t('multi-control-ws.fleet.start_the_mission')}</button>
          <button type="button" class="home">${t('multi-control-ws.fleet.go_home')}</button>
          <button type="button" class="stop">${t('multi-control-ws.fleet.stop')}</button>
        </div>
        <div class="message muted"></div>
        <div class="muted">${t('multi-control-ws.fleet.robots')}</div>
        <table class="robots"></table>
        <div class="plan-title muted"></div>
        <table class="jobs"></table>
        <div class="run"></div>
      `;
    }

    @onConnectedAfter
    policies() {
      const [reassign, keep] = this.policy.options;
      say(reassign, t('multi-control-ws.fleet.reassign'));
      say(keep, t('multi-control-ws.fleet.keep_the_robot'));
    }

    private params() { return { policy: this.policy.value, handoff: Number(this.handoff.value) || 0 }; }
    private answer(text: SrfViz.Said, bad = false) {
      say(this.message, text);
      this.message.className = `message ${bad ? 'bad' : 'muted'}`;
    }

    @eventClickDelegateLight('.show-plan')
    async onPlan() {
      const plan = await this.call('plan', this.params());
      if (plan?.error) { this.answer(told(plan.error), true); return; }
      this.showPlan(plan as Plan);
      this.answer(t('multi-control-ws.fleet.plan_handover_s_j17', plan!.policy, plan!.handoff, plan!.owner));
    }

    @eventClickDelegateLight('.start')
    async onStart() {
      const reply = await this.call('run', this.params());
      this.answer(reply?.ok ? t('multi-control-ws.fleet.mission_started') : reply?.error ? told(reply.error) : t('multi-control-ws.fleet.not_started'), !reply?.ok);
    }

    // 붙은 로봇마다 자기 출발점으로 (미션 중에는 먼저 정지)
    @eventClickDelegateLight('.home')
    async onHome() {
      const reply = await this.call('home');
      this.answer(reply?.ok ? t('multi-control-ws.fleet.all_robots_are_on_the') : reply?.error ? told(reply.error) : t('multi-control-ws.common.not_sent_home'), !reply?.ok);
    }

    @eventClickDelegateLight('.stop')
    async onStop() {
      const reply = await this.call('stop');
      this.answer(reply?.ok ? t('multi-control-ws.fleet.stopped_the_orders_left_are') : reply?.error ? told(reply.error) : t('multi-control-ws.fleet.not_stopped'), !reply?.ok);
    }

    // 사람이 경기장에서 들어냈을 때만. 아직 서 있으면 다른 로봇이 그리로 간다
    @eventClickDelegateLight('.clear')
    async onClear(event: MouseEvent) {
      const robot = (event.target as HTMLElement).closest<HTMLElement>('.clear')!.dataset.robot!;
      if (!w.confirm(tr('multi-control-ws.fleet.is_it_out_of_the', robot))) return;
      const reply = await this.call('clear', { robot });
      this.answer(reply?.ok ? t('multi-control-ws.fleet.its_place_is_free', robot) : told(reply?.error ?? ''), !reply?.ok);
    }

    show(status: Status | null) {
      if (status?.error) { this.answer(told(status.error), true); return; }
      this.showRobots(status?.robots ?? []);
      const run = status?.run;
      if (!run) return;
      this.showPlan(run.plan, run);
      const times = Object.values(run.arrived ?? {}), all = (run.plan.jobs ?? []).length;
      say(this.run, !run.finished ? t('multi-control-ws.fleet.running_s_arrived', Number(run.elapsed).toFixed(1), times.length, all)
        : times.length === all ? t('multi-control-ws.fleet.done_last_arrival_s_spread', Math.max(...times).toFixed(1), (Math.max(...times) - Math.min(...times)).toFixed(1), run.folder)
          : t('multi-control-ws.fleet.stopped'));
    }

    private fill(table: HTMLTableElement, names: SrfViz.Said[], rows: [text: SrfViz.Said, className?: string, title?: SrfViz.Said][][]) {
      const line = (cells: HTMLElement[]) => { const tr = element('tr'); tr.append(...cells); return tr; };
      table.replaceChildren(line(names.map((name) => element('th', '', name))), ...rows.map((cells) => line(cells.map(([text, className, title]) => {
        const td = element('td', className, text);
        return title === undefined ? td : say(td, title, 'title');
      }))));
    }

    private showRobots(robots: Robot[]) {
      const drawn = JSON.stringify(robots);
      if (drawn === this.drawn) return;  // 0.5 초마다 새로 그리면 누르는 사이에 단추가 바뀐다
      this.fill(this.robots, [t('multi-control-ws.fleet.robot'), t('multi-control-ws.fleet.state'), t('multi-control-ws.fleet.vertex_next'), t('multi-control-ws.fleet.order'), t('multi-control-ws.fleet.traffic')],
        robots.map(({ key, name, state, detail, traffic }) => {
          const { at, heading, order, goal, waiting, mutexes } = traffic ?? {};
          return [
            [`${key} ${name}`],
            [STATE[state] ?? state, state === 'ready' ? 'ok' : state === 'error' ? 'bad' : 'wait', told(detail ?? '')],
            [at ? `${at}${heading ? ` → ${heading}` : ''}` : '-'],
            [order ? `${order} → ${goal}` : '-'],
            [waiting ? told(waiting) : mutexes?.length ? t('multi-control-ws.fleet.shared', mutexes.join(' ')) : '', waiting ? 'wait' : 'muted'],
          ];
        }));
      robots.forEach((robot, at) => {
        if (!lost(robot)) return;
        const row = this.robots.rows[at + 1], clear = element('button', 'clear', t('multi-control-ws.fleet.taken_away_free_its_place'));
        row.className = 'lost';
        clear.type = 'button', clear.dataset.robot = robot.name;
        row.cells[4].append(clear);
      });
      this.drawn = drawn;  // 맨 끝: 그리다 실패하면 다음에 다시
    }

    private showPlan(plan: Plan, run?: Run) {
      say(this.planTitle, t('multi-control-ws.fleet.plan_handover_s_j17_last', plan.policy, plan.handoff, plan.owner, Number(plan.predicted_last).toFixed(1)));
      this.fill(this.jobs, [t('multi-control-ws.fleet.order'), t('multi-control-ws.fleet.robot'), t('multi-control-ws.fleet.destination'), t('multi-control-ws.fleet.sent_plan_real'), t('multi-control-ws.fleet.arrived_expected_real')],
        (plan.jobs ?? []).map(({ order, robot, goal, release, predicted }) => {
          const arrived = run?.arrived?.[order], waiting = run?.waiting?.[order], from = run?.handed?.[order];
          return [[order], waiting ? [t((tr) => `${robot}: ${tr(waiting)}`), 'bad'] : from ? [`${robot} ← ${from}`, 'wait'] : [robot], [goal], [`+${release} · ${after(run?.sent?.[order])}`], [`+${Number(predicted).toFixed(1)} · ${after(arrived)}`, arrived === undefined ? '' : 'ok']];
        }));
    }
  }

  return tagName;
};
