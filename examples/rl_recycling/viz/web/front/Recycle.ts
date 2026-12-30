// <rl-recycling-recycle>: start · stop · stop and drive back, the mission policy, and what the mission says (mission_manager, engine/nodes/mission/mission_manager_node.hpp)
//   브라우저는 srf action 을 직접 못 부르므로 viz-web RPC (recycle/start|stop) 를 거친다
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { setLevel } from 'srf-viz/util';
import { field } from './field.ts';

/** recycle/status. waiting: 상자 같은 것이 앞을 막아 비키기를 기다린다 (치우지 않는다) */
interface Status { state: string; command?: string; phase?: string; target?: string; detail?: string; waiting?: boolean; waiting_reason?: string }
export type RecycleHost = {
  onTopic(name: 'recycle/status', callback: (message: SrfViz.Messages[2], origin: string) => void, options?: SrfViz.TopicOptions): () => void;
  rpc(method: 'recycle/start', params: { text: string }): Promise<{ accepted: boolean; error?: string }>;
  rpc(method: 'recycle/stop', params: object): Promise<{ success: boolean; message?: string }>;
  rpc(method: 'recycle/policies', params: object): Promise<{ policies?: { name: string }[]; default: string }>;
  setTarget(origin: string, on: boolean): void;
} & SrfViz.Host;

export interface Recycle extends HTMLElement { host: RecycleHost }

const STATE: Record<string, [SrfViz.Said, string]> = {
  idle: [t('rl_recycling.common.idle'), ''], running: [t('rl_recycling.recycle.running'), 'warn'], done: [t('rl_recycling.common.done'), 'ok'],
  failed: [t('rl_recycling.common.failed'), 'bad'], stopped: [t('rl_recycling.common.stopped'), 'warn'],
};

export default (w: Window) => {
  const tagName = 'rl-recycling-recycle';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class RecycleImpl extends w.HTMLElement implements Recycle {
    host!: RecycleHost;
    @query('.go') private go!: HTMLButtonElement;
    @query('.stop') private stop!: HTMLButtonElement;
    @query('.back') private back!: HTMLButtonElement;
    @query('.policy') private policy!: HTMLSelectElement;
    @query('.reply') private reply!: HTMLElement;
    @query('.state') private state!: HTMLElement;
    @query('.blocked') private blocked!: HTMLElement;
    @query('.details') private details!: HTMLElement;
    private loaded = false;
    private last: Status | null = null;
    private heard = 0;

    @onConnectedBody
    render() {
      return `
        <style>
          rl-recycling-recycle { display: contents; }
          rl-recycling-recycle .btn-row > button { white-space: nowrap; flex: 1 0 auto; }
        </style>
        <div class="btn-row">
          <button type="button" class="go primary">${t('rl_recycling.recycle.recycling')}</button>
          <button type="button" class="stop danger">${t('rl_recycling.common.stop')}</button>
          <button type="button" class="back">${t('rl_recycling.recycle.stop_and_go_back_to')}</button>
        </div>
        ${field('', t('rl_recycling.recycle.mission_policy'), '<select class="policy"></select>')}
        ${field('reply', t('rl_recycling.recycle.reply'))}
        ${field('state', t('rl_recycling.recycle.status'))}
        ${field('blocked', t('rl_recycling.common.blocked'))}
        ${field('details', t('rl_recycling.recycle.details'))}
      `;
    }

    @onConnectedAfter
    start() {
      const { host } = this;
      say(this.go, t('rl_recycling.recycle.nearest_first_drive_up_check'), 'title');
      say(this.stop, t('rl_recycling.recycle.stops_the_mission_the_robot'), 'title');
      say(this.back, t('rl_recycling.recycle.stops_the_mission_and_drives'), 'title');
      say(this.policy, t('rl_recycling.recycle.the_mission_settings_file_for'), 'title');
      setInterval(() => { if (!this.loaded) this.loadPolicies(); }, 3000);
      this.loadPolicies();
      // 붙은 앱이 둘이라 (로봇 · object-detector) 먼저 온 쪽이 대상이 된다. 아무도 고르지 않았으면 미션을 가진 앱을 고른다
      host.onTopic('recycle/status', (_message, origin) => {
        if (!origin || host.router.getSearchParams().getAll('targets').length) return;
        host.setReference(origin);
        for (const other of host.targets()) if (other !== origin) host.setTarget(other, false);
      }, { allOrigins: true });
      host.onTopic('recycle/status', ({ data }) => {
        try { this.last = JSON.parse(data); } catch { return; }
        this.heard = performance.now();
        this.show();
      });
      // 상태는 바뀔 때만 온다 → 살아 있는지는 그 로봇이 1 초마다 내는 diagnostics 로 안다
      host.onTopic('diagnostics', () => { this.heard = performance.now(); });
      window.addEventListener('app-reference', () => {
        this.last = null;
        for (const node of [this.state, this.blocked, this.details]) setLevel(node, '-');
      });
      setInterval(() => this.show(), 1000);
    }

    // configs/policy/mission/*.yaml: 로봇이 recycle/policies 로 알려 준다
    private async loadPolicies() {
      const reply = await this.host.rpc('recycle/policies', {}).catch(() => null);  // 로봇이 아직 안 붙었다 — 다음에 다시
      if (!Array.isArray(reply?.policies)) return;
      this.policy.replaceChildren(...reply.policies.map(({ name }) => say(new Option('', name), t((tr) => `${name}${name === reply.default ? ` · ${tr('rl_recycling.recycle.default')}` : ''}`))));
      this.policy.value = reply.default;
      this.loaded = true;
    }

    @eventClickDelegateLight('.go')
    onGo() { this.send('분리수거해'); }

    @eventClickDelegateLight('.back')
    onBack() { this.send('중지하고 처음위치로'); }

    @eventClickDelegateLight('.stop')
    async onStop() {
      try {
        const { success, message } = await this.host.rpc('recycle/stop', {});
        setLevel(this.reply, success ? t('rl_recycling.recycle.asked_it_to_stop') : t('rl_recycling.common.stop_2', message), success ? 'warn' : 'bad');
      } catch (error) {
        setLevel(this.reply, t('rl_recycling.recycle.rpc_failed', (error as Error).message), 'bad');
      }
    }

    // 명령 문장에 " policy=이름" 을 붙인다
    private async send(command: string) {
      const text = `${command}${this.policy.value ? ` policy=${this.policy.value}` : ''}`;
      setLevel(this.reply, t('rl_recycling.common.sending', text), 'warn');
      try {
        const { accepted, error } = await this.host.rpc('recycle/start', { text });
        setLevel(this.reply, accepted ? t('rl_recycling.recycle.accepted', text) : t('rl_recycling.common.refused', error || t('rl_recycling.common.unknown')), accepted ? 'ok' : 'bad');
      } catch (error) {
        setLevel(this.reply, t('rl_recycling.recycle.rpc_failed', (error as Error).message), 'bad');
      }
    }

    private show() {
      const { last } = this;
      if (!last) return;
      const silent = performance.now() - this.heard;
      if (silent > 5000) {
        setLevel(this.state, t('rl_recycling.common.lost_no_news_for_s', Math.round(silent / 1000)), 'bad');
        setLevel(this.blocked, '-');
        setLevel(this.details, '-');
        return;
      }
      const [text, level] = STATE[last.state] ?? [last.state, ''];
      const phase = last.phase ? ` · [${last.phase}${last.target ? ` ${last.target}` : ''}]` : '';  // 탐색 · 대상 이동 · lockon · 줍기 · bin 이동 · place · 귀환
      setLevel(this.state, t((tr) => `${tr(text)}${last.command ? ` · ${last.command}` : ''}${phase}`), level);
      if (typeof last.waiting !== 'boolean') setLevel(this.blocked, '-');
      else setLevel(this.blocked, last.waiting ? t((tr) => `${tr('rl_recycling.recycle.waiting')}${last.waiting_reason ? ` · ${last.waiting_reason}` : ''}`) : t('rl_recycling.common.none'), last.waiting ? 'warn' : 'ok');
      setLevel(this.details, last.detail || '-');
    }
  }

  return tagName;
};
