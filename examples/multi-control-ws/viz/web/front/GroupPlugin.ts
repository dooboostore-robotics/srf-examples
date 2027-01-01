import { t } from 'srf-viz/i18n';
import { told } from './Fleet.ts';
import defineGroup, { type Group } from './Group.ts';
import { Heard, type RtsApi, type RtsHost } from './RtsPlugin.ts';

export type GroupHost = RtsHost;

/**
 * 무리 (부대) 패널: 번호 1 ~ 9 마다 로봇 이름들. viz 중앙 서버의 GroupNode (viz/nodes/group) 가 가지고 토픽 "group" 으로 알린다: 화면이 여럿이어도 같다.
 *   넣기: RTS 에서 고른 로봇을 번호에 (RTS 의 Shift+숫자와 같다). 고르기 (숫자 글쇠와 같다) · 정지는 RTS (RtsPlugin.ts 의 api) 가 한다.
 *   이름으로 둔다: 로봇이 다시 켜져 App id 가 바뀌어도 같은 무리다. 끊긴 로봇은 붉게 보이고 고르기 · 정지에서 빠진다.
 */
export class GroupPlugin implements SrfViz.PluginDefinition {
  private readonly heard: Heard;
  private groups: Record<string, string[]> = {};
  private timer = 0;  // 보이는 동안

  readonly menu: SrfViz.PluginMenu<Group> = {
    title: t('multi-control-ws.group.group_panel'), allApps: true,
    factory: ({ window }) => {
      const panel = window.document.createElement(defineGroup(window)) as Group;
      return Object.assign(panel, {
        save: (id: string) => void this.save(panel, id, this.rts()?.chosen() ?? []),
        act: (what: 'choose' | 'stop' | 'empty', id: string) => {
          const names = this.groups[id] ?? [];
          if (what === 'empty') void this.save(panel, id, []);
          else if (what === 'stop') this.rts()?.stop(names);
          else this.rts()?.choose(names, t('multi-control-ws.group.group', id));
        },
      });
    },
    connected: ({ window }, panel) => {
      this.timer = window.setInterval(() => this.refresh(panel), 500);
      this.refresh(panel);
    },
    disconnected: ({ window }) => window.clearInterval(this.timer),
  };

  constructor(private readonly host: GroupHost) { this.heard = new Heard(host); }

  private rts() { return this.host.plugin('rts')?.api as RtsApi | undefined; }

  private async refresh(panel: Group) {
    this.groups = await this.host.callService('group/status', {}, { timeoutMs: 3000, app: '' }).catch(() => null) ?? this.groups;  // viz 가 다시 붙는 중
    panel.show({
      chosen: this.rts()?.chosen() ?? [],
      groups: Object.entries(this.groups).map(([id, names]) => ({ id, robots: names.map((name) => ({ name, live: this.heard.tagsOf([name]).length > 0 })) })),
    });
  }

  private async save(panel: Group, id: string, robots: string[]) {
    const reply = await this.host.callService('group/save', { id: Number(id), robots }, { timeoutMs: 5000, app: '' }).catch((error: Error) => ({ ok: false, error: error.message }));
    if (!reply.ok) { panel.answer(reply.error ? told(reply.error) : t('multi-control-ws.group.not_saved'), true); return; }
    panel.answer(robots.length ? t('multi-control-ws.group.group_is_now', id, robots.join(', ')) : t('multi-control-ws.group.group_is_empty_now', id));
    await this.refresh(panel);
  }
}
