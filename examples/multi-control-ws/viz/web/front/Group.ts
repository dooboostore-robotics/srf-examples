// <multi-control-ws-group>: the groups of robots by number, and the robots chosen in RTS to put into one. GroupPlugin.ts does the work
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { elementOf } from 'srf-viz/util';

export interface GroupView { chosen: string[]; groups: { id: string; robots: { name: string; live: boolean }[] }[] }

export interface Group extends HTMLElement {
  save(id: string): void;
  act(what: 'choose' | 'stop' | 'empty', id: string): void;
  show(view: GroupView): void;
  answer(text: SrfViz.Said, bad?: boolean): void;
}

export default (w: Window) => {
  const tagName = 'multi-control-ws-group';
  if (w.customElements.get(tagName)) return tagName;
  const element = elementOf(w.document);

  @elementDefine(tagName, { window: w })
  class GroupImpl extends w.HTMLElement implements Group {
    save!: Group['save'];
    act!: Group['act'];
    @query('.chosen') private chosen!: HTMLElement;
    @query('.number') private number!: HTMLSelectElement;
    @query('.save') private put!: HTMLButtonElement;
    @query('.message') private message!: HTMLElement;
    @query('table') private table!: HTMLTableElement;
    private drawn = '';

    @onConnectedBody
    render() {
      return `
        <style>
          multi-control-ws-group { display: block; font-size: 12px; line-height: 1.5; }
          multi-control-ws-group table { width: 100%; border-collapse: collapse; margin: 6px 0; }
          multi-control-ws-group th, multi-control-ws-group td { text-align: left; padding: 2px 4px; border-bottom: 1px solid var(--line); vertical-align: middle; }
          multi-control-ws-group th { color: var(--muted); font-weight: 500; }
          multi-control-ws-group .muted { color: var(--muted); }
          multi-control-ws-group .bad { color: var(--danger, #e66); }
          multi-control-ws-group .controls { display: flex; gap: 6px; align-items: center; flex-wrap: wrap; margin: 4px 0; }
          multi-control-ws-group select { font: inherit; padding: 2px 4px; }
          multi-control-ws-group td button { padding: 1px 6px; margin-right: 4px; }
        </style>
        <div class="muted">${t('multi-control-ws.group.put_the_apps_chosen_in')}</div>
        <div class="chosen muted"></div>
        <div class="controls">
          <select class="number"></select>
          <button type="button" class="save">${t('multi-control-ws.group.put_the_chosen_apps_here')}</button>
        </div>
        <div class="message muted"></div>
        <table></table>
      `;
    }

    @onConnectedAfter
    numbers() {
      for (let id = 1; id <= 9; ++id) this.number.append(Object.assign(element('option', '', t('multi-control-ws.group.group', id)), { value: String(id) }));
    }

    @eventClickDelegateLight('.save')
    onSave() { this.save(this.number.value); }

    @eventClickDelegateLight('[data-act]')
    onAct(event: MouseEvent) {
      const { act, id } = (event.target as HTMLElement).closest<HTMLElement>('[data-act]')!.dataset;
      this.act(act as Parameters<Group['act']>[0], id!);
    }

    answer(text: SrfViz.Said, bad = false) {
      say(this.message, text);
      this.message.className = `message ${bad ? 'bad' : 'muted'}`;
    }

    show(view: GroupView) {
      const drawn = JSON.stringify(view);
      if (!this.table || drawn === this.drawn) return;  // 새로 그리면 누르는 사이에 단추가 바뀐다
      this.drawn = drawn;
      const { chosen, groups } = view;
      say(this.chosen, chosen.length ? t('multi-control-ws.group.chosen_in_rts', chosen.join(', ')) : t('multi-control-ws.group.nothing_is_chosen_in_rts'));
      this.put.disabled = chosen.length === 0;
      const line = (...cells: HTMLElement[]) => { const row = element('tr'); row.append(...cells); return row; };
      const none = Object.assign(element('td', 'muted', t('multi-control-ws.group.there_is_no_group')), { colSpan: 3 });
      this.table.replaceChildren(line(element('th', '', t('multi-control-ws.group.number')), element('th', '', t('multi-control-ws.fleet.robots')), element('th')), ...(groups.length ? groups.map(({ id, robots }) => {
        const names = element('td'), acts = element('td');
        names.append(...robots.flatMap(({ name, live }, at) => [at ? ', ' : '', live ? name : element('span', 'bad', t((tr) => `${name} (${tr('multi-control-ws.fleet.not_connected')})`))]));
        for (const [act, text] of [['choose', t('multi-control-ws.group.choose')], ['stop', t('multi-control-ws.fleet.stop')], ['empty', t('multi-control-ws.group.empty_it')]] as const) {
          const button = Object.assign(element('button', '', text), { type: 'button' });
          Object.assign(button.dataset, { act, id });
          acts.append(button);
        }
        return line(element('td', '', id), names, acts);
      }) : [line(none)]));
    }
  }

  return tagName;
};
