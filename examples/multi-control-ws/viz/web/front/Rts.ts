// <multi-control-ws-rts>: how to drive several robots on the 2D map, the chosen ones and what became of their goals. RtsPlugin.ts does the work
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { elementOf } from 'srf-viz/util';

export interface RtsView { chosen: SrfViz.Said; notes: { text: SrfViz.Said; bad: boolean }[]; message: SrfViz.Said; bad: boolean }

export interface Rts extends HTMLElement {
  stop(): void;
  stopAll(): void;
  showAll(): void;
  show(view: RtsView): void;
}

export default (w: Window) => {
  const tagName = 'multi-control-ws-rts';
  if (w.customElements.get(tagName)) return tagName;
  const element = elementOf(w.document);

  @elementDefine(tagName, { window: w })
  class RtsImpl extends w.HTMLElement implements Rts {
    stop!: Rts['stop'];
    stopAll!: Rts['stopAll'];
    showAll!: Rts['showAll'];
    @query('.chosen') private chosen!: HTMLElement;
    @query('.notes') private notes!: HTMLElement;
    @query('.message') private message!: HTMLElement;
    private view?: RtsView;

    @onConnectedBody
    render() {
      return `
        <style>
          multi-control-ws-rts { display: block; font-size: 12px; line-height: 1.5; }
          multi-control-ws-rts .muted { color: var(--muted); }
          multi-control-ws-rts .bad { color: var(--danger, #e66); }
          multi-control-ws-rts ul { margin: 4px 0; padding-left: 16px; }
        </style>
        <div class="muted">${t('multi-control-ws.rts.turn_on_rts_above_the')}</div>
        <div class="btn-row">
          <button type="button" class="stop">${t('multi-control-ws.rts.stop_the_chosen_s')}</button>
          <button type="button" class="stop-all">${t('multi-control-ws.rts.stop_all_esc')}</button>
          <button type="button" class="show-all">${t('multi-control-ws.rts.show_all_apps')}</button>
        </div>
        <div class="chosen muted"></div>
        <ul class="notes"></ul>
        <div class="message muted"></div>
      `;
    }

    @eventClickDelegateLight('.stop')
    onStop() { this.stop(); }

    @eventClickDelegateLight('.stop-all')
    onStopAll() { this.stopAll(); }

    @eventClickDelegateLight('.show-all')
    onShowAll() { this.showAll(); }

    show(view: RtsView) {
      this.view = view;
      if (this.chosen) this.draw();  // before that it is drawn when the body is there
    }

    @onConnectedAfter
    draw() {
      if (!this.view) return;
      const { chosen, notes, message, bad } = this.view;
      say(this.querySelector<HTMLElement>('.show-all')!, t('multi-control-ws.rts.makes_every_connected_app_a'), 'title');
      say(this.chosen, chosen);
      this.notes.replaceChildren(...notes.map(({ text, bad }) => element('li', bad ? 'bad' : '', text)));
      say(this.message, message);
      this.message.className = `message ${bad ? 'bad' : 'muted'}`;
    }
  }

  return tagName;
};
