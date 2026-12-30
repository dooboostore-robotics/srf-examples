// <snake-formation-layers>: what to draw over the map, at its lower left as in the 2D map. A row for every robot, a column for every layer, and a row for all of them
import { elementDefine, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t, type Said } from 'srf-viz/i18n';

export interface FormationLayers extends HTMLElement {
  /** the columns: the key of a layer and its title */
  layers: Record<string, Said>;
  /** what is switched on: "<robot>.<layer>" */
  on: Set<string>;
  changed(): void;
  /** colors: of the scans, one for each robot */
  show(robots: string[], colors: string[]): void;
}

export default (w: Window) => {
  const tagName = 'snake-formation-layers';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class FormationLayersImpl extends w.HTMLElement implements FormationLayers {
    layers!: FormationLayers['layers'];
    on!: FormationLayers['on'];
    changed!: FormationLayers['changed'];
    @query('table') private table!: HTMLTableElement;
    private robots: string[] = [];
    private colors: string[] = [];

    @onConnectedBody
    render() {
      return `
        <style>
          snake-formation-layers { position: absolute; left: 8px; bottom: 8px; z-index: 4; padding: 6px 8px; max-width: calc(100% - 32px); max-height: 45%; overflow: auto; border-radius: 6px; background: rgba(8, 11, 16, .82); border: 1px solid var(--line); font-size: 12px; }
          snake-formation-layers:has(tbody:empty) { display: none; }
          snake-formation-layers td:first-child { text-align: left; }
        </style>
        <table class="view-app-table"><thead></thead><tbody></tbody></table>
      `;
    }

    @onConnectedAfter
    start() {
      this.table.addEventListener('change', ({ target }) => {
        const { robot, layer } = (target as HTMLInputElement).dataset, on = (target as HTMLInputElement).checked;
        for (const name of robot ? [robot] : this.robots) this.on[on ? 'add' : 'delete'](`${name}.${layer}`);
        this.draw();
        this.changed();
      });
    }

    show(robots: string[], colors: string[]) {
      if (robots.join('\n') === this.robots.join('\n') && colors.join() === this.colors.join()) return;
      this.robots = robots;
      this.colors = colors;
      this.draw();
    }

    private draw() {
      const keys = Object.keys(this.layers), head = this.table.tHead!, body = this.table.tBodies[0];
      const title = (text: Said) => { const cell = w.document.createElement('th'); say(cell, text); return cell; };
      const row = (first: HTMLElement, robots: string[], robot = '') => {
        const line = w.document.createElement('tr');
        line.append(first, ...keys.map((layer) => {
          const cell = w.document.createElement(robot ? 'td' : 'th'), box = w.document.createElement('input');
          box.type = 'checkbox';
          box.checked = robots.every((name) => this.on.has(`${name}.${layer}`));
          Object.assign(box.dataset, { robot, layer });
          say(box, robot ? t((tr) => `${robot}: ${tr(this.layers[layer])}`) : t('srf-viz.viewer.show_or_hide_for_all', this.layers[layer]), 'title');
          cell.append(box);
          return cell;
        }));
        return line;
      };
      const titles = w.document.createElement('tr'), all = row(title(t('srf-viz.viewer.all')), this.robots);
      titles.append(title(t('srf-viz.common.robot')), ...keys.map((key) => title(this.layers[key])));
      all.className = 'view-app-all';
      head.replaceChildren(titles, all);
      body.replaceChildren(...this.robots.map((robot, i) => { const name = w.document.createElement('td'); name.textContent = robot; name.style.color = this.colors[i]; return row(name, [robot], robot); }));
    }
  }

  return tagName;
};
