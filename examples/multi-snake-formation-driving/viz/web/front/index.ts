import { t } from 'srf-viz/i18n';
import defineLayers, { type FormationLayers } from './FormationLayers.ts';
import defineMap, { type Costmap, type FormationMap } from './FormationMap.ts';
import definePanel, { type FormationPanel } from './FormationPanel.ts';
import { Frames } from './Frames.ts';
import { Scans } from './Scans.ts';
import { scanColorOf, type LabMap, type Picking, type Reply, type Status } from './types.ts';

type FormationHost = {
  rpc(method: 'formation/map', params: object): Promise<LabMap>;
  rpc(method: 'formation/status', params: object): Promise<Status>;
  rpc(method: string, params: object, timeoutMs?: number): Promise<Reply>;
  onTopic(name: `${string}/costmap`, callback: (message: SrfViz.Grid, origin: string) => void, options?: SrfViz.TopicOptions): () => void;
} & SrfViz.Host;
/** the layers over the map, and how much of them is seen */
const COSTMAPS = { global_costmap: 0.55, local_costmap: 0.6 } as const;

const nameOf = (origin: string) => origin.split('#')[0];

/** The costmaps that are switched on. seen: the Apps whose layer is drawn */
function costmapsOf(host: FormationHost, frames: Frames, seen: (layer: string) => string[]) {
  const grids = new Map<string, SrfViz.Grid>();
  for (const name of Object.keys(COSTMAPS)) host.onTopic(`${name}/costmap`, (grid, origin) => { grids.set(`${name} ${origin}`, grid); }, { allOrigins: true });
  return (): Costmap[] => {
    const paint = (host.plugin('navigation')?.api as { costmapCanvas(grid: SrfViz.Grid): HTMLCanvasElement | null } | undefined)?.costmapCanvas;
    return Object.entries(COSTMAPS).flatMap(([name, alpha]) => seen(name).flatMap((origin) => {
      const grid = grids.get(`${name} ${origin}`), frame = grid && frames.inMap(origin, grid.header.frame), image = grid && paint?.(grid);
      if (!image || !frame) return [];
      return [{ image, alpha, resolution: grid.resolution, corner: { ...host.transformPoint(frame, grid.origin.position.x, grid.origin.position.y), yaw: frame.yaw + host.yawOf(grid.origin.orientation) } }];
    }));
  };
}

export const plugins = {
  /** The mission: the main tab with the map, and the tab on the right with the buttons and the robots */
  formation(host: FormationHost) {
    const map = document.createElement(defineMap(window)) as FormationMap, panel = document.createElement(definePanel(window)) as FormationPanel;
    const layers = document.createElement(defineLayers(window)) as FormationLayers;
    layers.layers = { scan: t('srf-viz.common.scan'), ...Object.fromEntries(Object.keys(COSTMAPS).map((key) => [key, t(`srf-nav.navigation.${key}`)])) };
    const chosen = host.router.getSearchParams().getAll('formation.layers'), known = new Set<string>();
    layers.on = new Set(chosen);
    host.addView({ id: 'formation', title: t('multi-snake-formation-driving.web.formation'), apps: 'none', closable: false }).panel.append(map, layers);
    host.addPanel(t('multi-snake-formation-driving.web.mission'), { allApps: true }).append(panel);
    const pick = (what: Picking) => { map.pick(what); panel.showPicking(what); };
    panel.call = (method, params = {}) => host.rpc(`formation/${method}`, params, 15000);
    panel.pick = (what) => { pick(what); if (what) host.view('formation')?.activate(); };
    map.picked = (what, { x, y }, heading) => {
      pick(null);
      if (what.what === 'place') panel.ask('go_to', { app: what.robot.app, x, y, heading });
      else panel.ask('initial_pose', { app: what.robot.app, x, y, yaw: heading ?? 0 });
    };
    const placed = new Set<string>(), colors = new Map<string, string>(), frames = new Frames(host), scans = new Scans(host, frames);
    // Without an initial pose a robot does not know where it is, and what it sees would be drawn at a wrong place
    const seen = (layer: string) => host.apps().map(({ origin }) => origin).filter((origin) => placed.has(nameOf(origin)) && layers.on.has(`${nameOf(origin)}.${layer}`));
    const costmaps = costmapsOf(host, frames, seen);
    const drawLayers = () => map.showSeen(costmaps(), seen('scan').map((origin) => ({ points: scans.of(origin), color: colors.get(nameOf(origin))! })));
    layers.changed = () => { host.router.replaceUpsertSearchParam({ 'formation.layers': [...layers.on] }); drawLayers(); };
    let drawn = false;
    const refresh = async () => {
      try {
        if (!drawn) { map.setMap(await host.rpc('formation/map', {})); drawn = true; }
        const status = await host.rpc('formation/status', {});
        map.show(status);
        placed.clear();
        const robots = status.robots.toSorted((a, b) => a.name.localeCompare(b.name));
        for (const [i, { name, home, number }] of robots.entries()) {
          if (home) placed.add(name);
          colors.set(name, scanColorOf(number, i));
          if (!known.has(name) && !chosen.length) layers.on.add(`${name}.scan`);  // at first the scans are on
          known.add(name);
        }
        layers.show(robots.map(({ name }) => name), robots.map(({ name }) => colors.get(name)!));  // every robot, as in the panel
        drawLayers();
        panel.show(status);
      } catch { /* the viewer is connecting again */ }
    };
    refresh();
    setInterval(refresh, 200);
  },
};
