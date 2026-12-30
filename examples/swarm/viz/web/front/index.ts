import { t } from 'srf-viz/i18n';
import defineSwarm, { type SwarmConsole, type SwarmHost } from './Swarm.ts';

export const plugins = {
  swarm(host: SwarmHost) {
    const view = host.addView({ id: 'swarm', title: t('swarm.main.swarm'), apps: 'none', closable: false });
    view.panel.append(Object.assign(document.createElement(defineSwarm(window)) as SwarmConsole, { host }));
    view.activate();
  },
};
