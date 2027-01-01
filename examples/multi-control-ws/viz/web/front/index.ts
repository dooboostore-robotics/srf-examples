import { FleetPlugin, type FleetHost } from './FleetPlugin.ts';
import { RtsPlugin, type RtsHost } from './RtsPlugin.ts';

export default {
  fleet: (host: FleetHost) => new FleetPlugin(host),
  rts: (host: RtsHost) => new RtsPlugin(host),
};
