import { FleetPlugin, type FleetHost } from './FleetPlugin.ts';
import { GroupPlugin, type GroupHost } from './GroupPlugin.ts';
import { RtsPlugin, type RtsHost } from './RtsPlugin.ts';

export default {
  fleet: (host: FleetHost) => new FleetPlugin(host),
  rts: (host: RtsHost) => new RtsPlugin(host),
  group: (host: GroupHost) => new GroupPlugin(host),
};
