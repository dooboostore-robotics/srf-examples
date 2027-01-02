import type { Limits } from './legs/Legs.ts';
import { LegsPlugin, type LegsHost } from './legs/LegsPlugin.ts';

export default { legs: (host: LegsHost, { options }: { options: Limits }) => new LegsPlugin(host, options) };
