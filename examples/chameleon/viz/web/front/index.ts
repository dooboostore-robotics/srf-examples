import { LegsPlugin, type LegsHost } from './legs/LegsPlugin.ts';

export default { legs: (host: LegsHost) => new LegsPlugin(host) };
