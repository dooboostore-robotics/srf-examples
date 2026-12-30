import type { Pose } from './types.ts';

/** Where the frames of every robot are in the map, from its own tf */
export class Frames {
  private links = new Map<string, Pose & { parent: string }>();  // "<origin> <frame>" → where it is in its parent

  constructor(private host: SrfViz.Host) {
    for (const topic of ['tf', 'tf_static']) host.onTopic(topic, (message, origin) => {
      for (const { header, child, translation, rotation } of (message as SrfViz.Messages[3]).transforms) this.links.set(`${origin} ${child}`, { parent: header.frame, x: translation.x, y: translation.y, yaw: host.yawOf(rotation) });
    }, { allOrigins: true });
  }

  /** null = the robot has not told it yet */
  inMap(origin: string, frame: string): Pose | null {
    let pose: Pose = { x: 0, y: 0, yaw: 0 };
    for (let depth = 0; frame !== 'map'; ++depth) {
      const link = this.links.get(`${origin} ${frame}`);
      if (!link || depth > 32) return null;
      pose = { ...this.host.transformPoint(link, pose.x, pose.y), yaw: link.yaw + pose.yaw };
      frame = link.parent;
    }
    return pose;
  }
}
