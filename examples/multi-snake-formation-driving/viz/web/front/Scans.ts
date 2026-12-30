import type { Frames } from './Frames.ts';

type Point = { x: number; y: number };

/** The last scan of every robot, as points in the map */
export class Scans {
  private points = new Map<string, Point[]>();

  constructor(host: SrfViz.Host, frames: Frames) {
    host.onTopic('scan', (message, origin) => {
      const scan = message as SrfViz.Messages[4], lidar = frames.inMap(origin, scan.header.frame);  // now: a moment later the robot is somewhere else
      if (!lidar) return;
      this.points.set(origin, scan.ranges.flatMap((range, i) => {
        if (!Number.isFinite(range) || range < scan.range_min || range > scan.range_max) return [];
        const angle = scan.angle_min + i * scan.angle_increment;
        return [host.transformPoint(lidar, range * Math.cos(angle), range * Math.sin(angle))];
      }));
    }, { allOrigins: true });
  }

  of(origin: string): Point[] { return this.points.get(origin) ?? []; }
}
