import { mover } from 'openarm-srf';
import { teleopTab } from './teleop/index.ts';

export const plugins = {
  /** 폰으로 두 팔 움직이기. OpenArm 칸 (openarm-srf) 이 보낸 길도 그 탭에 보인다 */
  iphone_imu_arm_teleop(host: Parameters<typeof teleopTab>[0], entry: Parameters<typeof teleopTab>[1]) { teleopTab(host, entry, () => mover); },
};
