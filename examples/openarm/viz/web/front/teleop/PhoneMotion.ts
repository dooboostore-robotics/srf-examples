// <openarm-phone-motion>: one phone. How it is held, what its IMU says, and how far it was turned since the arms began to follow
import { elementDefine, onConnectedAfter, onConnectedBody } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { setLevel } from 'srf-viz/util';
import defineCalibrationGuide, { type CalibrationGuide } from './CalibrationGuide.ts';

type Imu = SrfViz.Messages[5];

export interface PhoneMotion extends HTMLElement {
  /** its name on the topics, and the arm it moves. Set before the element is on the page */
  phone: string;
  arm: SrfViz.Said;
  /** null = nothing comes */
  imu(message: Imu | null): void;
  /** degrees, '-' = the arms do not follow */
  turned(degrees: string): void;
  /** what the person does now so that ahead is known: still, raise, lower, done; '-' = nothing. left: seconds */
  calibration(step: string, left: number): void;
  /** once a second: what comes, and how often */
  tick(): void;
}

const SILENT_MS = 1000, DRAW_MS = 100;
const DEGREES = 180 / Math.PI;
function rollPitchYaw({ x, y, z, w }: Imu['orientation']) {
  return [Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))), Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))].map((angle) => angle * DEGREES);
}

export default (w: Window) => {
  const tagName = 'openarm-phone-motion';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class PhoneMotionImpl extends w.HTMLElement implements PhoneMotion {
    phone = '';
    arm: SrfViz.Said = '';
    private readonly attitude = w.document.createElement('srf-attitude');
    private readonly guide = w.document.createElement(defineCalibrationGuide(w)) as CalibrationGuide;
    private count = 0;
    private at = 0;
    private countedAt = performance.now();
    private drawnAt = 0;

    @onConnectedBody
    render() {
      const row = (name: string, label: SrfViz.Said) => `<tr data-row="${name}"><th scope="row">${label}</th><td>-</td><td>-</td><td>-</td></tr>`;
      return `
        <style>
          openarm-phone-motion { display: block; padding: 14px 16px; overflow: auto; }
          openarm-phone-motion h3 { display: flex; flex-wrap: wrap; justify-content: space-between; gap: 2px 10px; margin: 0; font-size: 15px; }
          openarm-phone-motion .link { font-size: 13px; font-weight: 400; }
          openarm-phone-motion .stage { height: min(260px, 32vh); }
          openarm-phone-motion table { width: 100%; border-collapse: collapse; font-variant-numeric: tabular-nums; }
          openarm-phone-motion :is(th, td) { padding: 5px 2px; text-align: right; font-weight: 400; border-bottom: 1px solid #1d2733; }
          openarm-phone-motion th { color: #8fa3bd; }
          openarm-phone-motion th[scope=row] { text-align: left; }
          openarm-phone-motion .turned { font-variant-numeric: tabular-nums; }
        </style>
        <h3><span>${this.phone} → ${this.arm}</span><span class="link" role="status"></span></h3>
        <div class="stage"></div>
        <table>
          <tr><td></td><th scope="col">x</th><th scope="col">y</th><th scope="col">z</th></tr>
          ${row('orientation', t('teleop.orientation'))}${row('angular', t('teleop.angular'))}${row('linear', t('teleop.linear'))}
        </table>
        <p>${t('teleop.turned')} <b class="turned">-</b></p>
      `;
    }

    @onConnectedAfter
    fill() {
      this.attitude.box = [0.5, 1, 0.07];
      const stage = this.querySelector('.stage')!;
      stage.before(this.guide);
      stage.append(this.attitude);
      this.tick();
    }

    imu(message: Imu | null) {
      const now = performance.now();
      if (message) this.at = now, ++this.count;
      else this.at = 0;
      if (message && now - this.drawnAt < DRAW_MS) return;
      this.drawnAt = now;
      this.attitude.set(message && message.orientation);
      const write = (name: string, values: number[] | null, digits: number) => this.querySelectorAll(`[data-row=${name}] td`).forEach((cell, i) => { cell.textContent = values ? values[i].toFixed(digits) : '-'; });
      write('orientation', message && rollPitchYaw(message.orientation), 1);
      write('angular', message && [message.angular.x, message.angular.y, message.angular.z], 2);
      write('linear', message && [message.linear.x, message.linear.y, message.linear.z], 1);
    }

    turned(degrees: string) {
      const box = this.querySelector('.turned');
      if (box) say(box as HTMLElement, degrees === '-' ? '-' : `${degrees}°`);
    }

    calibration(step: string, left: number) { this.guide.show(step, left); }

    tick() {
      const link = this.querySelector<HTMLElement>('.link');
      if (!link) return;
      const now = performance.now(), rate = this.count / ((now - this.countedAt) / 1000);
      this.count = 0, this.countedAt = now;
      if (this.at && now - this.at > SILENT_MS) this.imu(null);
      if (this.at) setLevel(link, t('teleop.phone_on', rate.toFixed(0)), 'ok');
      else setLevel(link, t('teleop.phone_off'), 'bad');
    }
  }

  return tagName;
};
