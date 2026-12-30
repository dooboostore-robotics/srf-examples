// <rgbd-slam-handheld>: start · stop, the state in big letters, what the recording does and how to turn the phone. The three topics come from index.ts as they are (JSON)
//   카메라를 들고 노트북에서 떨어져 있으므로 소리로도 알린다: 셀 때마다 짧게, 시작할 때 길게
import { elementDefine, eventClickDelegateLight, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, t } from 'srf-viz/i18n';
import { element } from 'srf-viz/util';

/** handheld/session */
interface Session { state: string; text?: string; seconds?: number }
/** handheld/rates */
interface Rates { phone?: number; phone_gyro?: boolean; record_mb?: number; record_mb_s: number; record_dropped: number }
/** handheld/phone_align: turned = 축마다 돌린 각도 */
interface Align { state?: string; gyro?: boolean; text: string; enough: number; turned: Record<string, number> }

export interface Handheld extends HTMLElement {
  call(method: 'start' | 'stop'): void;
  session(data: string): void;
  rates(data: string): void;
  align(data: string): void;
}

const GOOD = '#54d18c', BAD = '#ff6b6b', WAIT = '#f0c060', QUIET = '#8a96a8';
const COLOR: Record<string, string> = { countdown: WAIT, running: GOOD, stopped: '#8ab4f8', error: BAD };
const AXES = [['rgbd-slam.handheld.axis_yaw', 'yaw'], ['rgbd-slam.handheld.axis_pitch', 'pitch'], ['rgbd-slam.handheld.axis_roll', 'roll']];

const parse = <T>(data: string): T | null => { try { return JSON.parse(data || '{}'); } catch { return null; } };
const line = (words: SrfViz.Said, color: string, size = '') => {
  const one = element('div', '', words);
  Object.assign(one.style, { color, fontSize: size });
  return one;
};

export default (w: Window) => {
  const tagName = 'rgbd-slam-handheld';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class HandheldImpl extends w.HTMLElement implements Handheld {
    call!: Handheld['call'];
    @query('.big') private big!: HTMLElement;
    @query('.rates') private rate!: HTMLElement;
    @query('.align') private turn!: HTMLElement;
    @query('.text') private text!: HTMLElement;
    private audio?: AudioContext;
    private lastSession = '';
    private lastAlign = '';

    @onConnectedBody
    render() {
      return `
        <style>
          rgbd-slam-handheld { display: block; }
          rgbd-slam-handheld .start { font-weight: 700; }
          rgbd-slam-handheld .big { font-size: 44px; font-weight: 700; text-align: center; padding: 10px 0 2px; min-height: 56px; }
          rgbd-slam-handheld .rates { font-variant-numeric: tabular-nums; padding: 4px 0; }
          rgbd-slam-handheld .record { padding: 12px 0; border-top: 1px solid #1e2734; }
          rgbd-slam-handheld .align { padding: 8px 0; line-height: 1.35; font-size: 24px; font-weight: 700; overflow-wrap: anywhere; }
          rgbd-slam-handheld .text { padding: 4px 0 8px; line-height: 1.5; overflow-wrap: anywhere; }
        </style>
        <div class="btn-row">
          <button type="button" class="start">${t('rgbd-slam.handheld.start')}</button>
          <button type="button" class="stop">${t('rgbd-slam.handheld.stop')}</button>
        </div>
        <div class="big"></div>
        <div class="rates"></div>
        <div class="align" style="display: none"></div>
        <div class="text"></div>
      `;
    }

    @eventClickDelegateLight('.start')
    onStart() { this.press('start'); }

    @eventClickDelegateLight('.stop')
    onStop() { this.press('stop'); }

    private press(method: 'start' | 'stop') {
      this.audio ??= new AudioContext();  // 버튼을 눌러야 브라우저가 소리를 허락한다
      this.call(method);
    }

    private beep(hertz: number, seconds: number) {
      const { audio } = this;
      if (!audio) return;
      const tone = audio.createOscillator(), gain = audio.createGain();
      tone.frequency.value = hertz;
      gain.gain.value = 0.15;
      tone.connect(gain).connect(audio.destination);
      tone.start();
      tone.stop(audio.currentTime + seconds);
    }

    rates(data: string) {
      const fps = parse<Rates>(data);
      if (!fps) return;
      this.rate.replaceChildren();
      if ('phone' in fps && !fps.phone_gyro) this.rate.append(element('div', '', t('rgbd-slam.handheld.phone_imu', fps.phone)));
      if (!('record_mb' in fps)) return;  // 기록 중일 때만: 버리거나 크기가 안 늘면 빨갛게 (디스크가 밀렸거나 찼다)
      const record = element('div', 'record', t('rgbd-slam.handheld.recording', fps.record_mb, fps.record_mb_s, fps.record_dropped));
      record.style.color = fps.record_dropped > 0 || fps.record_mb_s <= 0 ? BAD : GOOD;
      this.rate.append(record);
    }

    // 묶은 폰의 각도 찾기: 카메라를 들고 떨어져서도 읽히게 크게
    align(data: string) {
      if (this.lastAlign === data) return;
      const now = parse<Align>(data), before = this.lastAlign ? parse<Align>(this.lastAlign) : null;
      if (!now) return;
      this.lastAlign = data;
      if (!now.gyro) return;  // 폰을 SLAM 에 쓰지 않는 설정: 흔들라고 하지 않는다
      const found = now.state === 'found', turning = now.state === 'turning', done = (key: string) => now.turned[key] >= now.enough;
      this.turn.style.display = '';
      this.turn.replaceChildren(
        turning ? line(t('rgbd-slam.handheld.turn_still_wait'), WAIT) : found ? line(t('rgbd-slam.handheld.now_walk'), GOOD) : line(t('rgbd-slam.handheld.walking_without_phone'), BAD),
        ...(turning ? [] : [line(now.text, found ? GOOD : BAD, '15px')]),
        ...(found ? [] : [line(t('rgbd-slam.handheld.turn_hint'), QUIET, '15px'),
          ...AXES.map(([name, key]) => line(t((tr) => `${tr(name)} ${now.turned[key]}° ${done(key) ? '✓' : ''}`), done(key) ? GOOD : QUIET, '18px'))]),
        ...(turning && now.text ? [line(now.text, BAD, '15px')] : []));
      if (found) this.beep(1000, 0.15), setTimeout(() => this.beep(1320, 0.4), 200);
      else if (now.state === 'failed' && before?.state !== 'failed') this.beep(300, 0.3), setTimeout(() => this.beep(300, 0.6), 450);
      else if (before?.turned && AXES.some(([, key]) => before.turned[key] < now.enough && done(key))) this.beep(880, 0.15);  // 한 축을 다 돌렸다
    }

    session(data: string) {
      const now = parse<Session>(data);
      if (!now || this.lastSession === data) return;  // latched 가 다시 와도 소리는 한 번
      this.lastSession = data;
      const { state } = now;
      say(this.big, state === 'countdown' ? String(now.seconds) : state === 'running' ? t('rgbd-slam.handheld.big_running') : state === 'stopped' ? t('rgbd-slam.handheld.big_stopped')
        : state === 'error' ? t('rgbd-slam.handheld.big_error') : state === 'wait' ? '…' : t('rgbd-slam.handheld.big_ready'));
      this.big.style.color = COLOR[state] ?? '';
      this.text.textContent = now.text ?? '';
      if (state === 'stopped' || state === 'countdown') this.turn.style.display = 'none';
      if (state === 'countdown') this.lastAlign = '', this.beep(660, 0.12);
      else if (state === 'running') this.beep(1000, 0.6);
      else if (state === 'stopped') this.beep(440, 0.3);
    }
  }

  return tagName;
};
