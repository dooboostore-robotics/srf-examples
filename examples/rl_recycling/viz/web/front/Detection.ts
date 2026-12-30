// <rl-recycling-detection>: the detection server, as the object-detector app tells it. It measures the server's /health every 3 s and publishes object_detector/status
//   브라우저는 서버에 직접 붙지 않는다
import { elementDefine, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { t } from 'srf-viz/i18n';
import { setLevel } from 'srf-viz/util';
import { field } from './field.ts';

interface Status {
  server?: { ok: boolean; url?: string; ms: number; error?: string }; chosen?: string; model?: string; watching?: boolean; error?: string;
  rate?: { realsense?: number }; round_ms?: { realsense?: number };
}
export type DetectionHost = { onTopic(name: 'object_detector/status', callback: (message: SrfViz.Messages[2]) => void, options: SrfViz.TopicOptions): () => void } & SrfViz.Host;

export interface Detection extends HTMLElement { host: DetectionHost }

export default (w: Window) => {
  const tagName = 'rl-recycling-detection';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class DetectionImpl extends w.HTMLElement implements Detection {
    host!: DetectionHost;
    @query('.app') private app!: HTMLElement;
    @query('.server') private server!: HTMLElement;
    @query('.model') private model!: HTMLElement;
    @query('.rate') private rate!: HTMLElement;
    @query('.error') private error!: HTMLElement;
    private seen: { status: Status; at: number } | null = null;

    @onConnectedBody
    render() {
      return `
        <style>rl-recycling-detection { display: contents; }</style>
        ${field('app', t('rl_recycling.rl.detector_app'))}
        ${field('server', t('rl_recycling.rl.server'))}
        ${field('model', t('rl_recycling.rl.model'))}
        ${field('rate', t('rl_recycling.rl.detection'))}
        ${field('error', t('rl_recycling.rl.error'))}
      `;
    }

    @onConnectedAfter
    start() {
      // 내는 쪽이 로봇이 아니라 object-detector 앱이라 보는 로봇으로 거르지 않는다
      this.host.onTopic('object_detector/status', ({ data }) => {
        try { this.seen = { status: JSON.parse(data), at: performance.now() }; } catch { return; }
        this.show();
      }, { allOrigins: true });
      setInterval(() => this.show(), 1000);
      this.show();
    }

    private show() {
      const { seen } = this, silent = seen ? performance.now() - seen.at : 0;
      if (!seen || silent > 10000) {
        setLevel(this.app, seen ? t('rl_recycling.common.lost_no_news_for_s', Math.round(silent / 1000)) : t((tr) => `${tr('rl_recycling.rl.no_news')} (${tr('rl_recycling.rl.the_object_detector_app_is')})`), 'bad');
        for (const node of [this.server, this.model, this.rate, this.error]) setLevel(node, '-');
        return;
      }
      const { server, chosen, model, watching, error, rate, round_ms } = seen.status;
      setLevel(this.app, t('rl_recycling.rl.connected'), 'ok');
      const address = String(server?.url || chosen || '-').replace(/^https?:\/\//, '');
      if (!server) setLevel(this.server, t((tr) => `${address} · ${tr('rl_recycling.rl.not_measured_yet')}`));
      else setLevel(this.server, server.ok ? t((tr) => `${tr('rl_recycling.rl.alive')} · ${address} · ${Math.round(server.ms)} ms`) : t((tr) => `${tr('rl_recycling.rl.cannot_be_reached')} · ${address} (${server.error || '?'})`), server.ok ? 'ok' : 'bad');
      setLevel(this.model, model || t('rl_recycling.rl.none_chosen'), model ? '' : 'bad');
      const hertz = Number(rate?.realsense) || 0, ms = Number(round_ms?.realsense) || 0;
      setLevel(this.rate, watching ? t((tr) => `${tr('rl_recycling.rl.on')} · ${hertz.toFixed(1)} Hz · ${Math.round(ms)} ms`) : t('rl_recycling.rl.resting_the_mission_turns_it'), watching ? 'ok' : '');
      setLevel(this.error, error || t('rl_recycling.common.none'), error ? 'bad' : '');
    }
  }

  return tagName;
};
