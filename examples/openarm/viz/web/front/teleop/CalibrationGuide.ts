// <openarm-calibration-guide>: what the person does with one phone so that the node learns which way is ahead, one step at a time (engine/teleop/phone_calibration.hpp)
import { elementDefine, onConnectedBody } from '@dooboostore/simple-web-component';
import { t } from 'srf-viz/i18n';

const STEPS = ['still', 'raise', 'lower'] as const, DONE_MS = 4000;

export interface CalibrationGuide extends HTMLElement {
  /** still, raise, lower, done; '-' = nothing to do. left: seconds that "still" takes at least */
  show(step: string, left: number): void;
}

export default (w: Window) => {
  const tagName = 'openarm-calibration-guide';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class CalibrationGuideImpl extends w.HTMLElement implements CalibrationGuide {
    private doneAt = -Infinity;

    @onConnectedBody
    render() {
      return `
        <style>
          openarm-calibration-guide { display: block; margin-top: 10px; padding: 10px 12px; border: 1px solid #ffb36b; border-radius: 8px; }
          openarm-calibration-guide:not([data-step]) { display: none; }
          openarm-calibration-guide svg { display: block; width: 100%; }
          openarm-calibration-guide .label { font-size: 13px; line-height: 18px; font-weight: 600; color: #cfd9e6; white-space: nowrap; }
          openarm-calibration-guide .screen { color: #35c5ff; }
          openarm-calibration-guide .lift { visibility: hidden; }
          openarm-calibration-guide[data-step=raise] .corner { visibility: hidden; }
          openarm-calibration-guide[data-step=raise] .lift { visibility: visible; }
          openarm-calibration-guide .forearm { transform-origin: 30px 112px; }
          openarm-calibration-guide[data-step=raise] .forearm { animation: openarm-raise 1.6s ease-in-out infinite; }
          openarm-calibration-guide[data-step=lower] .forearm { animation: openarm-raise 1.6s ease-in-out infinite reverse; }
          @keyframes openarm-raise { 0%, 15% { transform: rotate(0deg); } 75%, 100% { transform: rotate(-32deg); } }
          @media (prefers-reduced-motion: reduce) { openarm-calibration-guide .forearm { animation: none !important; } openarm-calibration-guide[data-step=raise] .forearm { transform: rotate(-32deg); } }
          openarm-calibration-guide .now { word-break: keep-all; margin-top: 8px; font-size: 19px; line-height: 1.35; font-weight: 700; color: #ffb36b; }
          openarm-calibration-guide .now b { color: #8fa3bd; font-size: 14px; }
          openarm-calibration-guide .now > :not([aria-current]) { display: none; }
          openarm-calibration-guide { position: relative; }
          openarm-calibration-guide .left { position: absolute; top: 8px; right: 14px; font-size: 40px; line-height: 1; color: #ffb36b; font-variant-numeric: tabular-nums; }
          openarm-calibration-guide .done { display: none; color: #54d18c; font-size: 19px; font-weight: 700; }
          openarm-calibration-guide[data-step=done] { border-color: #54d18c; }
          openarm-calibration-guide[data-step=done] :is(svg, .now) { display: none; }
          openarm-calibration-guide[data-step=done] .done { display: block; }
        </style>
        <svg viewBox="0 -34 290 184" aria-hidden="true">
          <path class="lift" d="M268 112A238 238 0 0 0 243 9" fill="none" stroke="#ffb36b" stroke-width="2.5" stroke-dasharray="5 4"/><path class="lift" d="M236 14L238 -1L250 7Z" fill="#ffb36b"/>
          <foreignObject x="6" y="131" width="64" height="20"><div class="label ">${t(`teleop.guide_elbow`)}</div></foreignObject><foreignObject x="154" y="131" width="130" height="20"><div class="label " style="text-align: right">${t(`teleop.guide_front`)} →</div></foreignObject>
          <path d="M30 108V-14" stroke="#335c8c" stroke-width="28" stroke-linecap="round"/><path class="corner" d="M46 78H62V94" fill="none" stroke="#cfd9e6" stroke-width="2"/>
          <g class="forearm">
            <path d="M30 112L128 106" stroke="#3f6ea5" stroke-width="28" stroke-linecap="round"/>
            <path d="M126 92Q150 86 176 92Q194 96 200 106L196 111L130 118Z" fill="#e8b48c"/>
            <rect x="136" y="112" width="86" height="11" rx="4" fill="#d5dde8"/><rect x="141" y="110.500" width="76" height="4" fill="#35c5ff"/>
            <g fill="#e8b48c" stroke="#a9744f" stroke-width="1"><rect x="150" y="106" width="11" height="22" rx="5.500"/><rect x="163" y="106" width="11" height="22" rx="5.500"/><rect x="176" y="107" width="11" height="21" rx="5.500"/></g>
            <foreignObject x="226" y="111" width="64" height="20"><div class="label phone">${t(`teleop.guide_phone`)}</div></foreignObject>
            <path d="M210 110L214 92" stroke="#35c5ff" stroke-width="1.200"/><foreignObject x="203" y="72" width="64" height="20"><div class="label screen">${t(`teleop.guide_screen`)}</div></foreignObject>
          </g>
        </svg>
        <div class="now" role="status">${STEPS.map((step, i) => `<div data-is="${step}"><b>${i + 1}/${STEPS.length}</b> ${t(`teleop.step_${step}`)}</div>`).join('')}</div>
        <b class="left" aria-hidden="true"></b>
        <div class="done" role="status">${t('teleop.step_done')}</div>
      `;
    }

    show(step: string, left: number) {
      const before = this.dataset.step, now = performance.now();
      if (step === 'done' && before && before !== 'done') this.doneAt = now;
      if (step === '-' || (step === 'done' && now - this.doneAt > DONE_MS)) delete this.dataset.step;
      else this.dataset.step = step;
      const box = this.querySelector('.left');
      if (box) box.textContent = step === 'still' && left > 0 ? String(Math.ceil(left)) : '';
      this.querySelectorAll('.now > *').forEach((item) => item.toggleAttribute('aria-current', false));
      this.querySelector(`[data-is="${step}"]`)?.setAttribute('aria-current', 'step');
    }
  }

  return tagName;
};
