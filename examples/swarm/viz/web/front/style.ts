export const STYLE = `
.sw { --ok: #3ddc84; --warn: #ffc247; --bad: #ff5c5c; --line: #22304a; --box: #0d1422; --text: #dce7f7; --dim: #8b9cb8; --pick: #60ff96;
  position: absolute; inset: 0; display: grid; grid-template: 54px minmax(0, 1fr) / 270px minmax(0, 1fr) 316px; background: #080d17; color: var(--text); font: 13px/1.35 system-ui, sans-serif; user-select: none; }
.sw * { box-sizing: border-box; }
.sw canvas { display: block; touch-action: none; }
.sw button { background: #172339; color: var(--text); border: 1px solid #2e4468; border-radius: 5px; font: inherit; cursor: pointer; padding: 4px 9px; }
.sw button:hover:not(:disabled) { background: #22355a; }
.sw button:focus-visible, .sw input:focus-visible { outline: 2px solid #7db0ff; outline-offset: 1px; }
.sw button:disabled { opacity: .38; cursor: default; }
.sw button.on { background: #2459ad; border-color: #7db0ff; }
.sw input[type=text], .sw input[type=number] { background: #080d17; color: inherit; border: 1px solid #2e4468; border-radius: 5px; font: inherit; padding: 4px 7px; min-width: 0; }
.sw-num { font-variant-numeric: tabular-nums; }
.sw-dim { color: var(--dim); }
.sw [data-level="0"] { --c: var(--ok); } .sw [data-level="1"] { --c: var(--warn); } .sw [data-level="2"] { --c: var(--bad); }

.sw-top { grid-column: 1 / -1; display: flex; align-items: stretch; border-bottom: 1px solid var(--line); background: #0c1322; overflow: hidden; }
.sw-tile { padding: 7px 12px; border-right: 1px solid var(--line); min-width: 92px; white-space: nowrap; }
.sw-tile small { display: block; color: var(--dim); font-size: 11px; }
.sw-tile b { font-size: 16px; font-weight: 600; }
.sw-tile[data-level="1"] b, .sw-tile[data-level="2"] b { color: var(--c); }
.sw-tile.leader { border-left: 3px solid var(--who); cursor: pointer; }
.sw-top .gap { flex: 1; }
.sw-top .acts { white-space: nowrap; display: flex; gap: 6px; align-items: center; padding: 0 10px; }
.sw .stop { background: #a81f2b; border-color: #ff7a7a; font-weight: 700; padding: 8px 14px; }
.sw .stop:hover:not(:disabled) { background: #cf2937; }

.sw-left, .sw-right { min-height: 0; display: flex; flex-direction: column; background: var(--box); }
.sw-left { border-right: 1px solid var(--line); } .sw-right { border-left: 1px solid var(--line); }
.sw-find { display: flex; gap: 5px; padding: 8px; }
.sw-find input { flex: 1; }
.sw-filter { display: flex; gap: 4px; padding: 0 8px 8px; }
.sw-filter button { flex: 1; padding: 3px 4px; font-size: 12px; }
.sw-row { display: grid; grid-template-columns: 14px 24px 1fr 32px 32px 38px 38px; gap: 4px; align-items: center; padding: 0 8px; height: 25px; border-left: 3px solid var(--who, transparent); cursor: pointer; font-size: 12px; white-space: nowrap; overflow: hidden; }
.sw-row.head { color: var(--dim); height: 22px; font-size: 11px; cursor: default; border-color: transparent; }
.sw-row > :nth-child(n+4) { text-align: right; }
.sw-row:not(.head):hover { background: #15203a; } .sw-row.picked { background: #17382a; }
.sw-row i { font-style: normal; color: var(--c); font-weight: 700; }
.sw-rows { flex: 1; overflow: auto; }

.sw-mid { min-height: 0; min-width: 0; display: flex; flex-direction: column; }
.sw-field { flex: 1; min-height: 0; position: relative; overflow: hidden; }
.sw-field > canvas:first-child { position: absolute; inset: 0; width: 100%; height: 100%; cursor: crosshair; }
.sw-over { position: absolute; display: flex; gap: 4px; }
.sw-over button { padding: 3px 8px; font-size: 12px; background: #101a2ddd; }
.sw-over button.on { background: #2459ad; }
.sw-map { position: absolute; left: 10px; bottom: 10px; width: 148px; height: 148px; background: #070c16dd; border: 1px solid #2e4468; border-radius: 4px; cursor: pointer; }
.sw-tip { position: absolute; right: 10px; bottom: 10px; color: var(--dim); font-size: 12px; text-align: right; pointer-events: none; }
.sw-hint { position: absolute; left: 50%; top: 46px; transform: translateX(-50%); padding: 5px 12px; border-radius: 5px; background: #2459add0; pointer-events: none; }
.sw-hint:empty { display: none; }
.sw-time { height: 178px; border-top: 1px solid var(--line); background: var(--box); display: flex; flex-direction: column; }
.sw-time .bar { display: flex; gap: 6px; align-items: center; padding: 6px 8px; height: 40px; }
.sw-time .bar .what { flex: 1; min-width: 0; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
.sw-time .lane { flex: 1; position: relative; min-height: 0; }
.sw-time .lane canvas { position: absolute; inset: 0; width: 100%; height: 100%; cursor: ew-resize; }

.sw-tabs { display: flex; border-bottom: 1px solid var(--line); }
.sw-tabs button { flex: 1; border: 0; border-radius: 0; background: none; padding: 9px 4px; color: var(--dim); }
.sw-tabs button.on { background: none; color: var(--text); box-shadow: inset 0 -2px #7db0ff; }
.sw-page { flex: 1; min-height: 0; overflow: auto; padding: 10px; display: flex; flex-direction: column; gap: 10px; }
.sw-page[hidden] { display: none; }
.sw h4 { margin: 0 0 5px; font-size: 11px; font-weight: 600; color: var(--dim); }
.sw-grid { display: grid; grid-template-columns: repeat(4, 1fr); gap: 5px; }
.sw-grid button { height: 50px; padding: 2px; position: relative; display: flex; flex-direction: column; align-items: center; justify-content: center; font-size: 16px; line-height: 1.15; }
.sw-grid button span { font-size: 11px; }
.sw-grid kbd { position: absolute; left: 4px; top: 2px; font: 10px ui-monospace, monospace; color: #9dbbe8; }
.sw-facts { display: grid; grid-template-columns: auto 1fr; gap: 2px 12px; } .sw-facts > :nth-child(even) { text-align: right; }
.sw-groups { display: flex; flex-wrap: wrap; gap: 4px; }
.sw-paper { width: 100%; aspect-ratio: 8 / 5; background: #000; border: 1px solid #2e4468; border-radius: 4px; cursor: crosshair; }
.sw-dots { width: 100%; aspect-ratio: 8 / 5; background: #03050a; border: 1px solid #2e4468; border-radius: 4px; } .sw-new .go { flex: 1; padding: 8px; }
.sw-line { display: flex; gap: 5px; align-items: center; } .sw-line input[type=text] { flex: 1; } .sw-line input[type=color] { width: 34px; height: 29px; padding: 1px; background: none; border: 1px solid #2e4468; border-radius: 5px; }
.sw-line input[type=range] { flex: 1; min-width: 0; }
.sw-film { display: flex; flex-direction: column; gap: 4px; }
.sw-scene { display: grid; grid-template-columns: 16px 60px 1fr 28px; gap: 7px; align-items: center; padding: 3px 5px; border: 1px solid var(--line); border-radius: 5px; cursor: grab; }
.sw-scene.over { border-color: #7db0ff; } .sw-scene.now { border-color: var(--pick); }
.sw-scene canvas { width: 60px; height: 37px; background: #000; }
.sw-scene input { width: 58px; }
.sw-check { display: flex; flex-direction: column; gap: 3px; }
.sw-check div { display: grid; grid-template-columns: 18px 1fr auto; gap: 5px; padding: 4px 7px; border-left: 3px solid var(--c); background: #111a2c; border-radius: 0 4px 4px 0; }
.sw-check i { font-style: normal; color: var(--c); font-weight: 700; }
.sw .go { position: relative; overflow: hidden; background: #16713f; border-color: var(--ok); font-weight: 700; padding: 11px; }
.sw .go:hover:not(:disabled) { background: #1b8a4d; }
.sw .go::before { content: ''; position: absolute; inset: 0; background: #ffffff50; transform: scaleX(0); transform-origin: left; }
.sw .go.held::before { transform: scaleX(1); transition: transform .8s linear; }
.sw-log { display: flex; flex-direction: column; gap: 2px; }
.sw-log details { border-left: 3px solid var(--c, #3a5178); background: #111a2c; border-radius: 0 4px 4px 0; padding: 4px 7px; font-size: 12px; }
.sw-log summary { cursor: pointer; list-style: none; } .sw-log time { color: var(--dim); margin-right: 6px; font-variant-numeric: tabular-nums; }
.sw-log pre { max-height: 180px; overflow: auto; margin: 5px 0; font: 11px ui-monospace, monospace; white-space: pre-wrap; word-break: break-all; user-select: text; }
.sw .sw-dots, .sw .sw-scene canvas { touch-action: auto; }
.sw .go { touch-action: none; -webkit-touch-callout: none; }
.sw .sw-drop { display: flex; flex-direction: column; gap: 4px; align-items: center; width: 100%; margin-top: 7px; padding: 14px 8px; border: 1.5px dashed #5b83c9; background: #14213b; white-space: normal; } .sw .sw-drop:hover { background: #1c3058; }
.sw-lamp::before { content: ""; display: inline-block; width: 11px; height: 11px; margin-right: 6px; border-radius: 50%; border: 1px solid var(--line); background: var(--lamp); vertical-align: -1px; }
.sw-tabs .only-small { display: none; }
/* 휴대폰 (Swarm.ts 가 너비를 보고 small · wide 를 붙인다): 세우면 마당 아래에 판, 눕히면 마당 옆에 판 */
.sw.small { grid-template: 50px minmax(0, 1fr) minmax(0, 1fr) / minmax(0, 1fr); }
.sw.small.lying { grid-template: 50px minmax(0, 1fr) / minmax(0, 1fr) 316px; }
.sw.small .only-small { display: block; }
.sw.small .sw-top { overflow-x: auto; } .sw.small .sw-tile { padding: 6px 9px; min-width: 0; flex: none; }
.sw.small .acts { position: sticky; right: 0; order: -1; left: 0; background: #0c1322; border-right: 1px solid var(--line); } .sw.small .top-home, .sw.small .sw-top .gap { display: none; }
.sw.small .sw-right { border-left: 0; border-top: 1px solid var(--line); } .sw.small .sw-right .sw-left { flex: 1; border: 0; } .sw.small .sw-left[hidden] { display: none; }
.sw.small .sw-tip, .sw.small .sw-over.layers, .sw.small:not(.show) .sw-time, .sw.small.lying .sw-time { display: none; }
.sw.small .sw-time { height: 128px; } .sw.small .sw-map { width: 84px; height: 84px; left: 6px; bottom: 6px; }
.sw.small input[type=text], .sw.small input[type=number] { font-size: 16px; } .sw.small .sw-tabs button { padding: 11px 4px; }
`;
