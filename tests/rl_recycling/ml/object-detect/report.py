"""runs/<시각>/report.html 한 장. 그림과 표의 꼴은 srf_gym 의 보고서와 같다."""
import base64
import html
from pathlib import Path

import cv2
import numpy as np
from srf_gym.report import SCRIPT, STYLE, Report, chart, table

from data import CLASSES

MAIN = {"items/mAP50-95": "물품 셋 mAP50-95", "items/mAP50": "물품 셋 mAP50", "items/precision": "물품 셋 정밀도 (문턱 0.4)", "items/recall": "물품 셋 재현율 (문턱 0.4)", "val/mAP50-95": "17 종류 mAP50-95", "val/angle_median": "긴 축 오차 가운데 (도)", "loss/total": "손실"}


def picture(rows, served, columns=3, count=9):
    """정답 (녹색) 과 우리 답 (주황, 점수) 을 그린 격자 → <img>"""
    pick = [i for i, r in enumerate(rows) if len(r["cls"])][:count]
    tiles = []
    for i in pick:
        image = cv2.imread(rows[i]["image"])
        for box in rows[i]["box"].astype(int).tolist():
            cv2.rectangle(image, box[:2], box[2:], (0, 220, 0), 2)
        for box, cls, value in zip(served[i]["box"].astype(int).tolist(), served[i]["cls"], served[i]["score"]):
            cv2.rectangle(image, box[:2], box[2:], (0, 140, 255), 1)
            cv2.putText(image, f"{CLASSES[cls].split('/')[1][:18]} {value:.2f}", (box[0] + 2, max(box[1] - 4, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 140, 255), 1)
        tiles.append(image)
    tiles += [np.zeros_like(tiles[0])] * (-len(tiles) % columns)
    sheet = np.vstack([np.hstack(tiles[k:k + columns]) for k in range(0, len(tiles), columns)])
    data = base64.b64encode(cv2.imencode(".jpg", sheet, [cv2.IMWRITE_JPEG_QUALITY, 75])[1]).decode()
    return f'<img alt="val 의 정답과 우리 답" style="width:100%" src="data:image/jpeg;base64,{data}">'


def write_report(run, cfg, s, rows, served, epoch):
    items = s["by_kind"]
    series, at, angle = Report(run).series(), items["at_threshold"], items["angle"]
    rows_of = lambda classes: table([["종류", "정답", "AP50", "AP50-95"], *[[c, v["n"], v["AP50"], v["AP50-95"]] for c, v in classes.items()]])
    tiles = [(f"{items['box']['mAP50-95']:.3f}", "mAP50-95"), (f"{items['box']['mAP50']:.3f}", "mAP50"), (f"{at['precision']:.0%}", "정밀도"), (f"{at['recall']:.0%}", "재현율"),
             ("–" if angle["median"] is None else f"{angle['median']:.1f}°", "긴 축 오차 가운데"), (str(at["false_on_gripper"]), "그리퍼를 물건으로")]
    parts = [f"<h1>{html.escape(cfg.name)}: {epoch} 에폭</h1><div class='tiles'>" + "".join(f"<div><b>{v}</b><span>{k}</span></div>" for v, k in tiles) + "</div>",
             f"<p>val {s['images']} 장의 물품 {items['truths']} 개를 can · pet · paper 셋으로 모아 잰 값: 미션과 검출 앱은 찌그러짐 (crushed) · 맛을 쓰지 않는다. 정밀도 · 재현율은 문턱 0.4 · IoU 0.5 · 종류까지 맞아야</p>",
             "<h2>물품 셋</h2>" + rows_of(items["classes"]),
             "<div class='grid'>" + "".join(chart(tag, series[tag], name) for tag, name in MAIN.items() if tag in series) + "</div>",
             "<h2>어려운 물품의 재현율</h2>" + table([["묶음", "정답", "재현율"], *[[k, v["n"], "–" if v["recall"] is None else v["recall"]] for k, v in items["slices"].items()]]),
             f"<h2>17 종류로 나누면</h2><p>수거함 · 박스 · 태그까지, 찌그러짐 · 맛도 맞아야. 정답 {s['truths']} · mAP50 {s['box']['mAP50']:.3f} · mAP50-95 {s['box']['mAP50-95']:.3f} (가장 나은 에폭은 이것으로 고른다)</p>" + rows_of(s["classes"]),
             "<h2>본 것</h2><p>녹색 = 정답 · 주황 = 우리 답</p>" + picture(rows, served),
             "<details><summary>나머지 기록</summary><div class='grid'>" + "".join(chart(t, p) for t, p in sorted(series.items()) if t not in MAIN) + "</div></details>",
             f"<details><summary>설정</summary><pre>{html.escape((run / 'params/detector.yaml').read_text(encoding='utf-8').replace(str(Path.home()), '~'))}</pre></details>"]
    (run / "report.html").write_text(f"<!doctype html><html lang='ko'><meta charset='utf-8'><meta name='viewport' content='width=device-width'><title>{html.escape(cfg.name)}</title><style>{STYLE}</style><body><main class='viz-root'>{''.join(parts)}</main><script>{SCRIPT}</script></body></html>", encoding="utf-8")
