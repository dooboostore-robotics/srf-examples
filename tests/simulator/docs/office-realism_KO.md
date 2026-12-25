[English](office-realism.md) · 한국어

# 사무실이 진짜 같은지 보는 목록

진짜 열린 사무실에 무엇이 있는지를 사무실 설계 기준과 건축 시각화의 관행에서 모으고,
`libs/srf-simulator` 의 사무실 월드 (`OfficeWorld`, `CoworkingWorld`, `srf_simulator/objects/` 의
물건들) 가 어디까지 담았는지 적는다. `tests/simulator` 가 그 안에서 로봇을 돌린다. 물건을 더하거나 살펴볼 때 쓴다.

## 출처

- 사무실 설계 기준: [Nike open workspace](https://gps.standards.nike.com/corporate-offices-and-distribution-centers/space-types/open-workspace),
  [Red Hat assigned workstation](https://workyourway.redhat.com/en/workplace/space-types/workstation-assigned.html),
  [UCOP leadership office layouts](https://www.ucop.edu/building-administrative-services/_files/standard-leadership-office-layouts.pdf),
  [sftool green workspace](https://sftool.gov/explore/green-workspace/61)
- 건축 시각화의 관행: [Poliigon, 7 tips](https://blog.poliigon.com/blog/7-tips-to-improve-architectural-visualizations),
  [Chaos, interior renderings](https://www.chaos.com/blog/top-10-tips-for-creating-wow-factor-interior-design-renderings),
  [D5, detailing](https://www.d5render.com/posts/detailing-architectural-rendering),
  [CGarchitect, 15 tips](https://www.cgarchitect.com/features/articles/6ae07fc2-photorealistic-architectural-rendering-15-tips-to-follow)
- 닿은 곳의 그림자 / ambient occlusion: [GPU Gems 3, ch. 12](https://developer.nvidia.com/gpugems/GPUGems3/gpugems3_ch12.html),
  [Ambient occlusion (Wikipedia)](https://www.wikipedia.org/wiki/Ambient_occlusion)
- 코워킹 배치에 참고한 사진: Vecteezy "busy coworking office space"
  (라이선스가 다시 나눠 주는 것을 금한다. 저장소 밖에 두고 눈으로만 참고했다)

## 목록

| 진짜 사무실 | 참고 | 상태 |
|---|---|---|
| 줄지어 놓인 책상, 휘어진 묶음도 조금 | | 있음 |
| 인체공학 의자 (다섯 갈래 받침, 바퀴, 휜 등받이, 팔걸이) | | 있음 |
| 모니터 두 대, 흔히 높이를 바꾸는 모니터 암 위에 | | 할 일: 모니터 암 |
| 소리를 막는 책상 칸막이 (마주 보는 책상 사이의 가림판) | | 일부: 책상 옆에 바닥부터 선 칸막이 (`OfficeWorld`). 할 일: 책상 위의 가림판 |
| 책상 트레이나 기둥 속에 감춘 전선, 책상 4 개쯤마다 바닥 콘센트 | 늘어진 전선이 조금 있는 편이 진짜 같다 | 있음: 바닥 콘센트와 늘어진 전선 (`CoworkingWorld`), 책상 절반쯤의 아래에 트레이 (seed) |
| 벽의 배선함 / 콘센트 | | 할 일: 벽 콘센트, 스위치 |
| 격자에 얹은 밝은 흡음 천장판, 천장에서 18 in 이상 내려 매단 조명 | | 있음 |
| 스프링클러, 연기 감지기, 비상구 표지, 스피커, 환기구 | | 있음 |
| 벽 · 기둥 · 문마다 걸레받이 / 몰딩 | 몰딩이 빠지면 장면이 가짜 같다 | 있음, 기둥 몇은 빼고 (seed) |
| 틀과 손잡이가 있는 문 | | 있음 (경첩으로 움직인다, 물리) |
| 화분, 개인 물건, 종이, 머그잔 | 아무렇게나가 아니라 까닭 있게 | 있음 |

## 그리는 규칙

- 빛이 먼저다: 천장의 점 조명, 창의 햇빛, 하늘과 땅의 둘레 빛. 빛이 오는 곳은 앞뒤가 맞아야 한다.
- 면이 닿는 곳마다 그림자가 있어야 한다 (가구 아래 바닥, 벽 밑, 기둥 밑). 없으면 물건이 오려 붙인 것처럼 보인다.
- 모든 면에 텍스처가 있다 (색 + normal + 거칠기). 한 가지 색으로 칠한 부분은 없다.
- 타일이 되풀이되는 것이 보이지 않게 한다: 물건마다 텍스처의 자리와 회전을 바꾼다 (seed).
- 닳은 흔적은 모서리부터 (이 빠짐, 긁힘, 벗겨진 칠), 가볍게. 지나치면 더러워 보인다.
- 완벽하게 줄이 맞는 것은 없다: 자리와 각도가 조금씩 어긋나고 (월드 seed), 물건은 기울고 서랍은 조금 열려 있다.
