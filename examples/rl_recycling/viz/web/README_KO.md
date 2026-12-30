[English](README.md) · 한국어

# rl_recycling 웹 Viz

떠 있는 rl_recycling 앱을 브라우저 하나로 보고 시킨다. `examples/recycling-ws/viz/web` 에서 왔고, VLA 화면과 상자 치우기 버튼이 없다.

```bash
./run-viz-web.sh          # 빌드하고 127.0.0.1:9700 의 앱에 붙는다 → http://localhost:8080/
SERVER=127.0.0.1:9750 WEB_PORT=8095 ./run-viz-web.sh
./stop-viz-web.sh
```

이 PC 에서만 열린다. 다른 기기에서도 보려면 `--bind 0.0.0.0` 을 준다 (터미널에 나온 PIN 을 넣는다). 로봇이 목록의 App 만 받으면 `--secret-key-file FILE --server-public-key KEY` 를 준다.

앱은 `--relay` 로 띄운다. object-detector 도 앱에 붙는 프로그램이라, 앱이 넘겨주지 않으면 검출 서버 패널이 "소식 없음" 이다.

## 이 폴더의 화면

| 화면 | 파일 | 보이는 것 | 어디서 오나 |
|---|---|---|---|
| 학습 정책 (RL) 패널 | `Policy.ts` | 지금 정책이 모는지 기본 컨트롤러 (RPP) 가 모는지, 주행 모델 이름, 넘겨준 횟수와 까닭, 집기 상태, 켜고 끄는 버튼 둘 | `diagnostics` 의 `rl_controller_server: …` · `rl_pick: …`, 파라미터 `FollowPath.policy_folder` |
| 검출 서버 패널 | `Detection.ts` | 검출 앱이 붙었는지, 서버가 살았는지, 쓰는 모델, 검출 속도 | `object_detector/status` (3 초마다) |
| 분리수거 패널 | `Recycle.ts` | 시작 · 중지, 지금 단계, 막혀 기다리는지 | `recycle/status` |
| 미션 패널 · 미션-마커 탭 | `Skills.ts` · `MissionMap.ts` | 스킬 상태 · 실행, 회수통 · 셀 · 탐색 점 찍기 | `skills/status` · 지도 마커 |

패널은 `front/` 안의 TypeScript (SWC) 입니다. `index.ts` 가 화면에 붙이고 `build.mjs` 가 `artifacts/viz/web/rl_recycling.js` 하나로 묶습니다. 뷰어는 이 파일만 읽습니다. 고칠 때는 `.js` 가 아니라 `.ts` 를 고칩니다. 소스가 바뀌면 뷰어 빌드가 `build.mjs` 를 돌립니다.

나머지 패널 (지도 · SLAM · Navigation · MoveIt · Manipulator · Teleop · Diagnostics · 드라이버 …) 은 각 라이브러리의 `viz/` 가 준다.

- 켜고 끄기는 `rl_controller_server` 의 `FollowPath.enable` 과 `rl_pick` 의 `enable` 을 바꾼다. 앱을 다시 켜면 설정 파일의 값으로 돌아간다.
- 버튼 글은 누른 것이 아니라 로봇이 알려 준 상태를 따른다.
- 넘겨준 횟수의 "틱" 은 기본 컨트롤러가 대신 몬 제어 주기의 수, "번" 은 정책에서 넘어간 횟수다.
- 미션-마커 탭에서 끈 층은 주소의 `mission_layers` 에 남는다.
