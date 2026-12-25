[English](README.md) · 한국어

# viz artifacts

중앙 서버인 viz 앱 (이름이 `viz` 인 `srf_engine::App`) 의 파일이다. 엔진은 App 마다 `<artifacts 뿌리>/<앱 이름>/` 폴더를 준다. 이 ws 에서 뿌리는 `artifacts` 이고, 로봇 앱들 옆에 있다 (로봇 이름마다 폴더 하나).

| 경로 | 무엇 |
|---|---|
| `maps/arena_1216_final/` | 로봇이 붙을 때마다 나눠 주는 공유 지도 (srf 지도 폴더: `map.yaml`, `map.pgm`, `map.id`) |
| `fleet/graph.yaml` | 교통 그래프: home1..4, goal1..4, 시계 방향 일방통행 고리와 공용 구간 (mutex C, E, D, W) |
| `fleet/mission.json` | 레슨 21 의 미션 (로봇 네 대, 주문 J17..J20, 밀린 일, 속도, 인계) |
| `runs/` | 미션을 돌릴 때마다 남는 기록 (커밋하지 않는다) |

출처: 레슨 20 · 21 의 경기장 (`waffle-mpx-lyrical/lessons/20-task-allocation/arena`): `arena_1216_final.pgm`, 칸 하나 0.025 m, 원점 (−0.431, −0.782); `graph.yaml` 은 그대로 복사했다.
