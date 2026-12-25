[English](README.md) · 한국어

# robot-description

로봇 설명 (URDF · SRDF · 메시) 은 앱마다 통째로 복사해 둔다. 그 복사본이 쓸 수 있는지, 같아야 하는 것이 같은지 보는 시험.

## 흐름

```mermaid
flowchart LR
    U["앱마다<br/>URDF"] --> M["package://<br/>메시"]
    Y["app.yaml<br/>packages"] --> M
    M --> F{"파일이<br/>있나"}
    O["recycling-ws<br/>원본"] --> E{"몸이<br/>같나"}
    C["사본 셋"] --> E
```

| 시험 | 보는 것 |
|---|---|
| 메시 | 앱 7 개의 URDF 에 적힌 `package://` 메시가 그 앱의 app.yaml `packages` 로 풀리고 파일이 있나 |
| 같은 몸 | rl_recycling · multi-control-ws · points-map-surface 의 팔 로봇이 recycling-ws 의 것과 같은가: 링크 · 관절 · 한계 · 충돌 모양 · 메시 · SRDF, 손목 카메라 30° |

```bash
cd tests && ./run.sh robot_description
```

실패하면 원본에서 바뀐 것을 그 사본에 손으로 옮긴다. 공통 사실값이 틀렸으면 모든 사본을 함께 고친다.
