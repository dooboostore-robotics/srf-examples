[English](README.md) · 한국어

# tools/cloude — AI API 관문 (Claude · OpenCode, :8769)

**목표**: 로봇이 큰 상용 AI 에게 "이 손목 사진에서 무엇을, 어떻게 쥘까" 를 한 번 물을 수 있게 한다.
키는 PC 한 곳 (`tools/cloude/.env`) 에만 있고 로봇은 이 서버만 안다 — 그래서 키가 로봇이나 저장소로 새지 않고, 모델과 부르는 횟수를 한 곳에서 묶어 둔다.
파일: `cloude_ai_server.py` (표준 라이브러리만), `test_cloude_ai_server.py` (키도 바깥 호출도 필요 없는 시험), `.env.example`.

## 켜기 · 끄기

```bash
cp tools/cloude/.env.example tools/cloude/.env    # 키와 모델을 채운다 (.env 는 git 에 커밋하지 않는다)
./tools/run-cloude.sh                             # :8769 (SRF_RECYCLING_WS_CLOUDE_PORT), 끄기 ./tools/stop-cloude.sh
python3 tools/cloude/test_cloude_ai_server.py     # 자체 시험
```

로그: `artifacts/logs/cloude_ai_server.log` (보내고 받은 본문, base64 는 양 끝만 남긴다). 부른 기록: `artifacts/logs/cloude_usage.jsonl` (한 번에 한 줄: 때 · provider/쓰임 · 모델 · 상태 · ms · 입력/출력 토큰 · 지난 1 시간의 횟수).

## provider 와 모델

| 길에 적는 provider | 가는 곳 | 키 |
|---|---|---|
| `claude` | Anthropic Messages API (`/v1/messages`) | `ANTHROPIC_API_KEY` |
| `opencode` | OpenCode Zen — OpenAI 와 같은 꼴의 chat completions, 계정 잔액에서 낸다 | `OPENCODE_API_KEY` |
| `opencode-go` | OpenCode Go 구독 (Go 모델만; 요청마다 `x-opencode-session` 을 싣는다) | `OPENCODE_API_KEY` |

모델은 **`.env` 의 `<PROVIDER>_<USE>_MODEL` 로만** 정한다 (예: `CLAUDE_VLA_MODEL`, `OPENCODE_GO_VLA_MODEL`). 요청에 든 `model` 은 떼어 버린다 — 로봇이나 패널이 비싼 모델로 바꿀 수 없게.
비어 있으면 그 길은 503 을 준다. `.env.example` 에는 DeepSeek (`deepseek-v4-pro` · `deepseek-v4.1-flash`) 가 주석으로 있다 (그림 입력은 아직 시험하지 않았다).
**시간당 한도** `MAX_CALLS_PER_HOUR` (기본 30) — 넘으면 서버가 429 를 준다.

## 길

| 길 | 하는 일 |
|---|---|
| `GET /health` | `{"ok", "name": "cloude_ai_server", "models": {provider: {llm, vlm, vla}} (키가 있는 것만), "stats": {requests, responses, mean_ms}, "last": 마지막 호출}` — 엔진의 `vla_pilot` 이 3 s 마다 묻고, viz 의 VLA 패널에 보인다 |
| `GET /usage` | 오늘과 지난 1 시간의 횟수와 토큰 (부른 기록에서) |
| `GET /` · `GET /<provider>` | provider 마다 키가 있나 · 쓰임마다의 모델 / 그 provider 의 모델 목록 · 요청 보기 |
| `POST /<provider>/llm` | `{"prompt" 또는 "messages", "system"?, …}` → `{"ok", "model", "text", "stop_reason", "raw", "ms"}` |
| `POST /<provider>/vlm` | `{"image": base64, "media_type"?, "prompt", "system"?}` → `{"ok", "model", "text", "stop_reason", "ms"}` |
| `POST /<provider>/vla` | `{"image": base64 jpeg, "media_type", "category": can\|pet\|paper, "width", "height", "state": {…}}` → `{"ok", "model", "plan", "text", "stop_reason", "ms"}` |

`/vla` 의 `plan` 은 서버의 시스템 프롬프트 (`VLA_SYSTEM`) 가 정한 JSON 객체 하나다:
`bbox` (0~1000) · `pose` (`standing|lying`) · `xyz` (base_link, m) · `twist` (`turn_deg` ≤15, `forward_m` ≤0.06) · `joints` (`[[q1,q2,q3,q4,grip], …]` 쥐기 전 → 내려가기 → 닫기 → 들기) · `what` · `confidence` · `reason`.
프롬프트에는 팔 기구학 (URDF 값) 과 좌표계가 들어 있고, 부르는 쪽이 `state` 에 카메라 내부 값 · TF · 관절 · 목표를 채운다.
**지금 엔진은 이 길을 부르지 않는다**: 쓰던 집기 코드가 없어졌고, `pick.planner.mode: claude` 는 정해진 동작으로 집는다. 로봇이 이 관절 값을 따르게 하려면 그 범위와 바닥을 다시 확인해야 한다.
생각하는 모델은 오래 걸려서 서버의 제한 시간은 300 s 이고, opencode provider 에는 `reasoning_effort` (기본 `low`, 환경 변수 `REASONING_EFFORT`) 를 보낸다.
