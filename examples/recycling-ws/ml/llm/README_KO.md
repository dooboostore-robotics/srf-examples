[English](README.md) · 한국어

# ml/llm — Ollama 관문 (학습 없음)

**목표**: 로봇이 PC 의 언어 모델 (Ollama) 과 이야기할 때 Ollama 에 바로 붙지 않고 관문 하나를 거친다.
그러면 ① 모델은 PC 쪽에서 한 번만 고르고, ② 묻고 답한 것이 로그 하나에 모이고, ③ 나중에 문서 찾기 (RAG) 같은 것을 끼울 자리가 생긴다.
배우는 모델은 없다 — 이 폴더에는 문서만 있고 코드는 `tools/llm_server.py` 다.

**지금 엔진은 LLM 을 부르지 않는다** (엔진 · viz · 시험 어디에도 `:8767` · `/api/chat` 호출이 없다). 서버는 따로 켜 볼 수 있다.
큰 상용 모델에 묻는 길은 따로 있다: `tools/cloude` 의 `POST /<provider>/llm` ([tools/cloude/README.md](../../tools/cloude/README_KO.md)).

## 켜기 · 끄기

```bash
ollama pull gemma3:4b                 # PC 의 Ollama (기본 http://127.0.0.1:11434)
./run-llm-server.sh                   # :8767, tools/.venv — 끄기 ./stop-llm-server.sh, 상태 ./status-ai-servers.sh llm
```

| 환경 변수 | 기본 | 뜻 |
|---|---|---|
| `SRF_RECYCLING_WS_LLM_MODEL` | `gemma3:4b` | 켤 때의 모델 |
| `SRF_RECYCLING_WS_OLLAMA_BACKEND` | `http://127.0.0.1:11434` | Ollama 주소 |
| `SRF_RECYCLING_WS_LLM_NUM_CTX` | 8192 | 요청에 `options.num_ctx` 가 없으면 넣는다 |
| `SRF_RECYCLING_WS_LLM_NUM_GPU` | (없음) | 있으면 `options.num_gpu` 로 보낸다 — 0 이면 GPU 를 안 쓴다 (다른 서버와 GPU 메모리를 나눠 쓸 때) |

## 길

| 길 | 하는 일 |
|---|---|
| `GET /health` | `{"ok", "service": "srf-llm-gateway", "model", "backend", "backend_ok", "backend_error", "rag"}` |
| `GET /models` · `POST /model {"name"}` · `GET /` | Ollama 에 받아 둔 모델 목록 · 모든 요청에 쓸 모델 바꾸기 · 고르는 페이지 |
| `GET /api/tags` | 관문이 고른 모델 **하나만** 보여 준다 (로봇이 모델을 고를 수 없게) |
| `POST /api/chat` | Ollama 의 `/api/chat` 을 그대로 넘긴다. 요청의 `model` 은 무시하고 관문의 모델로 바꾼다 |
| `POST /rag/query` | 아직 없다 (501). 끼울 자리는 `rag_context()` |

로그: `artifacts/logs/llm_server.log` (`tools/server_log.py` 의 한 줄 꼴, 메시지 전체).
