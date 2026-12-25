#!/usr/bin/env bash
# 라벨러 = data-studio (libs/data-studio 하위 모듈). 이 앱의 클래스 · 세션 · 데이터셋 · 검출 서버를 넘긴다.
#
#   ./data-maker/run-labeler.sh               # → http://127.0.0.1:7860/labeler
#   ./data-maker/run-labeler.sh --port 7861   # 다른 data-studio serve 옵션도 그대로 넘어간다
#   DETECT_URL=http://pa200:8768 ./data-maker/run-labeler.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
studio="$ws/../../libs/data-studio"
[ -x "$studio/run.sh" ] || { echo "[labeler] data-studio 가 없다: git submodule update --init libs/data-studio" >&2; exit 1; }
cd "$ws"
mkdir -p artifacts/data-maker/labeling
classes=artifacts/data-maker/labeler-classes.json
# 클래스의 원천은 ml/detector/train.py 의 CLASSES 하나. 모델 단어 → 클래스 별칭은 data-maker/labeler-aliases.json.
python3 - ml/detector/train.py data-maker/labeler-aliases.json "$classes" <<'PY'
import ast, json, sys
train, aliases, out = sys.argv[1:]
tree = ast.parse(open(train, encoding="utf-8").read())
classes = next(ast.literal_eval(n.value) for n in tree.body
               if isinstance(n, ast.Assign) and any(getattr(t, "id", "") == "CLASSES" for t in n.targets))
with open(out, "w", encoding="utf-8") as f:
    json.dump({"classes": classes, "aliases": json.load(open(aliases, encoding="utf-8"))}, f, ensure_ascii=False, indent=2)
PY
export PYTHON="${PYTHON:-python3.12}"
if [ -z "${DATA_STUDIO_REUSE_SITE:-}" ] && [ -d ml/.venv ]; then   # torch · transformers 는 ml/.venv 것을 쓴다 (디스크 절약)
  export DATA_STUDIO_REUSE_SITE="$(ls -d "$ws"/ml/.venv/lib/python3*/site-packages | head -1)"
fi
exec "$studio/run.sh" \
  --sessions artifacts/data-maker/labeling \
  --import-from artifacts/data-maker/engines \
  --datasets artifacts/datasets/data-maker \
  --classes "$classes" \
  --detect-url "${DETECT_URL:-http://127.0.0.1:8768}" \
  --static-box "obstacle/gripper:0.28,0.46,1,1@/rs_color/" \
  --include "can, pet, paper, bin, tag, cardboard" --exclude "round box" \
  --prompt "aluminum can. crushed aluminum can. plastic bottle. milk carton. crushed milk carton. cardboard box. recycling bin. april tag." \
  --sam2-checkpoint artifacts/models/sam2/sam2.1_hiera_tiny.pt \
  --sam-checkpoint artifacts/models/sam/sam_vit_b_01ec64.pth \
  --train-command "ml/.venv/bin/python ml/detector/train.py --data {data} --out artifacts/ml/detector/runs/dm-{name} --epochs 40" \
  "$@"
