#!/usr/bin/env bash
# 열쇠를 만들고 configs/ 의 열쇠 자리 (@이름@) 를 채워 secrets/ 에 쓴다. 이미 있는 열쇠는 그대로 둔다 (실행 스크립트가 먼저 부른다)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
srf="$here/build/srf/srf"
mkdir -p "$here/secrets"; chmod 700 "$here/secrets"
fill=()
for who in leader1 leader2 drone viz; do
  [ -f "$here/secrets/$who.key" ] || "$srf" key new "$here/secrets/$who.key" > /dev/null
  fill+=(-e "s|@$who@|$("$srf" key show "$here/secrets/$who.key")|g")
done
for file in leader1 leader2 squad1 squad2 viz; do sed "${fill[@]}" "$here/configs/$file.yaml" > "$here/secrets/$file.yaml"; done
