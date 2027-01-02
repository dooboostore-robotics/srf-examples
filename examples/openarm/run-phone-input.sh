#!/usr/bin/env bash
# 휴대폰 브라우저의 센서를 시뮬레이터의 openarm 으로: 시뮬레이터와 웹 화면을 HTTPS 로 같이 켜고, 휴대폰으로 열 주소를 찍는다. Ctrl-C 로 둘 다 꺼진다.
#   PORT=9020 (시뮬레이터)   WEB_PORT=8443 (화면)   BIND=0.0.0.0 (127.0.0.1: 이 컴퓨터에서만)   CERTIFICATE=~/.srf/https (인증서 폴더, 없으면 만든다)
#   --headless: 시뮬레이션 창 없이
#   시뮬레이터만 켠다: 진짜 팔 · CAN 에는 붙지 않는다. 로봇의 몸은 ROS 2 에 깔린 openarm_description 에서 읽는다 (make-config.sh)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
port="${PORT:-9020}" web_port="${WEB_PORT:-8443}" bind="${BIND:-0.0.0.0}" certificate="${CERTIFICATE:-$HOME/.srf/https}"
listens() { (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null; }

for each in "$port" "$web_port"; do
  if listens "$each"; then
    echo "[run-phone-input] 포트 $each 를 이미 다른 프로그램이 쓰고 있습니다. 그것을 끄거나 PORT=… WEB_PORT=… 로 다른 포트를 주세요" >&2
    exit 1
  fi
done

"$here/build.sh" simulator
"$here/build.sh" viz-web
if [ ! -e "$certificate" ]; then  # 한 번만. 새로 만들면 휴대폰에도 새로 깔아야 한다
  mkdir -p "$(dirname "$certificate")"
  "$here/build/viz_web" --make-certificate "$certificate" > /dev/null  # 지문과 받을 주소는 아래에서 화면 (viz_web) 이 켜지며 보인다
  echo "[run-phone-input] 이 컴퓨터의 인증서를 만들었습니다: $certificate"
fi
config() {  # <만들 파일> [simulator]
  "$here/make-config.sh" "$1.all" "${@:2}"
  sed 's#configs/phones.yaml#configs/phones_none.yaml#' "$1.all" > "$1"
  rm "$1.all"
}
config "$here/artifacts/phone_input_simulator.yaml" simulator
config "$here/artifacts/phone_input_viz_web.yaml"

log="$here/artifacts/phone_input.log"
pids=()
stop() {
  trap - EXIT INT TERM
  for signal in INT KILL; do  # 5 초 안에 스스로 꺼지지 않으면 강제로
    for pid in ${pids[@]+"${pids[@]}"}; do kill -s "$signal" "$pid" 2>/dev/null || true; done
    for _ in $(seq 1 50); do
      alive || { echo "[run-phone-input] 모두 껐습니다"; return; }
      sleep 0.1
    done
  done
}
alive() { for pid in ${pids[@]+"${pids[@]}"}; do kill -0 "$pid" 2>/dev/null && return 0; done; return 1; }
all_alive() { for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null || return 1; done; }
wait_for() {  # <포트>: 열릴 때까지. 프로그램이 먼저 꺼지면 까닭을 보인다
  until listens "$1"; do
    all_alive || { tail -n 20 "$log" >&2; echo "[run-phone-input] 켜지 못했습니다 (전체: $log)" >&2; exit 1; }
    sleep 0.2
  done
}
trap stop EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$here/build/simulator" --config "$here/artifacts/phone_input_simulator.yaml" --world "$here/configs/simulator/worlds/stand.yaml" --port "$port" "$@" > "$log" 2>&1 &
pids+=($!)
wait_for "$port"
"$here/build/viz_web" --config "$here/artifacts/phone_input_viz_web.yaml" --server "127.0.0.1:$port" --port "$web_port" --bind "$bind" --https "$certificate" >> "$log" 2>&1 &
pids+=($!)
wait_for "$web_port"

name="$(hostname | tr '[:upper:]' '[:lower:]')"
address="https://${name%.local}.local:$web_port"
cat <<TEXT

휴대폰에서 처음 한 번: 위의 …/certificate 를 Safari 로 열어 인증서를 받고
  설정 › 일반 › VPN 및 기기 관리 에서 지문을 보고 설치, 설정 › 일반 › 정보 › 인증서 신뢰 설정 에서 켜기
그다음부터:
  $address/?view=input&prefix=phone_left&left=0&right=0
  위의 PIN 여섯 자리를 넣고, 오른쪽 위에서 openarm 을 골랐는지 보고, "입력하기"
안 열리면: 같은 와이파이인지, 방화벽이 TCP $web_port 를 막는지 본다 (ufw: sudo ufw allow from <내 네트워크, 예 192.168.0.0/24> to any port $web_port proto tcp)
로그: $log      끄기: Ctrl-C

TEXT
while all_alive; do sleep 0.5; done
echo "[run-phone-input] 프로그램 하나가 꺼져 나머지도 끕니다 (까닭: $log)" >&2
exit 1
