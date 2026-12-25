#!/usr/bin/env bash
# with-stacks.sh 앱 인자…: 앱을 gdb 아래에서 돌린다. TERM 을 받고 6 초 안에 안 꺼지면 스레드마다 스택을 로그에 남기고 끈다 (꺼진 뒤에 남는 것이 없어 까닭을 못 찾았다)
#   gdb 가 띄워야 한다: ptrace_scope 1 (Ubuntu 기본) 에서는 이미 도는 남의 앱을 볼 수 없다
command -v gdb > /dev/null || exec "$@"
gdb -q -batch -ex 'set pagination off' -ex 'set debuginfod enabled off' -ex 'set print thread-events off' -ex 'handle SIGTERM SIGINT nostop noprint pass' -ex 'handle SIGPIPE nostop noprint pass' \
  -ex 'handle SIGUSR1 stop nopass' -ex run -ex 'thread apply all bt 30' -ex kill --args "$@" &
gdb=$!
stop() {
  app="$(pgrep -P "$gdb" | head -n 1)"
  [ -n "$app" ] || { kill "$gdb"; exit 143; }
  kill -TERM "$app"
  for _ in $(seq 60); do kill -0 "$app" 2> /dev/null || { wait "$gdb"; exit 0; }; sleep 0.1; done
  echo "안 꺼져서 스택을 남긴다"
  kill -USR1 "$app"
  for _ in $(seq 30); do kill -0 "$gdb" 2> /dev/null || break; sleep 0.1; done
  kill -KILL "$app" "$gdb" 2> /dev/null
  exit 1
}
trap stop TERM INT
wait "$gdb"
