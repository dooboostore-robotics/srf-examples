#pragma once

#include <unistd.h>

#include <cstdlib>
#include <string>

namespace points_map_surface {

// 로봇 이름 = 앱 이름 (viz 가 이 이름으로 로봇을 가려 구독 · 명령한다): 인자 > $SRF_ROBOT_NAME > $HOSTNAME > gethostname()
//   $HOSTNAME 은 bash 변수라 자식 프로세스에는 export 해야 넘어간다 (로봇의 run.sh 가 한다) — 못 읽으면 gethostname() 이 같은 값을 준다
inline std::string robot_name(const std::string& flag = {}) {
  if (!flag.empty()) return flag;
  for (const char* key : {"SRF_ROBOT_NAME", "HOSTNAME"}) {
    if (const char* value = std::getenv(key); value != nullptr && *value != '\0') return value;
  }
  char host[256]{};
  return ::gethostname(host, sizeof(host) - 1) == 0 && host[0] != '\0' ? std::string(host) : std::string("robot");
}

}  // namespace points_map_surface
