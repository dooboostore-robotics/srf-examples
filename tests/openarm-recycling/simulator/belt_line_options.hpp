#pragma once
// 벨트 줄을 켤 때 고르는 것
#include <cstdint>
#include <string>

namespace openarm_recycling {

struct BeltLineOptions {
  std::string world_file;
  std::string layout;  // 월드 파일의 one_of 의 이름. 비면 적힌 그대로
  std::uint32_t seed = 1;
  std::string host = "127.0.0.1";
  int port = 9000;  // 첫 로봇의 문. 다음 로봇은 +1
  std::string detector;  // 검출 서버의 주소 (http://…/detect/<모델>). 비면 물건의 종류도 시뮬레이터가 아는 것
  std::string policy;  // 배운 정책 (policy.onnx). 비면 규칙으로 집는다
  std::string record;  // 걸음마다 적을 파일 (LineRecorder). 비면 안 적는다
};

}  // namespace openarm_recycling
