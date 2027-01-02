// 진짜 OpenArm 을 CAN 으로 움직이는 app (openarm-srf 의 OpenArmHardware). 노드는 시뮬레이터와 같다 (engine/robot). 화면은 run-viz-web.sh
//   켜면 관절만 읽는다. 힘은 사람이 준다: ./run-lifecycle.sh set openarm activate — 두 팔이 그때 자세로 선다. deactivate 나 Ctrl-C 면 힘이 풀려 떨어진다
//   --read-only 는 activate 도 거절한다 (E-STOP 0 만은 그때도 모터에 꺼지라고 보낸다). 새 팔 · 새 배선이면 이것부터
#include <pthread.h>

#include <csignal>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <string>

#include "engine/robot.hpp"
#include "engine/teleop/phone_teleop.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "openarm_srf/hardware/openarm_hardware.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/util/args.hpp"

namespace {

int run(const srf_engine::Args& args, const sigset_t& stop) {
  const auto config = srf_engine::AppConfig::load(args.get("--config"));
  srf_engine::Context::Options options;
  options.name = options.network.name = args.get("--name", "openarm");
  options.network.host = args.get("--bind", "127.0.0.1");
  options.network.port = static_cast<std::uint16_t>(args.get("--port", 9000));
  options.network.announce = options.network.host != "127.0.0.1";  // 밖에서 못 붙는 문은 밖에 알리지 않는다
  options.packages = config.packages();
  config.add_network(options.network);
  const bool read_only = args.flag("--read-only");
  if (!args.unknown().empty()) throw std::runtime_error("unknown argument: " + args.unknown().front());
  if (!read_only && (options.network.host != "127.0.0.1" || !options.network.servers.empty()) && !options.network.security_on())
    throw std::runtime_error("not started: this App moves the arms, and --bind or network.servers without network.security lets others on the network do it. Turn network.security on in the app.yaml, or leave them out");

  const auto arms = openarm_srf::ArmsConfig::load(config);
  if (arms.simulator_only()) throw std::runtime_error("not started: this 'arms' is for the simulator (its speed limits are too high for real arms). Use configs/arms.yaml");
  const openarm_srf::ArmCheck check(arms);
  openarm_srf::CanOptions motors;
  motors.right = arms.can().right, motors.left = arms.can().left, motors.fd = arms.can().fd, motors.torque = !read_only;

  openarm_srf::OpenArmHardware device(arms.joints(), motors);
  {
    srf_engine::Context context(options);
    openarm::Robot robot(context, device, arms, check, read_only ? openarm::Robot::Start::ReadOnly : openarm::Robot::Start::Inactive);
    const openarm::PhoneTeleop phones(context, config, arms, check);
    robot.start();
    std::printf("[robot] %s:%d · right arm %s, left arm %s · %s\n", options.network.host.c_str(), args.get("--port", 9000), motors.right.c_str(), motors.left.c_str(),
                read_only ? "read only: no motor is switched on" : "no torque yet. ./run-lifecycle.sh set openarm activate gives it, at the pose the arms have. After that THEY FALL when this program ends (Ctrl-C): hold them");
    std::fflush(stdout);
    std::string told;
    constexpr timespec kEvery{1, 0};
    while (sigtimedwait(&stop, nullptr, &kEvery) < 0) {  // 빠진 케이블 · 답 없는 모터를 여기서도 말한다 (diagnostics 와 같은 글)
      const auto trouble = device.trouble();
      if (trouble == told) continue;
      std::printf("[robot] %s\n", trouble.empty() ? "all motors answer" : trouble.c_str());
      std::fflush(stdout);
      told = trouble;
    }
  }
  if (const auto left = device.trouble(); !left.empty()) std::printf("[robot] %s\n", left.c_str());
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--read-only"});
  if (args.help() || !args.value("--config")) {
    std::fprintf(stderr, "usage: robot --config configs/app.yaml [--read-only] [--name openarm] [--port 9000] [--bind 127.0.0.1]\n");
    return args.help() ? 0 : 2;
  }
  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM), sigaddset(&stop, SIGHUP), sigaddset(&stop, SIGQUIT);  // HUP: 터미널이 닫혔다. 그냥 죽으면 모터가 마지막 목표를 쥔 채 남는다
  pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // 스레드를 만들기 전에: sigtimedwait 가 받는다
  std::signal(SIGPIPE, SIG_IGN);  // "| tee" 가 먼저 끝나도 살아서 토크를 푼다
  try {
    return run(args, stop);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[robot] %s\n", error.what());
    return 1;
  }
}
