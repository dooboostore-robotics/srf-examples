#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <stdexcept>

#include "real/hardware/mavlink/mavlink.hpp"

namespace swarm::mavlink {
namespace {
std::uint32_t address(const std::string& host) {
  in_addr out{};
  if (inet_pton(AF_INET, host.c_str(), &out) != 1) throw std::invalid_argument("not an IPv4 address: " + host);
  return out.s_addr;
}
}  // namespace

Link::Link(const std::string& host, std::uint16_t port, std::uint8_t system, std::uint8_t component) : system_(system), component_(component) {
  sockaddr_in at{};
  at.sin_family = AF_INET, at.sin_addr.s_addr = address(host), at.sin_port = htons(port);
  fd_ = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd_ < 0 || bind(fd_, reinterpret_cast<const sockaddr*>(&at), sizeof(at)) != 0) {
    const std::string why = std::strerror(errno);
    if (fd_ >= 0) close(fd_);
    throw std::runtime_error("cannot listen on udp " + host + ":" + std::to_string(port) + ": " + why);
  }
}
Link::~Link() { close(fd_); }

void Link::aim(const std::string& host, std::uint16_t port) { to_host_ = address(host), to_port_ = htons(port); }

void Link::send(const Kind& kind, Message message) {
  if (to_port_ == 0) return;  // 아직 상대를 모른다
  message.system = system_, message.component = component_;
  const auto bytes = encode(kind, message, sequence_++);
  sockaddr_in to{};
  to.sin_family = AF_INET, to.sin_addr.s_addr = to_host_, to.sin_port = to_port_;
  (void)sendto(fd_, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr*>(&to), sizeof(to));  // 못 간 것은 다음 것이 대신한다
}

std::vector<Message> Link::receive(int timeout_ms) {
  pollfd wait{fd_, POLLIN, 0};
  std::vector<Message> out;
  while (poll(&wait, 1, timeout_ms) > 0) {
    std::array<std::uint8_t, 2048> bytes{};
    sockaddr_in from{};
    socklen_t length = sizeof(from);
    const auto size = recvfrom(fd_, bytes.data(), bytes.size(), 0, reinterpret_cast<sockaddr*>(&from), &length);
    if (size <= 0) break;
    if (to_port_ == 0) to_host_ = from.sin_addr.s_addr, to_port_ = from.sin_port;  // 처음 말한 쪽이 내 비행 컨트롤러다
    if (from.sin_addr.s_addr != to_host_ || from.sin_port != to_port_) continue;
    for (auto& message : decode(bytes.data(), static_cast<std::size_t>(size))) out.push_back(message);
    timeout_ms = 0;
  }
  return out;
}

}  // namespace swarm::mavlink
