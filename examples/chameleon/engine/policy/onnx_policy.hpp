#pragma once
// A learned network (policy.onnx), run with ONNX Runtime on the CPU: [1, inputs] → [1, outputs]. Built without ONNX Runtime, load() says so and nothing that is learned can be chosen
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace Ort {
struct Session;
}

namespace chameleon {

class OnnxPolicy {
 public:
  void load(const std::string& path);  // throws std::runtime_error, and keeps what it had
  [[nodiscard]] bool loaded() const { return session_ != nullptr; }
  [[nodiscard]] std::int64_t inputs() const { return inputs_; }
  [[nodiscard]] std::int64_t outputs() const { return outputs_; }
  [[nodiscard]] std::vector<float> run(const std::vector<float>& observation) const;  // throws std::runtime_error

 private:
  std::shared_ptr<Ort::Session> session_;
  std::string input_, output_;
  std::int64_t inputs_ = 0, outputs_ = 0;
};

}  // namespace chameleon
