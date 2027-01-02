#include "engine/policy/onnx_policy.hpp"

#include <stdexcept>
#include <utility>

#ifdef CHAMELEON_HAS_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif

namespace chameleon {

#ifdef CHAMELEON_HAS_ONNXRUNTIME

void OnnxPolicy::load(const std::string& path) {
  static Ort::Env& environment = *new Ort::Env(ORT_LOGGING_LEVEL_WARNING, "chameleon");  // never deleted: a session may live as long as the program
  Ort::SessionOptions options;
  options.SetIntraOpNumThreads(1);  // small, and beside the loop of the motors
  auto session = std::make_shared<Ort::Session>(environment, path.c_str(), options);
  if (session->GetInputCount() != 1 || session->GetOutputCount() != 1) throw std::runtime_error(path + ": it must have one input and one output");
  const auto in = session->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape(), out = session->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
  if (in.size() != 2 || out.size() != 2 || in[1] <= 0 || out[1] <= 0) throw std::runtime_error(path + ": input and output must be [1, n]");
  Ort::AllocatorWithDefaultOptions allocator;
  input_ = session->GetInputNameAllocated(0, allocator).get(), output_ = session->GetOutputNameAllocated(0, allocator).get();
  inputs_ = in[1], outputs_ = out[1], session_ = std::move(session);
}

std::vector<float> OnnxPolicy::run(const std::vector<float>& observation) const {
  if (!session_ || static_cast<std::int64_t>(observation.size()) != inputs_) throw std::runtime_error("the policy is not loaded, or takes " + std::to_string(inputs_) + " values and not " + std::to_string(observation.size()));
  const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  const std::int64_t shape[]{1, inputs_};
  const auto input = Ort::Value::CreateTensor<float>(memory, const_cast<float*>(observation.data()), observation.size(), shape, 2);
  const char *in = input_.c_str(), *out = output_.c_str();
  const auto answer = session_->Run(Ort::RunOptions{nullptr}, &in, &input, 1, &out, 1);
  const float* first = answer[0].GetTensorData<float>();
  return {first, first + outputs_};
}

#else

void OnnxPolicy::load(const std::string&) { throw std::runtime_error("built without ONNX Runtime"); }
std::vector<float> OnnxPolicy::run(const std::vector<float>&) const { throw std::runtime_error("built without ONNX Runtime"); }

#endif

}  // namespace chameleon
