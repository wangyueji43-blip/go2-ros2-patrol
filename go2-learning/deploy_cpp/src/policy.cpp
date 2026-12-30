#include "policy.hpp"
#include <cstdint>

Policy::Policy(const std::string& path)
    : env_(ORT_LOGGING_LEVEL_WARNING, "go2"),
      cpu_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
      {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    session_ = Ort::Session(env_, path.c_str(), options);
}

Action Policy::predict(Observation obs) {
    Action action{};
    const std::array<int64_t, 2> input_shape{1, 47};
    const std::array<int64_t, 2> output_shape{1, 12};
    auto input = Ort::Value::CreateTensor<float>(
        cpu_, obs.data(), obs.size(), input_shape.data(), input_shape.size());
    auto output = Ort::Value::CreateTensor<float>(
        cpu_, action.data(), action.size(), output_shape.data(), output_shape.size());

    const char* inputs[] = {"obs"};
    const char* outputs[] = {"actions"};
    session_.Run(Ort::RunOptions{nullptr}, inputs, &input, 1, outputs, &output, 1);
    return action;
}

