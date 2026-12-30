#pragma once

#include <array>
#include <string>
#include <onnxruntime_cxx_api.h>

using Observation = std::array<float, 47>;
using Action = std::array<float, 12>;

class Policy {
public:
    explicit Policy(const std::string& path);
    Action predict(Observation obs);

private:
    Ort::Env env_;
    Ort::Session session_{nullptr};
    Ort::MemoryInfo cpu_;
};
