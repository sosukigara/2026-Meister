// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_ONNX_SESSION_HPP_
#define MEISTER_VISION_ONNX_SESSION_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace umeonigiri_vision {

// Single-input (static 4D), single-output ONNX Runtime session.
class OnnxSession {
 public:
  OnnxSession(const std::string& model_path, int intra_op_threads);

  const std::vector<int64_t>& input_shape() const { return input_shape_; }
  const std::vector<int64_t>& output_shape() const { return output_shape_; }

  // Zero-copy inference from input_data into reusable output buffer;
  // input_count must match input_shape() product.
  void RunInto(const float* input_data, std::size_t input_count,
               std::vector<float>& output) const;

 private:
  struct Impl;
  std::vector<int64_t> input_shape_;
  std::vector<int64_t> output_shape_;
  std::string input_name_;
  std::string output_name_;
  std::shared_ptr<Impl> impl_;
};

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_ONNX_SESSION_HPP_
