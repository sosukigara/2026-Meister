// SPDX-License-Identifier: MIT
#include "umeonigiri_vision/hand_landmark_detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <numeric>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include "umeonigiri_vision/letterbox.hpp"
#include "umeonigiri_vision/onnx_session.hpp"

namespace umeonigiri_vision {
namespace {

inline constexpr char kSourceDir[] = MEISTER_VISION_SOURCE_DIR;

std::vector<std::string> HandCandidatePaths() {
  std::vector<std::string> out;
  if (const char* env = std::getenv(kHandModelEnvVar);
      env != nullptr && *env != '\0') {
    out.emplace_back(env);
  }
  try {
    out.push_back(ament_index_cpp::get_package_share_directory(
                      "umeonigiri_vision") +
                  "/models/" + kHandModelFile);
  } catch (const std::exception&) {
    // Package share directory may not exist when running uninstalled tests.
  }
  out.push_back(std::string(kSourceDir) + "/models/" + kHandModelFile);
  return out;
}

}  // namespace

TensorLayout ProbeLayout(const std::vector<int64_t>& shape, int* input_size) {
  if (input_size == nullptr) {
    throw std::invalid_argument("input_size が null です");
  }
  const auto static_dims = [&shape](size_t i) { return shape[i] > 0; };
  if (shape.size() != 4 || shape[0] != 1 || !static_dims(1) || !static_dims(2) ||
      !static_dims(3)) {
    throw std::runtime_error(
        "未対応の入力形状。静的 4 次元 (batch=1) でチャンネル次元が 3 の正方形モデル"
        "（NHWC (1,S,S,3) / NCHW (1,3,S,S)）のみ受け付けます。");
  }
  if (shape[3] == 3 && shape[1] == shape[2]) {
    *input_size = static_cast<int>(shape[1]);
    return TensorLayout::kNhwc;
  }
  if (shape[1] == 3 && shape[2] == shape[3]) {
    *input_size = static_cast<int>(shape[2]);
    return TensorLayout::kNchw;
  }
  throw std::runtime_error(
      "未対応の入力形状。正方形かつチャンネル次元が 3 でなければ受け付けません。");
}

std::optional<HandLandmarks> DecodeHandLandmarks(const std::vector<float>& output,
                                                 int num_landmarks,
                                                 int input_size, double ratio,
                                                 int pad_w, int pad_h,
                                                 int image_width,
                                                 int image_height,
                                                 float score_threshold) {
  if (num_landmarks <= 0) {
    throw std::invalid_argument("num_landmarks は正である必要があります");
  }
  if (input_size <= 0) {
    throw std::invalid_argument("input_size は正である必要があります");
  }
  if (image_width <= 0 || image_height <= 0) {
    throw std::invalid_argument("画像サイズが 0 以下です");
  }
  const size_t expected =
      static_cast<size_t>(num_landmarks) * 3;
  if (output.size() != expected) {
    throw std::runtime_error("未対応の出力要素数（期待 " +
                             std::to_string(expected) + ", 実際 " +
                             std::to_string(output.size()) +
                             "）。[x, y, score] を landmark ごとに並べた形のみ対応");
  }

  // Use min landmark score as overall confidence so a single failed keypoint is not masked.
  float confidence = 1.0f;
  for (int k = 0; k < num_landmarks; ++k) {
    const float s = output[static_cast<size_t>(k) * 3 + 2];
    if (!std::isfinite(s)) {
      return std::nullopt;
    }
    confidence = std::min(confidence, s);
  }
  if (!std::isfinite(score_threshold) || confidence < score_threshold) {
    return std::nullopt;
  }
  if (!(ratio > 0.0) || !std::isfinite(ratio)) {
    throw std::invalid_argument("letterbox の縮尺が 0 以下または非有限です");
  }

  HandLandmarks out;
  out.confidence = confidence;
  out.landmarks.reserve(static_cast<size_t>(num_landmarks));
  const double inv_ratio = 1.0 / ratio;
  const double max_w = static_cast<double>(image_width);
  const double max_h = static_cast<double>(image_height);
  for (int k = 0; k < num_landmarks; ++k) {
    const size_t base = static_cast<size_t>(k) * 3;
    const double raw_x = output[base + 0];
    const double raw_y = output[base + 1];
    if (!std::isfinite(raw_x) || !std::isfinite(raw_y)) {
      return std::nullopt;
    }
    const double x = (raw_x * input_size - pad_w) * inv_ratio;
    const double y = (raw_y * input_size - pad_h) * inv_ratio;
    if (!std::isfinite(x) || !std::isfinite(y)) {
      return std::nullopt;
    }
    out.landmarks.emplace_back(
        static_cast<float>(std::clamp(x, 0.0, max_w)),
        static_cast<float>(std::clamp(y, 0.0, max_h)));
  }
  return out;
}

HandLandmarkDetector::HandLandmarkDetector(const std::string& model_path,
                                           float score_threshold,
                                           int num_landmarks,
                                           int intra_op_threads)
    : model_path_(model_path.empty() ? ResolveHandModelPath() : model_path),
      score_threshold_(score_threshold),
      num_landmarks_(num_landmarks) {
  if (!std::filesystem::exists(model_path_)) {
    std::string tried;
    for (const std::string& p : HandCandidatePaths()) {
      tried += "\n  - " + p;
    }
    throw std::runtime_error(
        "手 keypoint モデルが見つかりません: " + model_path_ +
        "\n探索したパス:" + tried + "\n配置方法は 3 つ: パラメータ "
        "model_path / 環境変数 MEISTER_VISION_HAND_MODEL / models/" +
        kHandModelFile +
        "\nyolov8n.onnx は COCO 80 クラスで手 keypoint を出さないため、"
        "このノードには別のモデルが必要です。");
  }

  if (num_landmarks_ <= 0) {
    throw std::invalid_argument("num_landmarks は正である必要があります");
  }
  session_ = std::make_shared<OnnxSession>(model_path_, intra_op_threads);
  layout_ = ProbeLayout(session_->input_shape(), &input_size_);
  const auto& out_shape = session_->output_shape();
  const int64_t out_elems = std::accumulate(
      out_shape.begin(), out_shape.end(), int64_t{1}, std::multiplies<int64_t>());
  if (out_elems != static_cast<int64_t>(num_landmarks_) * 3) {
    throw std::runtime_error(
        "手 keypoint モデルの出力要素数が num_landmarks * 3 と一致しません");
  }
}

std::optional<HandLandmarks> HandLandmarkDetector::Detect(
    const cv::Mat& image_bgr) const {
  if (image_bgr.empty() || image_bgr.dims != 2 || image_bgr.type() != CV_8UC3) {
    throw std::invalid_argument("入力画像は (H, W, 3) の CV_8UC3 BGR 画像が必要です");
  }

  thread_local cv::Mat letterbox_canvas;
  thread_local cv::Mat blob_or_rgb;
  thread_local std::vector<float> output_buf;

  const LetterboxResult lb =
      LetterboxInto(image_bgr, letterbox_canvas, input_size_, kYoloPadColor);

  // Model expects RGB input.
  if (layout_ == TensorLayout::kNchw) {
    cv::dnn::blobFromImage(lb.padded, blob_or_rgb, 1.0 / 255.0,
                           cv::Size(input_size_, input_size_), cv::Scalar(),
                           /*swapRB=*/true, /*crop=*/false, CV_32F);
    session_->RunInto(blob_or_rgb.ptr<float>(), blob_or_rgb.total(), output_buf);
  } else {
    cv::cvtColor(lb.padded, blob_or_rgb, cv::COLOR_BGR2RGB);
    blob_or_rgb.convertTo(blob_or_rgb, CV_32F, 1.0 / 255.0);
    session_->RunInto(blob_or_rgb.ptr<float>(),
                      blob_or_rgb.total() * blob_or_rgb.channels(), output_buf);
  }

  return DecodeHandLandmarks(output_buf, num_landmarks_, input_size_,
                             lb.ratio, lb.pad_w, lb.pad_h, image_bgr.cols,
                             image_bgr.rows, score_threshold_);
}

std::string ResolveHandModelPath() {
  for (const std::string& p : HandCandidatePaths()) {
    if (std::filesystem::exists(p)) {
      return p;
    }
  }
  return HandCandidatePaths().back();
}

}  // namespace umeonigiri_vision
