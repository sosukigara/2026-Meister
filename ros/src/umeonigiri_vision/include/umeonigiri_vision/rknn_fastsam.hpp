#ifndef MEISTER_VISION__RKNN_FASTSAM_HPP_
#define MEISTER_VISION__RKNN_FASTSAM_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace umeonigiri_vision
{

struct FastSamBox
{
  float x0 = 0.0F;
  float y0 = 0.0F;
  float x1 = 0.0F;
  float y1 = 0.0F;
  float score = 0.0F;
};

// On-demand class-agnostic FastSAM (RKNN) segmentation for stationary arm grasping.
class RknnFastSam
{
public:
  explicit RknnFastSam(const std::string & model_path, int core_mask = 4);
  ~RknnFastSam();

  RknnFastSam(const RknnFastSam &) = delete;
  RknnFastSam & operator=(const RknnFastSam &) = delete;

  bool ok() const {return ok_;}
  int input_size() const {return input_size_;}
  int input_width() const {return input_w_;}
  int input_height() const {return input_h_;}

  // Segments best foreground mask (CV_8UC1, 0/255) overlapping roi (or image center if empty).
  bool SegmentBestMask(
    const cv::Mat & image_bgr, const cv::Rect & roi, cv::Mat & mask_out,
    float conf_thres = 0.35F);

  // Class-agnostic proposal boxes in source-image pixel coordinates (no semantic labels).
  bool DetectBoxes(
    const cv::Mat & image_bgr, float conf_thres, std::vector<FastSamBox> & boxes_out,
    float iou_thres = 0.5F);

private:
  bool Load(const std::string & model_path, int core_mask);
  bool QueryShapes();

  void * ctx_ = nullptr;
  bool ok_ = false;
  int input_size_ = 640;
  int input_w_ = 640;
  int input_h_ = 640;
  int n_output_ = 0;
  int proto_idx_ = -1;
  int proto_c_ = 32;
  int proto_h_ = 160;
  int proto_w_ = 160;
  float proto_scale_ = 1.0F;
  int proto_zp_ = 0;
  std::vector<int8_t> input_buffer_;
  // Reusable scratch buffers to avoid per-frame heap churn during segmentation.
  cv::Mat resized_buf_;
  cv::Mat proto_logits_buf_;
  cv::Mat sub_logits_buf_;
  cv::Mat sub_mask_buf_;
  std::vector<float> weights_buf_;
  std::vector<float> scaled_w_buf_;
};

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__RKNN_FASTSAM_HPP_
