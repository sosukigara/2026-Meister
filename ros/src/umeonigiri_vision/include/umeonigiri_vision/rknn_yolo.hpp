#ifndef MEISTER_VISION__RKNN_YOLO_HPP_
#define MEISTER_VISION__RKNN_YOLO_HPP_

#include <array>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

namespace umeonigiri_vision
{

struct YoloBox
{
  float x0 = 0.0F;
  float y0 = 0.0F;
  float x1 = 0.0F;
  float y1 = 0.0F;
  float score = 0.0F;
  int class_id = 0;
};

class RknnYolo
{
public:
  // core_mask: 0=AUTO, 1=CORE_0, 2=CORE_1, 4=CORE_2, 7=CORE_0_1_2 (RK3588). Check ok() after construction.
  explicit RknnYolo(
    const std::string & model_path, int input_size = 640, int core_mask = 0);
  ~RknnYolo();

  RknnYolo(const RknnYolo &) = delete;
  RknnYolo & operator=(const RknnYolo &) = delete;

  bool ok() const {return ok_;}
  int input_size() const {return input_size_;}
  int input_width() const {return input_w_;}
  int input_height() const {return input_h_;}
  double last_infer_ms() const {return last_infer_ms_.load(std::memory_order_relaxed);}

  std::vector<YoloBox> Detect(const cv::Mat & image_bgr, float conf_thres, float iou_thres);

private:
  struct OutputTensor
  {
    int index = 0;
    int channels = 0;
    int height = 0;
    int width = 0;
    float scale = 0.0F;
    int zp = 0;
    bool is_float = false;  // true for FP16/FP32 or hybrid-quantized float output heads
    bool originally_quantized = false;
    // Precomputed exp(-d * scale) LUT for d = (max_raw - raw) in [0, 255] to eliminate expf() in DFL.
    std::array<float, 256> exp_diff_lut{};
  };

  bool Load(const std::string & model_path, int core_mask);
  bool QueryShapes();
  // Decodes one scale; 9-output models use score_sum for O(cells) empty-cell pruning.
  void DecodeScale(
    const OutputTensor & reg, const int8_t * reg_data,
    const OutputTensor & cls, const int8_t * cls_data,
    const OutputTensor * score_sum, const int8_t * score_sum_data,
    float logit_thres, std::vector<YoloBox> & boxes) const;
  void DecodeScaleFloat(
    const OutputTensor & reg, const float * reg_data,
    const OutputTensor & cls, const float * cls_data,
    const OutputTensor * score_sum, const float * score_sum_data,
    float logit_thres, std::vector<YoloBox> & boxes) const;

  static void Nms(std::vector<YoloBox> & boxes, float iou_thres);

  void * ctx_ = nullptr;        // Opaque rknn_context* to avoid exposing rknn_api.h in header
  void * input_mem_ = nullptr;  // rknn_tensor_mem* for DMA zero-copy input (nullptr if unsupported)
  bool ok_ = false;
  int input_size_ = 640;
  int input_w_ = 640;
  int input_h_ = 640;
  int n_output_ = 0;
  int branch_stride_ = 3;  // 3 for 9-output Rockchip zoo models, 2 for standard 6-output
  int last_pad_src_w_ = -1;
  int last_pad_src_h_ = -1;
  std::vector<OutputTensor> outputs_;
  std::vector<std::vector<int8_t>> output_buffers_;
  std::vector<int8_t> input_buffer_;
  std::atomic<double> last_infer_ms_{0.0};
};

// Pool of independent RknnYolo contexts pinned across RK3588 NPU cores (CORE_0/1/2).
class RknnYoloPool
{
public:
  RknnYoloPool(const std::string & model_path, int workers = 3, int input_size = 640);
  ~RknnYoloPool();

  RknnYoloPool(const RknnYoloPool &) = delete;
  RknnYoloPool & operator=(const RknnYoloPool &) = delete;

  bool ok() const {return !workers_.empty();}
  size_t worker_count() const {return workers_.size();}
  int input_size() const {return workers_.empty() ? 0 : workers_.front()->input_size();}
  double last_infer_ms() const {return last_infer_ms_.load(std::memory_order_relaxed);}

  std::vector<YoloBox> DetectOnWorker(
    size_t worker_idx, const cv::Mat & image_bgr, float conf_thres, float iou_thres);

  // Parallel 2-core NPU dual-scale inference: runs full frame on primary_worker and
  // zoomed central crop (zoom_ratio in (0.3, 0.95)) on secondary_worker simultaneously,
  // fusing detections with confidence-weighted box fusion (WBF).
  std::vector<YoloBox> DetectDualScale(
    size_t primary_worker, size_t secondary_worker, const cv::Mat & image_bgr,
    float conf_thres, float iou_thres, float zoom_ratio);

  std::vector<YoloBox> Detect(const cv::Mat & image_bgr, float conf_thres, float iou_thres);

private:
  std::future<std::vector<YoloBox>> EnqueueDetect(
    size_t worker_idx, cv::Mat image_bgr, float conf_thres, float iou_thres);

  std::vector<std::unique_ptr<RknnYolo>> workers_;
  std::vector<std::unique_ptr<std::mutex>> worker_mutexes_;
  std::vector<std::thread> task_threads_;
  std::mutex task_mutex_;
  std::condition_variable task_cv_;
  std::queue<std::function<void()>> task_queue_;
  bool stop_tasks_ = false;
  std::atomic<double> last_infer_ms_{0.0};
  std::atomic<uint64_t> tile_phase_{0};
};

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__RKNN_YOLO_HPP_
