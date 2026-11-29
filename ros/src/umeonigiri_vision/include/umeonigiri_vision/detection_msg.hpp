// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_DETECTION_MSG_HPP_
#define MEISTER_VISION_DETECTION_MSG_HPP_

#include <string>

#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>

namespace umeonigiri_vision {

struct DetectionIdentity {
  int class_id = 0;
  std::string class_name;
  double score = 0.0;
  double x0 = 0.0;
  double y0 = 0.0;
  double x1 = 0.0;
  double y1 = 0.0;
};

// Contract: id holds class_name (used by Web UI), results[0].hypothesis.class_id holds numeric class_id.
inline void FillDetection2D(const DetectionIdentity & identity,
                            vision_msgs::msg::Detection2D & out) {
  out.id = identity.class_name;
  out.bbox.center.position.x = (identity.x0 + identity.x1) / 2.0;
  out.bbox.center.position.y = (identity.y0 + identity.y1) / 2.0;
  out.bbox.size_x = identity.x1 - identity.x0;
  out.bbox.size_y = identity.y1 - identity.y0;
  vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
  hypothesis.hypothesis.class_id = std::to_string(identity.class_id);
  hypothesis.hypothesis.score = identity.score;
  out.results.clear();
  out.results.push_back(hypothesis);
}

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_DETECTION_MSG_HPP_
