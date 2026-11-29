// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_VISION_ROUTES_HPP_
#define UMEONIGIRI_WEBNAV_VISION_ROUTES_HPP_

#include <httplib.h>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

void RegisterVisionRoutes(httplib::Server& server, VisionSource& vision_source);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_VISION_ROUTES_HPP_
