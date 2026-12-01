// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_ROSBAG_ROUTES_HPP_
#define UMEONIGIRI_WEBNAV_ROSBAG_ROUTES_HPP_

#include <httplib.h>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

void RegisterRosbagRoutes(httplib::Server& server, RosbagSink* rosbag_sink);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_ROSBAG_ROUTES_HPP_
