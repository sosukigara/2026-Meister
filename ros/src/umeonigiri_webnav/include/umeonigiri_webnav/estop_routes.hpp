// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_ESTOP_ROUTES_HPP_
#define UMEONIGIRI_WEBNAV_ESTOP_ROUTES_HPP_

#include <httplib.h>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

void RegisterEstopRoutes(httplib::Server& server, EstopSink* estop_sink);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_ESTOP_ROUTES_HPP_
