// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_TELEOP_ROUTES_HPP_
#define UMEONIGIRI_WEBNAV_TELEOP_ROUTES_HPP_

#include <httplib.h>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

void RegisterTeleopRoutes(httplib::Server& server, TeleopSink* teleop_sink);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_TELEOP_ROUTES_HPP_
