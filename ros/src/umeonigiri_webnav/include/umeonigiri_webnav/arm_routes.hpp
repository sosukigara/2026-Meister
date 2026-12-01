// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_ARM_ROUTES_HPP_
#define UMEONIGIRI_WEBNAV_ARM_ROUTES_HPP_

#include <httplib.h>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

void RegisterArmRoutes(httplib::Server& server, ArmSink* arm_sink);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_ARM_ROUTES_HPP_
