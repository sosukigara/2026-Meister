// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_COMMAND_ROUTES_HPP_
#define UMEONIGIRI_WEBNAV_COMMAND_ROUTES_HPP_

#include <httplib.h>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

void RegisterCommandRoutes(httplib::Server& server, CommandSink* command_sink,
                           TeleopSink* teleop_sink = nullptr,
                           GamepadSink* gamepad_sink = nullptr);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_COMMAND_ROUTES_HPP_
