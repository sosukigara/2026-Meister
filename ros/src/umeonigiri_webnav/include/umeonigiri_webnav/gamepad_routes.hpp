// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_GAMEPAD_ROUTES_HPP_
#define UMEONIGIRI_WEBNAV_GAMEPAD_ROUTES_HPP_

#include <httplib.h>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

void RegisterGamepadRoutes(httplib::Server& server, GamepadSink* gamepad_sink);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_GAMEPAD_ROUTES_HPP_
