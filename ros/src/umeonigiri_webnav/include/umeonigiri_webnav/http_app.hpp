// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_HTTP_APP_HPP_
#define UMEONIGIRI_WEBNAV_HTTP_APP_HPP_

#include <cstddef>
#include <ctime>
#include <filesystem>

#include <httplib.h>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

inline constexpr std::size_t kMaxBodyBytes = 1000000;

// Default is 5, which forces frequent TCP reconnects under UI polling.
inline constexpr std::size_t kKeepAliveMaxCount = 1000;
inline constexpr time_t kKeepAliveTimeoutSec = 3;

// Must exceed clients * (polling connections + MJPEG stream) since each holds a thread.
inline constexpr std::size_t kThreadPoolSize = 12;

// Call before registering routes. Enables TCP_NODELAY to avoid Nagle/delayed-ACK stalls.
void ConfigureServer(httplib::Server& server);

void RegisterRoutes(httplib::Server& server, const std::filesystem::path& webui_dir,
                    MapSource& map_source, NavSink& nav_sink,
                    VisionSource& vision_source, ModeSink& mode_sink,
                    ParamSource& param_source, ArmSink* arm_sink = nullptr,
                    RosbagSink* rosbag_sink = nullptr,
                    CommandSink* command_sink = nullptr,
                    TeleopSink* teleop_sink = nullptr,
                    GamepadSink* gamepad_sink = nullptr,
                    EstopSink* estop_sink = nullptr);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_HTTP_APP_HPP_
