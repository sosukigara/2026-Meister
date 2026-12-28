// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_ROBOT_MODEL_ROUTES_HPP_
#define UMEONIGIRI_WEBNAV_ROBOT_MODEL_ROUTES_HPP_

#include <httplib.h>

namespace umeonigiri_webnav {

// Serves the installed resolved URDF and its STL meshes for the WebUI 3D robot view.
void RegisterRobotModelRoutes(httplib::Server& server);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_ROBOT_MODEL_ROUTES_HPP_
