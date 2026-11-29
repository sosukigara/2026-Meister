// SPDX-License-Identifier: MIT
// Register before static catch-all (/.*) in http_app so /api/params is not shadowed.
#ifndef UMEONIGIRI_WEBNAV_PARAM_ROUTES_HPP_
#define UMEONIGIRI_WEBNAV_PARAM_ROUTES_HPP_

#include <httplib.h>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

void RegisterParamRoutes(httplib::Server& server, ParamSource& param_source);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_PARAM_ROUTES_HPP_
