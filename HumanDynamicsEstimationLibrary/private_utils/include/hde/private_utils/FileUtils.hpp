// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_PRIVATE_UTILS_FILE_UTILS_HPP
#define HDE_PRIVATE_UTILS_FILE_UTILS_HPP

#include <iDynTree/URIUtils.h>
#include <yarp/os/ResourceFinder.h>

#include <string>

namespace hde::private_utils::files {

/// Resolve a robotics URI when present, then find the resulting path with YARP.
inline std::string findFile(yarp::os::ResourceFinder& resourceFinder, const std::string& configuredPath)
{
    return resourceFinder.findFile(iDynTree::resolveURI(configuredPath));
}

} // namespace hde::private_utils::files

#endif // HDE_PRIVATE_UTILS_FILE_UTILS_HPP
