# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

# Header-only code shared by the logger devices, not installed
add_library(HumanLoggerCommon INTERFACE)

target_include_directories(HumanLoggerCommon INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_link_libraries(HumanLoggerCommon INTERFACE
    YARP::YARP_os
    robometry::robometry)
