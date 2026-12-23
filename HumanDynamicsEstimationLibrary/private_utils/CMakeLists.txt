# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

add_library(hde_private_utils INTERFACE)

target_include_directories(hde_private_utils INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/include")

target_link_libraries(hde_private_utils INTERFACE
    YARP::YARP_os
    iDynTree::idyntree-core)
