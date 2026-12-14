# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

find_package(YARP REQUIRED COMPONENTS os dev)

add_executable(wearable-monitor main.cpp)

target_link_libraries(wearable-monitor PRIVATE
    IWear::IWear
    HumanDynamicsEstimation::wearable_utils
    YARP::YARP_os
    YARP::YARP_dev
    YARP::YARP_init)

install(TARGETS wearable-monitor DESTINATION ${CMAKE_INSTALL_BINDIR})
