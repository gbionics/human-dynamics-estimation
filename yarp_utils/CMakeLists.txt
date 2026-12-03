# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

include(AddComponent)

find_package(YARP 3.2 REQUIRED)

add_component(NAME wearable_yarp_utils
              INSTALLATION_FOLDER yarp_utils
              SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/src/WearableYarpUtils.cpp
              PUBLIC_HEADERS ${CMAKE_CURRENT_SOURCE_DIR}/include/hde/yarp_utils/WearableYarpUtils.h
              PUBLIC_LINK_LIBRARIES IWear
                                    HumanDynamicsEstimation::event_utils
                                    YARP::YARP_os
                                    trintrin::msgs
             )
