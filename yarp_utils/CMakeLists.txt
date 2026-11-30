# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

include(AddComponent)

find_package(YARP 3.2 REQUIRED)

add_component(NAME human_state_yarp_utils
              INSTALLATION_FOLDER yarp_utils
              SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/src/HumanStateYarpUtils.cpp
              PUBLIC_HEADERS ${CMAKE_CURRENT_SOURCE_DIR}/include/hde/yarp_utils/HumanStateYarpUtils.h
              PUBLIC_LINK_LIBRARIES IHumanState
                                    YARP::YARP_os
                                    trintrin::msgs
             )
