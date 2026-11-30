# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

find_package(iDynTree REQUIRED)

yarp_prepare_plugin(human_state_fake
    TYPE hde::devices::HumanStateFake
    INCLUDE HumanStateFake.h
    CATEGORY device
    ADVANCED
    DEFAULT ON)

yarp_add_plugin(HumanStateFake
    HumanStateFake.cpp
    HumanStateFake.h)

target_include_directories(HumanStateFake PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_link_libraries(HumanStateFake PUBLIC
    YARP::YARP_os
    YARP::YARP_dev
    YARP::YARP_init
    iDynTree::idyntree-model
    iDynTree::idyntree-high-level
    IHumanState
    HumanDynamicsEstimation::human_state_yarp_utils)

yarp_install(
    TARGETS HumanStateFake
    COMPONENT runtime
    LIBRARY DESTINATION ${YARP_DYNAMIC_PLUGINS_INSTALL_DIR}
    ARCHIVE DESTINATION ${YARP_STATIC_PLUGINS_INSTALL_DIR}
    YARP_INI DESTINATION ${YARP_PLUGIN_MANIFESTS_INSTALL_DIR})
