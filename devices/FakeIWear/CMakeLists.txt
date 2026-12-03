# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

yarp_prepare_plugin(fake_iwear
    TYPE wearable::devices::FakeIWear
    INCLUDE FakeIWear.h
    CATEGORY device
    ADVANCED
    DEFAULT ON)

yarp_add_plugin(FakeIWear
    FakeIWear.cpp
    FakeIWear.h)

target_include_directories(FakeIWear PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_link_libraries(FakeIWear PUBLIC
    IWear::IWear
    YARP::YARP_dev
    YARP::YARP_os
    YARP::YARP_init)

target_link_libraries(FakeIWear PRIVATE
    IWear::WearableHelpers
    HumanDynamicsEstimation::event_utils
    HumanDynamicsEstimation::wearable_utils
    HumanDynamicsEstimation::wearable_yarp_utils)

yarp_install(
    TARGETS FakeIWear
    COMPONENT runtime
    LIBRARY DESTINATION ${YARP_DYNAMIC_PLUGINS_INSTALL_DIR}
    ARCHIVE DESTINATION ${YARP_STATIC_PLUGINS_INSTALL_DIR}
    YARP_INI DESTINATION ${YARP_PLUGIN_MANIFESTS_INSTALL_DIR})
