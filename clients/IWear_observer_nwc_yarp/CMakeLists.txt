# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

yarp_prepare_plugin(iwear_observer_nwc_yarp
    TYPE wearable::clients::IWear_observer_nwc_yarp
    INCLUDE IWear_observer_nwc_yarp.h
    CATEGORY device
    ADVANCED
    DEFAULT ON)

yarp_add_plugin(IWear_observer_nwc_yarp
    IWear_observer_nwc_yarp.cpp
    IWear_observer_nwc_yarp.h)

target_include_directories(IWear_observer_nwc_yarp PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_link_libraries(IWear_observer_nwc_yarp PUBLIC
    IWear::IWear
    YARP::YARP_dev
    YARP::YARP_os
    YARP::YARP_init)

target_link_libraries(IWear_observer_nwc_yarp PRIVATE
    trintrin::msgs
    HumanDynamicsEstimation::wearable_utils
    HumanDynamicsEstimation::wearable_yarp_utils)

yarp_install(
    TARGETS IWear_observer_nwc_yarp
    COMPONENT runtime
    LIBRARY DESTINATION ${YARP_DYNAMIC_PLUGINS_INSTALL_DIR}
    ARCHIVE DESTINATION ${YARP_STATIC_PLUGINS_INSTALL_DIR}
    YARP_INI DESTINATION ${YARP_PLUGIN_MANIFESTS_INSTALL_DIR})
