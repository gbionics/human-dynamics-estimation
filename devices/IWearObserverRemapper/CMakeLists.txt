# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

yarp_prepare_plugin(iwear_observer_remapper
    TYPE wearable::devices::IWearObserverRemapper
    INCLUDE IWearObserverRemapper.h
    CATEGORY device
    ADVANCED
    DEFAULT ON)

yarp_add_plugin(IWearObserverRemapper
    IWearObserverRemapper.cpp
    IWearObserverRemapper.h)

target_include_directories(IWearObserverRemapper PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_link_libraries(IWearObserverRemapper PUBLIC
    IWear::IWear
    YARP::YARP_dev
    YARP::YARP_os
    YARP::YARP_init)

target_link_libraries(IWearObserverRemapper PRIVATE
    IWear::WearableHelpers
    HumanDynamicsEstimation::event_utils
    HumanDynamicsEstimation::wearable_utils
    HumanDynamicsEstimation::wearable_yarp_utils)

yarp_install(
    TARGETS IWearObserverRemapper
    COMPONENT runtime
    LIBRARY DESTINATION ${YARP_DYNAMIC_PLUGINS_INSTALL_DIR}
    ARCHIVE DESTINATION ${YARP_STATIC_PLUGINS_INSTALL_DIR}
    YARP_INI DESTINATION ${YARP_PLUGIN_MANIFESTS_INSTALL_DIR})
