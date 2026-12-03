# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

find_package(YARP COMPONENTS dev REQUIRED)
find_package(robometry REQUIRED)

yarp_prepare_plugin(iwear_logger_observer
    TYPE wearable::wrappers::IWearLoggerObserver
    INCLUDE IWearLoggerObserver.h
    CATEGORY device
    ADVANCED
    DEFAULT ON)

yarp_add_plugin(IWearLoggerObserver
    IWearLoggerObserver.cpp
    IWearLoggerObserver.h)

target_include_directories(IWearLoggerObserver PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_link_libraries(IWearLoggerObserver PUBLIC
    IWear::IWear YARP::YARP_dev YARP::YARP_init robometry::robometry)

target_link_libraries(IWearLoggerObserver PRIVATE
    HumanDynamicsEstimation::wearable_utils
    HumanDynamicsEstimation::wearable_yarp_utils)

yarp_install(
    TARGETS IWearLoggerObserver
    COMPONENT runtime
    LIBRARY DESTINATION ${YARP_DYNAMIC_PLUGINS_INSTALL_DIR}
    ARCHIVE DESTINATION ${YARP_STATIC_PLUGINS_INSTALL_DIR}
    YARP_INI DESTINATION ${YARP_PLUGIN_MANIFESTS_INSTALL_DIR})
