# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

find_package(YARP COMPONENTS dev)
find_package(robometry)

yarp_prepare_plugin(human_logger_observer
    TYPE hde::devices::HumanLoggerObserver
    INCLUDE HumanLoggerObserver.h
    CATEGORY device
    ADVANCED
    DEFAULT ON)

yarp_add_plugin(HumanLoggerObserver
    HumanLoggerObserver.cpp
    HumanLoggerObserver.h)

target_include_directories(HumanLoggerObserver PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_link_libraries(HumanLoggerObserver PUBLIC
    YARP::YARP_os
    YARP::YARP_dev
    YARP::YARP_init
    robometry::robometry
    HumanLoggerCommon
    IHumanState)

if(MSVC)
  target_compile_options(HumanLoggerObserver PRIVATE /bigobj)
endif()

yarp_install(
    TARGETS HumanLoggerObserver
    COMPONENT runtime
    LIBRARY DESTINATION ${YARP_DYNAMIC_PLUGINS_INSTALL_DIR}
    ARCHIVE DESTINATION ${YARP_STATIC_PLUGINS_INSTALL_DIR}
    YARP_INI DESTINATION ${YARP_PLUGIN_MANIFESTS_INSTALL_DIR})
