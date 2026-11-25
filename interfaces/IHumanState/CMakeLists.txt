# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

find_package(Threads REQUIRED)

add_library(IHumanState INTERFACE)
add_library(HumanDynamicsEstimation::IHumanState ALIAS IHumanState)

target_sources(IHumanState INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hde/HumanState.h>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hde/HumanStateObserverList.h>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hde/ScopedHumanStateObserverRegistration.h>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hde/interfaces/IHumanState.h>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hde/interfaces/IHumanStateObservable.h>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hde/interfaces/IHumanStateObserver.h>)

target_include_directories(IHumanState INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/hde/interfaces>)

target_link_libraries(IHumanState INTERFACE Threads::Threads)

install(TARGETS IHumanState
    EXPORT ${PROJECT_NAME}
    COMPONENT runtime)

install(
    FILES hde/HumanState.h
          hde/HumanStateObserverList.h
          hde/ScopedHumanStateObserverRegistration.h
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/hde)

install(
    FILES hde/interfaces/IHumanState.h
          hde/interfaces/IHumanStateObservable.h
          hde/interfaces/IHumanStateObserver.h
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/hde/interfaces)

