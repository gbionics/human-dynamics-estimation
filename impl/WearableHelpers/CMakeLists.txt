# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

# Helpers to implement IWear devices, installed in the IWear package as IWear::WearableHelpers
set(WEARABLE_HELPERS_HEADERS
    include/Wearable/IWear/Sensors/impl/SensorsImpl.h
    include/Wearable/IWear/FrameBackedIWear.h)

add_library(WearableHelpers
    src/SensorsImpl.cpp
    src/FrameBackedIWear.cpp
    ${WEARABLE_HELPERS_HEADERS})
add_library(IWear::WearableHelpers ALIAS WearableHelpers)
# Kept for the users of the former SensorsImpl library
add_library(Wearable::SensorsImpl ALIAS WearableHelpers)

set_target_properties(WearableHelpers PROPERTIES
    OUTPUT_NAME HumanDynamicsEstimation_WearableHelpers)

target_include_directories(WearableHelpers PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

target_link_libraries(WearableHelpers PUBLIC IWear::IWear)

install(
    TARGETS WearableHelpers
    EXPORT IWear
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

install(
    FILES include/Wearable/IWear/Sensors/impl/SensorsImpl.h
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/Wearable/IWear/Sensors/impl)
install(
    FILES include/Wearable/IWear/FrameBackedIWear.h
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/Wearable/IWear)
