# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

set(WEARABLE_UTILS_HEADERS
    ${CMAKE_CURRENT_SOURCE_DIR}/include/hde/wearable_utils/IWearObservableAdapter.h
    ${CMAKE_CURRENT_SOURCE_DIR}/include/hde/wearable_utils/LatestWearableFrame.h
    ${CMAKE_CURRENT_SOURCE_DIR}/include/hde/wearable_utils/WearableFrameConsumer.h
    ${CMAKE_CURRENT_SOURCE_DIR}/include/hde/wearable_utils/WearableLogging.h)

add_component(NAME wearable_utils
              SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/src/IWearObservableAdapter.cpp
                      ${CMAKE_CURRENT_SOURCE_DIR}/src/WearableLogging.cpp
              PUBLIC_HEADERS ${WEARABLE_UTILS_HEADERS}
              PUBLIC_LINK_LIBRARIES IWear
                                    HumanDynamicsEstimation::event_utils
             )
