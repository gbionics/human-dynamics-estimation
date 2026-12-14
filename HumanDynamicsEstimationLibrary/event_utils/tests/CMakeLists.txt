# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

find_package(Catch2 3 REQUIRED)

add_executable(EventDeliveryTests EventDeliveryTests.cpp)
target_link_libraries(EventDeliveryTests
                      PRIVATE HumanDynamicsEstimation::event_utils
                              Catch2::Catch2WithMain)

include(Catch)
catch_discover_tests(EventDeliveryTests)
