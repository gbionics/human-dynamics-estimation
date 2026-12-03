# SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
# SPDX-License-Identifier: BSD-3-Clause

find_package(Threads REQUIRED)

add_component(NAME event_utils
              IS_INTERFACE
              PUBLIC_HEADERS ${CMAKE_CURRENT_SOURCE_DIR}/include/hde/event_utils/EventDelivery.h
              PUBLIC_LINK_LIBRARIES Threads::Threads
             )

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()
