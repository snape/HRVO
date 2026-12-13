# -*- mode: cmake; -*-
# vi: set ft=cmake:

#
# src/CMakeLists.txt
# HRVO Library
#
# SPDX-FileCopyrightText: 2009 University of North Carolina at Chapel Hill
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Please send all bug reports to <geom@cs.unc.edu>.
#
# The authors may be contacted via:
#
# Jamie Snape, Jur van den Berg, Stephen J. Guy, and Dinesh Manocha
# Dept. of Computer Science
# 201 S. Columbia St.
# Frederick P. Brooks, Jr. Computer Science Bldg.
# Chapel Hill, N.C. 27599-3175
# United States of America
#
# <https://gamma.cs.unc.edu/HRVO/>
#

add_library(${HRVO_LIBRARY})

include(GenerateExportHeader)

generate_export_header(${HRVO_LIBRARY} EXPORT_FILE_NAME Export.h)

target_sources(
  ${HRVO_LIBRARY}
  PUBLIC
    FILE_SET HEADERS
      BASE_DIRS "${CMAKE_CURRENT_BINARY_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}"
      FILES "${CMAKE_CURRENT_BINARY_DIR}/Export.h" HRVO.h Simulator.h Vector2.h
  PRIVATE
    Agent.cc
    Agent.h
    Goal.cc
    Goal.h
    KdTree.cc
    KdTree.h
    Simulator.cc
    Vector2.cc
)

set_target_properties(
  ${HRVO_LIBRARY}
  PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    SOVERSION ${PROJECT_VERSION_MAJOR}
    VERSION ${PROJECT_VERSION}
    VISIBILITY_INLINES_HIDDEN ON
)

if(
  ENABLE_INTERPROCEDURAL_OPTIMIZATION
  AND HRVO_INTERPROCEDURAL_OPTIMIZATION_SUPPORTED
)
  set_target_properties(
    ${HRVO_LIBRARY}
    PROPERTIES INTERPROCEDURAL_OPTIMIZATION ON
  )
endif()

if(CMAKE_VERSION VERSION_GREATER_EQUAL 4.1)
  set_target_properties(${HRVO_LIBRARY} PROPERTIES SPDX_LICENSE Apache-2.0)
endif()

if(WIN32)
  target_compile_definitions(${HRVO_LIBRARY} PUBLIC NOMINMAX)
endif()

if(NOT BUILD_SHARED_LIBS)
  target_compile_definitions(${HRVO_LIBRARY} PUBLIC HRVO_STATIC_DEFINE)
endif()

if(ENABLE_OPENMP AND OpenMP_FOUND)
  target_link_libraries(${HRVO_LIBRARY} PRIVATE OpenMP::OpenMP_CXX)
endif()

add_library(${PROJECT_NAME}::${HRVO_LIBRARY} ALIAS ${HRVO_LIBRARY})

export(
  TARGETS ${HRVO_LIBRARY}
  NAMESPACE ${PROJECT_NAME}::
  FILE "${PROJECT_BINARY_DIR}/${PROJECT_NAME}Targets.cmake"
)

if(ENABLE_INSTALLATION)
  install(
    TARGETS ${HRVO_LIBRARY}
    EXPORT ${PROJECT_NAME}Targets
    ARCHIVE COMPONENT development
    FILE_SET HEADERS COMPONENT development DESTINATION ${HRVO_INCLUDE_DIR}
    LIBRARY COMPONENT runtime NAMELINK_COMPONENT development
    RUNTIME COMPONENT runtime
    INCLUDES DESTINATION ${HRVO_INCLUDE_DIR}
  )

  install(
    EXPORT ${PROJECT_NAME}Targets
    COMPONENT development
    DESTINATION ${HRVO_DIR}
    NAMESPACE ${PROJECT_NAME}::
  )

  if(CMAKE_VERSION VERSION_GREATER_EQUAL 4.3)
    install(
      PACKAGE_INFO ${HRVO_LIBRARY}
      EXPORT ${PROJECT_NAME}Targets
      COMPONENT development
      VERSION ${PROJECT_VERSION}
        COMPAT_VERSION ${PROJECT_VERSION_MAJOR}
        VERSION_SCHEMA simple
      DEFAULT_TARGETS ${HRVO_LIBRARY}
      LICENSE Apache-2.0
    )

    export(
      PACKAGE_INFO ${HRVO_LIBRARY}
      EXPORT ${PROJECT_NAME}Targets
      VERSION ${PROJECT_VERSION}
        COMPAT_VERSION ${PROJECT_VERSION_MAJOR}
        VERSION_SCHEMA simple
      DEFAULT_TARGETS ${HRVO_LIBRARY}
      LICENSE Apache-2.0
    )

    if(ENABLE_CMAKE_EXPERIMENTAL_FEATURES)
      set(CMAKE_EXPERIMENTAL_GENERATE_SBOM ca494ed3-b261-4205-a01f-603c95e4cae0)

      install(
        SBOM ${HRVO_LIBRARY}
        EXPORT
        ${PROJECT_NAME}Targets
        COMPONENT
        development
        LICENSE
        Apache-2.0
      )

      export(
        SBOM ${HRVO_LIBRARY}
        EXPORT
        ${PROJECT_NAME}Targets
        LICENSE
        Apache-2.0
      )
    endif()
  endif()
endif()
