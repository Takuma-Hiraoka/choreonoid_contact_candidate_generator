cmake_minimum_required(VERSION 3.0.2)
project(choreonoid_contact_candidate_generator_sample)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_BUILD_TYPE Release)

find_package(catkin REQUIRED COMPONENTS
  choreonoid_contact_candidate_generator
  choreonoid_viewer
  roslib
  )

find_package(choreonoid REQUIRED)

catkin_package(
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${CHOREONOID_INCLUDE_DIRS}
  )

add_library(CnoidContactCandidateGeneratorSamplePlugin SHARED
  src/CnoidContactCandidateGeneratorSamplePlugin.cpp
  src/sample.cpp
  )

target_link_libraries(CnoidContactCandidateGeneratorSamplePlugin  PUBLIC
  ${catkin_LIBRARIES}
  ${CHOREONOID_BODY_PLUGIN_LIBRARIES}
  )

set_target_properties(CnoidContactCandidateGeneratorSamplePlugin PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CHOREONOID_PLUGIN_DIR})
