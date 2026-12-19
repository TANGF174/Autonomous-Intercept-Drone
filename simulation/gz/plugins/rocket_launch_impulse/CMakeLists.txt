cmake_minimum_required(VERSION 3.16)
project(rocket_launch_impulse LANGUAGES CXX)

find_package(gz-sim8 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_library(RocketLaunchImpulse SHARED RocketLaunchImpulse.cc)
target_compile_features(RocketLaunchImpulse PRIVATE cxx_std_17)
target_link_libraries(
  RocketLaunchImpulse
  PRIVATE
    gz-sim8::gz-sim8
    gz-transport13::gz-transport13
    gz-msgs10::gz-msgs10
)

set_target_properties(RocketLaunchImpulse PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
)
