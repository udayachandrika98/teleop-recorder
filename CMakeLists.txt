cmake_minimum_required(VERSION 3.16)

project(teleop_recorder
        VERSION 0.2.0
        DESCRIPTION "Record, quality-gate and summarise robot teleoperation episodes"
        LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The library holds all the logic so the CLI and the tests link the same code.
add_library(teleop
  src/json.cpp
  src/arm.cpp
  src/episode.cpp
  src/quality.cpp
  src/recorder.cpp
)
target_include_directories(teleop PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(MSVC)
  target_compile_options(teleop PRIVATE /W4)
else()
  target_compile_options(teleop PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(teleop-recorder src/main.cpp)
target_link_libraries(teleop-recorder PRIVATE teleop)

enable_testing()
add_executable(teleop_tests tests/test_all.cpp)
target_link_libraries(teleop_tests PRIVATE teleop)
target_include_directories(teleop_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
add_test(NAME teleop_tests COMMAND teleop_tests)
