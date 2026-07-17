cmake_minimum_required(VERSION 3.15)

project(AStartVisualizer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(external/raylib)

add_executable(astar
  src/main.cpp
)

target_link_libraries(astar PRIVATE raylib)
