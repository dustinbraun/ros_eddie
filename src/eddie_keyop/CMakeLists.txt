cmake_minimum_required(VERSION 2.8.3)
project(eddie_keyop)

find_package(catkin REQUIRED COMPONENTS
  roscpp
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(eddie_keyop_node
  src/main.cpp
  src/keyop.cpp
)

add_dependencies(eddie_keyop_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

target_link_libraries(eddie_keyop_node
  ${catkin_LIBRARIES}
  X11
)
