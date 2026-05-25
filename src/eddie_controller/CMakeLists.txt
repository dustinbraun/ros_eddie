cmake_minimum_required(VERSION 2.8.3)
project(eddie_controller)

add_definitions(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  tf
  message_generation
)

add_service_files(
  FILES
  Cmd.srv
  CmdHWVER.srv
  CmdVER.srv
  CmdVERB.srv
  CmdWATCH.srv
  CmdBLNK.srv
  CmdIN.srv
  CmdOUT.srv
  CmdLOW.srv
  CmdHIGH.srv
  CmdINS.srv
  CmdOUTS.srv
  CmdLOWS.srv
  CmdHIGHS.srv
  CmdREAD.srv
  CmdSPNG.srv
  CmdSGP.srv
  CmdPING.srv
  CmdADC.srv
  CmdGO.srv
  CmdGOSPD.srv
  CmdSTOP.srv
  CmdTRVL.srv
  CmdTURN.srv
  CmdACC.srv
  CmdSPD.srv
  CmdHEAD.srv
  CmdDIST.srv
  CmdRST.srv
)

generate_messages(
  DEPENDENCIES
)

catkin_package(
  CATKIN_DEPENDS message_runtime
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(eddie_controller_node
  src/main.cpp
  src/controller.cpp
  src/driver.cpp
  src/driver1_3.cpp
  src/exceptions.cpp
  src/kinematic.cpp
  src/serial_port.cpp
  src/odometry.cpp
)

add_dependencies(eddie_controller_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

target_link_libraries(eddie_controller_node
  ${catkin_LIBRARIES}
)
