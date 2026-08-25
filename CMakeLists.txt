cmake_minimum_required(VERSION 3.10)
project(daib_decision LANGUAGES CXX)

option(DAIB_STANDALONE "Build the ROS-independent core and tests only" OFF)
option(DAIB_BUILD_TESTS "Build DAIB-Decision tests" ON)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(DAIB_CORE_SOURCES
  src/types.cpp
  src/health_snapshot.cpp
  src/action_tracker.cpp
  src/decision_hfsm.cpp
  src/event_arbiter.cpp
  src/decision_core.cpp
)

if(NOT DAIB_STANDALONE)
  find_package(catkin REQUIRED COMPONENTS
    roscpp
    nav_msgs
    sensor_msgs
    std_msgs
    xmlrpcpp
    message_generation
  )

  add_message_files(FILES
    DaibModuleStatus.msg
    DaibEvent.msg
    DaibPlannerResult.msg
    DaibDecisionCommand.msg
    DaibActionAck.msg
    DaibDecisionState.msg
  )
  generate_messages(DEPENDENCIES std_msgs)
  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES daib_decision_core
    CATKIN_DEPENDS roscpp nav_msgs sensor_msgs std_msgs xmlrpcpp message_runtime
  )
endif()

add_library(daib_decision_core ${DAIB_CORE_SOURCES})
target_include_directories(daib_decision_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_options(daib_decision_core PRIVATE -Wall -Wextra -Wpedantic)

if(NOT DAIB_STANDALONE)
  target_include_directories(daib_decision_core PUBLIC ${catkin_INCLUDE_DIRS})
  add_dependencies(daib_decision_core ${${PROJECT_NAME}_EXPORTED_TARGETS}
                                      ${catkin_EXPORTED_TARGETS})

  add_executable(daib_decision_node src/decision_node.cpp)
  target_link_libraries(daib_decision_node daib_decision_core ${catkin_LIBRARIES})
  add_dependencies(daib_decision_node ${${PROJECT_NAME}_EXPORTED_TARGETS}
                                      ${catkin_EXPORTED_TARGETS})

  add_executable(daib_legacy_status_adapter_node
                 src/legacy_status_adapter_node.cpp)
  target_link_libraries(daib_legacy_status_adapter_node ${catkin_LIBRARIES})
  add_dependencies(daib_legacy_status_adapter_node
                   ${${PROJECT_NAME}_EXPORTED_TARGETS}
                   ${catkin_EXPORTED_TARGETS})

  add_executable(daib_supervisor_node src/supervisor_node.cpp)
  target_link_libraries(daib_supervisor_node ${catkin_LIBRARIES})
  add_dependencies(daib_supervisor_node ${${PROJECT_NAME}_EXPORTED_TARGETS}
                                        ${catkin_EXPORTED_TARGETS})

  install(TARGETS daib_decision_core daib_decision_node
                  daib_legacy_status_adapter_node daib_supervisor_node
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  install(DIRECTORY include/${PROJECT_NAME}/
    DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
  install(DIRECTORY config launch
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
  catkin_install_python(PROGRAMS scripts/mission_event.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()

if(DAIB_BUILD_TESTS)
  enable_testing()
  add_executable(daib_decision_core_test test/decision_core_test.cpp)
  target_link_libraries(daib_decision_core_test daib_decision_core)
  target_compile_options(daib_decision_core_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME daib_decision_core_test COMMAND daib_decision_core_test)
endif()
