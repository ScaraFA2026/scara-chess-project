cmake_minimum_required(VERSION 3.8)
project(scara_chess_rules)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(scara_chess_interfaces REQUIRED)

# third_party/chess-library is the MIT single header from Disservin/chess-library
# at e6ef6b7a54a38534864f4cdafe8354162cd3e23e (version 0.9.12).
foreach(node illegal_move_node stockfish_node)
  add_executable(${node} src/${node}.cpp)
  target_compile_features(${node} PRIVATE cxx_std_17)
  target_include_directories(${node} PRIVATE include third_party/chess-library)
  ament_target_dependencies(${node} rclcpp scara_chess_interfaces)
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_rules test/test_rules.cpp)
  target_compile_features(test_rules PRIVATE cxx_std_17)
  target_include_directories(test_rules PRIVATE include third_party/chess-library)
  add_test(NAME chess_rules COMMAND test_rules)
endif()
ament_package()
