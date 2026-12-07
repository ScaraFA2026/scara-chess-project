cmake_minimum_required(VERSION 3.8)
project(scara_chess_vision)
find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/vision_node.py DESTINATION lib/${PROJECT_NAME} RENAME vision_node)
install(FILES scripts/inference_preview.py scripts/training_review.py scripts/rotation_features.py scripts/vision_processing.py tools/rgb_profile.py tools/camera_preview.py tools/chessboard_detection.py
  tools/piece_height.py tools/realsense_color_calibration.json DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY models/ DESTINATION share/${PROJECT_NAME}/models)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(vision_processing test/test_vision_processing.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts:${CMAKE_CURRENT_SOURCE_DIR}/tools)
  ament_add_pytest_test(piece_height tools/test_piece_height.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/tools)
endif()
ament_package()
