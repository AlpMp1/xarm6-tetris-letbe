cmake_minimum_required(VERSION 3.0.2)
project(letbe)

add_compile_options(-std=c++17 -Wall -Wextra -Wpedantic)

# Core ROS dependencies are intentionally kept small in the first version.
# The project goal here is a clear visual-planning-execution chain, not a large
# custom message/service ecosystem.
find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  image_transport
  message_generation
  orbbec_camera
  roscpp
  roslib
  sensor_msgs
  std_msgs
  std_srvs
  xarm_msgs
)

find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui imgcodecs calib3d)

add_message_files(
  FILES
  ExecutionStatus.msg
)

add_service_files(
  FILES
  Move_once.srv
  RefineTopFace.srv
)

generate_messages(
  DEPENDENCIES
  sensor_msgs
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES letbe_core letbe_calibration
  CATKIN_DEPENDS cv_bridge image_transport message_runtime orbbec_camera roscpp roslib sensor_msgs std_msgs std_srvs xarm_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

# letbe_core keeps the reusable plain-C++ logic together so both ROS nodes
# can stay thin and mostly act as glue / orchestration layers.
add_library(letbe_core
  src/arrival_monitor.cpp
  src/asymmetric_circle_grid.cpp
  src/block_dataset_store.cpp
  src/color_camera_control.cpp
  src/dataset_capture_gate.cpp
  src/dataset_capture_record.cpp
  src/dataset_frame_buffer.cpp
  src/execution_approval_gate.cpp
  src/execution_route.cpp
  src/hand_eye_dataset.cpp
  src/hand_eye_solver.cpp
  src/joint_transfer_candidates.cpp
  src/manual_labelme.cpp
  src/motion_sequence.cpp
  src/pipeline_start_gate.cpp
  src/pick_place_waypoints.cpp
  src/pixel_to_base_projector.cpp
  src/robot_connection.cpp
  src/robotics_calibration_types.cpp
  src/runtime_config.cpp
  src/runtime_status_json.cpp
  src/strategy.cpp
  src/target.cpp
  src/tcp_calibration.cpp
  src/top_face_refiner.cpp
  src/tray_grid_mvp.cpp
  src/vision_pipeline.cpp
  src/vision_report_io.cpp
  src/workplane_calibration.cpp
  src/xarm_planning_client.cpp
  src/yaw_candidates.cpp
)

add_dependencies(letbe_core
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_library(letbe_calibration
  src/calibration_fit.cpp
  src/calibration_session.cpp
  src/calibration_config_writer.cpp
  src/runtime_config_writer.cpp
  src/circle_center_mvp.cpp
  src/circle_pick_extractor.cpp
  bd/square_center_extract.cpp
)

target_include_directories(letbe_calibration PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/bd
)

target_link_libraries(letbe_calibration
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

target_compile_definitions(letbe_calibration PRIVATE
  LETBE_PICK_SQUARE_EXTRACTOR_LIBRARY_ONLY
)

add_executable(planner_node src/planner_node.cpp)
add_dependencies(planner_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(planner_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(move_service_node src/move_service_node.cpp)
add_dependencies(move_service_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(move_service_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(vision_debug_node src/vision_debug_node.cpp)
add_dependencies(vision_debug_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(vision_debug_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(vision_report_capture_node src/vision_report_capture_node.cpp)
add_dependencies(vision_report_capture_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(vision_report_capture_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(vision_top_face_replay_node
  src/replay_run_guard.cpp
  src/vision_top_face_replay_node.cpp
)
add_dependencies(vision_top_face_replay_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(vision_top_face_replay_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(capture_frame_node src/capture_frame_node.cpp)
add_dependencies(capture_frame_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(capture_frame_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(block_dataset_capture_node
  src/block_dataset_capture_node.cpp
  src/simple_http_server.cpp
)
add_dependencies(block_dataset_capture_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(block_dataset_capture_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(circle_center_mvp_node src/circle_center_mvp_node.cpp)
add_dependencies(circle_center_mvp_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(circle_center_mvp_node
  letbe_calibration
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(tray_grid_mvp_node src/tray_grid_mvp_node.cpp)
add_dependencies(tray_grid_mvp_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(tray_grid_mvp_node
  letbe_calibration
  ${OpenCV_LIBRARIES}
)

add_executable(camera_to_arm_test_node src/camera_to_arm_test_node.cpp)
add_dependencies(camera_to_arm_test_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(camera_to_arm_test_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(tray_to_arm_test_node src/tray_to_arm_test_node.cpp)
add_dependencies(tray_to_arm_test_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(tray_to_arm_test_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(robotics_circle_grid_detect_node
  src/robotics_circle_grid_detect_node.cpp
)
add_dependencies(robotics_circle_grid_detect_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(robotics_circle_grid_detect_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(robotics_calibration_report_node
  src/robotics_calibration_report_node.cpp
)
add_dependencies(robotics_calibration_report_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(robotics_calibration_report_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(vision_pick_verify_node src/vision_pick_verify_node.cpp)
add_dependencies(vision_pick_verify_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(vision_pick_verify_node
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(calibration_ui_node
  src/calibration_ui_node.cpp
  src/simple_http_server.cpp
)
add_dependencies(calibration_ui_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(calibration_ui_node
  letbe_core
  letbe_calibration
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

# bd tools are kept as small standalone executables on purpose:
# they are calibration helpers, not long-running ROS nodes.
add_executable(bd_csv_inspect bd/csv_inspect.cpp)
target_include_directories(bd_csv_inspect PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/bd
)

add_executable(bd_pixel_picker bd/pixel_picker.cpp)
target_include_directories(bd_pixel_picker PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/bd
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(bd_pixel_picker
  ${OpenCV_LIBRARIES}
)

add_executable(bd_square_center_extract bd/square_center_extract.cpp)
add_dependencies(bd_square_center_extract
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_include_directories(bd_square_center_extract PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/bd
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(bd_square_center_extract
  letbe_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(bd_xarm_get_pose_ros bd/xarm_get_pose_ros.cpp)
add_dependencies(bd_xarm_get_pose_ros
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_include_directories(bd_xarm_get_pose_ros PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/bd
)
target_link_libraries(bd_xarm_get_pose_ros
  ${catkin_LIBRARIES}
)

add_executable(bd_planar_fit bd/planar_fit.cpp)
target_include_directories(bd_planar_fit PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/bd
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(bd_planar_fit
  letbe_calibration
  ${OpenCV_LIBRARIES}
)

add_executable(bd_height_fit bd/height_fit.cpp)
target_include_directories(bd_height_fit PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/bd
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(bd_height_fit
  ${OpenCV_LIBRARIES}
)

if(CATKIN_ENABLE_TESTING)
  find_program(NODE_EXECUTABLE node)
  if(NODE_EXECUTABLE)
    add_test(NAME test_run_ui_logic
             COMMAND ${NODE_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test/test_run_ui_logic.js)
  endif()

  add_test(NAME test_block_dataset_camera_guard
           COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/test_block_dataset_camera_guard.sh
                   ${CMAKE_CURRENT_SOURCE_DIR}/scripts/block_dataset_camera_guard.sh)

  catkin_add_gtest(test_public_repository_contract
                   test/test_public_repository_contract.cpp)
  if(TARGET test_public_repository_contract)
    target_compile_definitions(test_public_repository_contract PRIVATE
      LETBE_LICENSE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../LICENSE"
      LETBE_PACKAGE_XML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/package.xml"
      LETBE_APP_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/app.yaml"
      LETBE_CALIBRATION_UI_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/calibration_ui_node.cpp"
      LETBE_PLANNER_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/planner_node.cpp"
      LETBE_MOVE_SERVICE_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/move_service_node.cpp"
    )
  endif()

  catkin_add_gtest(test_top_face_detector test/test_top_face_detector.cpp)
  if(TARGET test_top_face_detector)
    target_link_libraries(test_top_face_detector
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_top_face_refiner test/test_top_face_refiner.cpp)
  if(TARGET test_top_face_refiner)
    target_link_libraries(test_top_face_refiner
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_top_face_config test/test_top_face_config.cpp)
  if(TARGET test_top_face_config)
    target_link_libraries(test_top_face_config
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_calibration_fit test/test_calibration_fit.cpp)
  if(TARGET test_calibration_fit)
    target_link_libraries(test_calibration_fit
      letbe_calibration
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_calibration_session test/test_calibration_session.cpp)
  if(TARGET test_calibration_session)
    target_link_libraries(test_calibration_session
      letbe_calibration
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_calibration_config_writer test/test_calibration_config_writer.cpp)
  if(TARGET test_calibration_config_writer)
    target_link_libraries(test_calibration_config_writer
      letbe_calibration
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_runtime_config_writer test/test_runtime_config_writer.cpp)
  if(TARGET test_runtime_config_writer)
    target_link_libraries(test_runtime_config_writer
      letbe_calibration
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_transfer_runtime_config
                   test/test_transfer_runtime_config.cpp)
  if(TARGET test_transfer_runtime_config)
    target_link_libraries(test_transfer_runtime_config
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_manual_labelme test/test_manual_labelme.cpp)
  if(TARGET test_manual_labelme)
    target_link_libraries(test_manual_labelme
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_robot_connection test/test_robot_connection.cpp)
  if(TARGET test_robot_connection)
    target_link_libraries(test_robot_connection
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_calibration_ui_workspace_inheritance
                   test/test_calibration_ui_workspace_inheritance.cpp)
  if(TARGET test_calibration_ui_workspace_inheritance)
    target_compile_definitions(test_calibration_ui_workspace_inheritance PRIVATE
      LETBE_CALIBRATION_UI_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/calibration_ui_node.cpp"
      LETBE_CALIBRATION_UI_LAUNCH_PATH="${CMAKE_CURRENT_SOURCE_DIR}/launch/calibration_ui.launch"
    )
  endif()

  catkin_add_gtest(test_motion_result test/test_motion_result.cpp)
  if(TARGET test_motion_result)
    target_link_libraries(test_motion_result letbe_core)
  endif()

  catkin_add_gtest(test_arrival_monitor test/test_arrival_monitor.cpp)
  if(TARGET test_arrival_monitor)
    target_link_libraries(test_arrival_monitor letbe_core)
  endif()

  catkin_add_gtest(test_motion_sequence test/test_motion_sequence.cpp)
  if(TARGET test_motion_sequence)
    target_link_libraries(test_motion_sequence letbe_core)
  endif()

  catkin_add_gtest(test_pipeline_start_gate test/test_pipeline_start_gate.cpp)
  if(TARGET test_pipeline_start_gate)
    target_link_libraries(test_pipeline_start_gate letbe_core)
  endif()

  catkin_add_gtest(test_joint_transfer_candidates
                   test/test_joint_transfer_candidates.cpp)
  if(TARGET test_joint_transfer_candidates)
    target_link_libraries(test_joint_transfer_candidates letbe_core)
  endif()

  catkin_add_gtest(test_yaw_candidates test/test_yaw_candidates.cpp)
  if(TARGET test_yaw_candidates)
    target_link_libraries(test_yaw_candidates letbe_core)
  endif()

  catkin_add_gtest(test_pick_place_waypoints
                   test/test_pick_place_waypoints.cpp)
  if(TARGET test_pick_place_waypoints)
    target_link_libraries(test_pick_place_waypoints letbe_core)
  endif()

  catkin_add_gtest(test_run_attempt_latch
                   test/test_run_attempt_latch.cpp)
  if(TARGET test_run_attempt_latch)
    target_link_libraries(test_run_attempt_latch letbe_core)
  endif()

  catkin_add_gtest(test_execution_approval_gate
                   test/test_execution_approval_gate.cpp)
  if(TARGET test_execution_approval_gate)
    target_link_libraries(test_execution_approval_gate letbe_core)
  endif()

  catkin_add_gtest(test_execution_route test/test_execution_route.cpp)
  if(TARGET test_execution_route)
    target_link_libraries(test_execution_route letbe_core)
  endif()

  catkin_add_gtest(test_calibration_ui_transfer_controls
                   test/test_calibration_ui_transfer_controls.cpp)
  if(TARGET test_calibration_ui_transfer_controls)
    target_link_libraries(test_calibration_ui_transfer_controls letbe_core)
    target_compile_definitions(test_calibration_ui_transfer_controls PRIVATE
      LETBE_UI_NODE_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/calibration_ui_node.cpp"
      LETBE_RUN_HTML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/web/calibration_ui/run.html"
      LETBE_RUN_JS_PATH="${CMAKE_CURRENT_SOURCE_DIR}/web/calibration_ui/run.js"
      LETBE_PLANNER_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/planner_node.cpp"
      LETBE_FULL_SYSTEM_LAUNCH_PATH="${CMAKE_CURRENT_SOURCE_DIR}/launch/full_system.launch")
  endif()

  catkin_add_gtest(test_runtime_status_json
                   test/test_runtime_status_json.cpp)
  if(TARGET test_runtime_status_json)
    target_link_libraries(test_runtime_status_json letbe_core)
  endif()

  catkin_add_gtest(test_xarm_planning_client
                   test/test_xarm_planning_client.cpp)
  if(TARGET test_xarm_planning_client)
    target_link_libraries(test_xarm_planning_client letbe_core)
  endif()

  catkin_add_gtest(test_z_shape_reference_points test/test_z_shape_reference_points.cpp)
  if(TARGET test_z_shape_reference_points)
    target_compile_definitions(test_z_shape_reference_points PRIVATE
      LETBE_TEMPLATE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/t.txt"
    )
    target_link_libraries(test_z_shape_reference_points
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_required_precomputed_strategy test/test_required_precomputed_strategy.cpp)
  if(TARGET test_required_precomputed_strategy)
    target_compile_definitions(test_required_precomputed_strategy PRIVATE
      LETBE_TEMPLATE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/t.txt"
      LETBE_REQUIRED_PLAN_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/required_color_diversity_optimal_plan.txt"
    )
    target_link_libraries(test_required_precomputed_strategy
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_vision_report_io test/test_vision_report_io.cpp)
  if(TARGET test_vision_report_io)
    target_link_libraries(test_vision_report_io
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_vision_execution_gate test/test_vision_execution_gate.cpp)
  if(TARGET test_vision_execution_gate)
    target_link_libraries(test_vision_execution_gate
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_dataset_capture_gate
                   test/test_dataset_capture_gate.cpp)
  if(TARGET test_dataset_capture_gate)
    target_link_libraries(test_dataset_capture_gate letbe_core)
  endif()

  catkin_add_gtest(test_dataset_frame_buffer
                   test/test_dataset_frame_buffer.cpp)
  if(TARGET test_dataset_frame_buffer)
    target_link_libraries(test_dataset_frame_buffer
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_dataset_capture_record
                   test/test_dataset_capture_record.cpp)
  if(TARGET test_dataset_capture_record)
    target_link_libraries(test_dataset_capture_record
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_block_dataset_store
                   test/test_block_dataset_store.cpp)
  if(TARGET test_block_dataset_store)
    target_link_libraries(test_block_dataset_store
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_color_camera_control
                   test/test_color_camera_control.cpp)
  if(TARGET test_color_camera_control)
    target_link_libraries(test_color_camera_control letbe_core)
  endif()

  catkin_add_gtest(test_visual_tray_placement test/test_visual_tray_placement.cpp)
  if(TARGET test_visual_tray_placement)
    target_link_libraries(test_visual_tray_placement
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_replay_run_guard
    test/test_replay_run_guard.cpp
    src/replay_run_guard.cpp
  )

  catkin_add_gtest(test_circle_center_mvp
    test/test_circle_center_mvp.cpp
  )
  if(TARGET test_circle_center_mvp)
    target_compile_definitions(test_circle_center_mvp PRIVATE
      LETBE_CIRCLE_MVP_IMAGE="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/circle_mvp/raw_01.png"
    )
    target_link_libraries(test_circle_center_mvp
      letbe_calibration
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_circle_pick_extractor
    test/test_circle_pick_extractor.cpp
  )
  if(TARGET test_circle_pick_extractor)
    target_link_libraries(test_circle_pick_extractor
      letbe_calibration
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_tray_grid_mvp
    test/test_tray_grid_mvp.cpp
  )
  if(TARGET test_tray_grid_mvp)
    target_compile_definitions(test_tray_grid_mvp PRIVATE
      LETBE_TRAY_GRID_MVP_IMAGE="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/tray_mvp/raw_exp25_gain15.png"
      LETBE_TRAY_GRID_LIVE_FAILURE_IMAGE="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/tray_mvp/live_failure_exp25_gain15.jpg"
    )
    target_link_libraries(test_tray_grid_mvp
      letbe_calibration
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_manual_tray_corners
    test/test_manual_tray_corners.cpp
  )
  if(TARGET test_manual_tray_corners)
    target_link_libraries(test_manual_tray_corners
      letbe_calibration
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_xarm_prepared_move
    test/test_xarm_prepared_move.cpp
  )

  catkin_add_gtest(test_asymmetric_circle_grid
    test/test_asymmetric_circle_grid.cpp
  )
  if(TARGET test_asymmetric_circle_grid)
    target_link_libraries(test_asymmetric_circle_grid
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_hand_eye_dataset
    test/test_hand_eye_dataset.cpp
  )
  if(TARGET test_hand_eye_dataset)
    target_link_libraries(test_hand_eye_dataset
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_hand_eye_solver
    test/test_hand_eye_solver.cpp
  )
  if(TARGET test_hand_eye_solver)
    target_link_libraries(test_hand_eye_solver
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_tcp_calibration
    test/test_tcp_calibration.cpp
  )
  if(TARGET test_tcp_calibration)
    target_link_libraries(test_tcp_calibration
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_workplane_calibration
    test/test_workplane_calibration.cpp
  )
  if(TARGET test_workplane_calibration)
    target_link_libraries(test_workplane_calibration
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_pixel_to_base_projector
    test/test_pixel_to_base_projector.cpp
  )
  if(TARGET test_pixel_to_base_projector)
    target_link_libraries(test_pixel_to_base_projector
      letbe_core
      ${OpenCV_LIBRARIES}
    )
  endif()
endif()

install(TARGETS letbe_core letbe_calibration planner_node move_service_node vision_debug_node vision_report_capture_node vision_top_face_replay_node capture_frame_node block_dataset_capture_node circle_center_mvp_node tray_grid_mvp_node camera_to_arm_test_node tray_to_arm_test_node vision_pick_verify_node calibration_ui_node robotics_circle_grid_detect_node robotics_calibration_report_node bd_csv_inspect bd_pixel_picker bd_square_center_extract bd_xarm_get_pose_ros bd_planar_fit bd_height_fit
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch config data bd vision_report speed_report web
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES srv/Move_once.srv srv/RefineTopFace.srv
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/srv
)

catkin_install_python(PROGRAMS scripts/yolo_top_face_service_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS scripts/block_dataset_camera_guard.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
