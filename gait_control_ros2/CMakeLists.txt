cmake_minimum_required(VERSION 3.10)
project(gait_control_ros2)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pavlov_mini_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)

set(QPOASES_DIR "${CMAKE_CURRENT_SOURCE_DIR}/vendor/qpOASES")
add_library(qpoases_vendor STATIC
  ${QPOASES_DIR}/src/BLASReplacement.cpp
  ${QPOASES_DIR}/src/Bounds.cpp
  ${QPOASES_DIR}/src/Constraints.cpp
  ${QPOASES_DIR}/src/Flipper.cpp
  ${QPOASES_DIR}/src/Indexlist.cpp
  ${QPOASES_DIR}/src/LAPACKReplacement.cpp
  ${QPOASES_DIR}/src/Matrices.cpp
  ${QPOASES_DIR}/src/MessageHandling.cpp
  ${QPOASES_DIR}/src/OQPinterface.cpp
  ${QPOASES_DIR}/src/Options.cpp
  ${QPOASES_DIR}/src/QProblem.cpp
  ${QPOASES_DIR}/src/QProblemB.cpp
  ${QPOASES_DIR}/src/SQProblem.cpp
  ${QPOASES_DIR}/src/SolutionAnalysis.cpp
  ${QPOASES_DIR}/src/SubjectTo.cpp
  ${QPOASES_DIR}/src/Utils.cpp
)
target_include_directories(qpoases_vendor PUBLIC ${QPOASES_DIR}/include)
target_compile_definitions(qpoases_vendor PUBLIC __SUPPRESSANYOUTPUT__)

add_executable(gait_control_node
  src/gait_control_node.cpp
  src/kinematics.cpp
  src/feet_trajectory.cpp
  src/polygon_support.cpp
  src/contact_detection.cpp
  src/torque_controller.cpp
  src/QuadProgPP.cpp
  src/Chameleon.cpp
  src/ConfigFile.cpp
  src/state_estimation.cpp
  src/predictive_model_control.cpp
  src/filterSmooth.cpp
)
target_include_directories(gait_control_node PRIVATE include)
target_link_libraries(gait_control_node PRIVATE qpoases_vendor Eigen3::Eigen)
target_link_libraries(gait_control_node PRIVATE
  ament_index_cpp::ament_index_cpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${pavlov_mini_msgs_TARGETS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  tf2::tf2
  tf2_eigen::tf2_eigen
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  urdf::urdf
)

install(TARGETS gait_control_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY gaits sequences DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/simulate_imu_node.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/parse_gait.py DESTINATION share/${PROJECT_NAME}/scripts)
install(FILES vendor/qpOASES/LICENSE DESTINATION share/${PROJECT_NAME}/licenses)

add_executable(bori_controller src/bori_node.cpp src/kinematics.cpp)
target_include_directories(bori_controller PRIVATE include)
target_link_libraries(bori_controller PRIVATE Eigen3::Eigen rclcpp::rclcpp urdf::urdf
  ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${pavlov_mini_msgs_TARGETS})
install(TARGETS bori_controller DESTINATION lib/${PROJECT_NAME})

add_executable(bori_sample src/bori_sample.cpp src/kinematics.cpp)
target_include_directories(bori_sample PRIVATE include)
target_link_libraries(bori_sample PRIVATE Eigen3::Eigen rclcpp::rclcpp urdf::urdf ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS} ${pavlov_mini_msgs_TARGETS})
install(TARGETS bori_sample DESTINATION lib/${PROJECT_NAME})

ament_package()
