cmake_minimum_required(VERSION 3.8)
project(qpoases VERSION 3.1.0 LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
add_library(qpoases
  src/BLASReplacement.cpp src/Bounds.cpp src/Constraints.cpp src/Flipper.cpp
  src/Indexlist.cpp src/LAPACKReplacement.cpp src/Matrices.cpp
  src/MessageHandling.cpp src/OQPinterface.cpp src/Options.cpp
  src/QProblem.cpp src/QProblemB.cpp src/SQProblem.cpp
  src/SolutionAnalysis.cpp src/SubjectTo.cpp src/Utils.cpp)
target_include_directories(qpoases PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(qpoases PUBLIC cxx_std_11)
target_compile_definitions(qpoases PRIVATE __SUPPRESSANYOUTPUT__)
install(TARGETS qpoases EXPORT export_qpoases ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_qpoases HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_package()
