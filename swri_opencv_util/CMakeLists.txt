cmake_minimum_required(VERSION 3.14.4)
project(swri_opencv_util)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED core imgproc highgui)
# OpenCV 5 moved some of the imgproc module into a new geometry module.
set(OPENCV_GEOMETRY_TARGET "")
if(OpenCV_VERSION VERSION_GREATER_EQUAL "5.0.0")
  find_package(OpenCV REQUIRED geometry)
  set(OPENCV_GEOMETRY_TARGET opencv_geometry)
endif()
find_package(swri_math_util REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/blend.cpp
  src/models.cpp
  src/model_fit.cpp
  src/convert.cpp)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(${PROJECT_NAME} PUBLIC
  opencv_core
  ${swri_math_util_TARGETS})
target_link_libraries(${PROJECT_NAME} PRIVATE
  opencv_imgproc
  ${OPENCV_GEOMETRY_TARGET}
)

# ShowScaled() opens HighGUI windows, so it lives in its own library.  HighGUI
# loads its GUI toolkit (Qt5 on Ubuntu) as soon as it is linked, and a Qt6
# application that merely links swri_opencv_util would otherwise end up with
# both Qt versions in one process.
add_library(${PROJECT_NAME}_show SHARED
  src/show.cpp)

target_include_directories(${PROJECT_NAME}_show PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(${PROJECT_NAME}_show PUBLIC
  opencv_core)
target_link_libraries(${PROJECT_NAME}_show PRIVATE
  opencv_highgui
  opencv_imgproc
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)

install(TARGETS ${PROJECT_NAME}_show
  EXPORT export_${PROJECT_NAME}_show
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)

# Kept out of ament_export_targets() so it is not added to
# ${PROJECT_NAME}_TARGETS; downstream packages opt in by linking
# swri_opencv_util::swri_opencv_util_show.  The config extras load it.
install(EXPORT export_${PROJECT_NAME}_show
  NAMESPACE ${PROJECT_NAME}::
  DESTINATION share/${PROJECT_NAME}/cmake)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(ament_cmake OpenCV swri_math_util)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Parse .h headers as C++ rather than C.
  set(ament_cmake_cppcheck_LANGUAGE "c++")
  set(ament_cmake_uncrustify_ADDITIONAL_ARGS LANGUAGE CPP)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_blend test/test_blend.cpp)
  target_link_libraries(test_blend ${PROJECT_NAME})

  ament_add_gtest(test_convert test/test_convert.cpp)
  target_link_libraries(test_convert ${PROJECT_NAME})

  ament_add_gtest(test_model_fit test/test_model_fit.cpp)
  target_link_libraries(test_model_fit ${PROJECT_NAME})

  ament_add_gtest(test_models test/test_models.cpp)
  target_link_libraries(test_models ${PROJECT_NAME})
endif()

ament_package(CONFIG_EXTRAS cmake/${PROJECT_NAME}-extras.cmake)
