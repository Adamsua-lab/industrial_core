cmake_minimum_required(VERSION 3.8)

project(industrial_utils)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(urdf REQUIRED)


include_directories(include)

add_library(${PROJECT_NAME} src/param_utils.cpp src/utils.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} rclcpp urdf)


if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(param_regression test/param_regression.cpp)
    ament_target_dependencies(param_regression rclcpp urdf)
    target_link_libraries(param_regression ${PROJECT_NAME})
    ament_add_gtest(utest_inds_utils test/utest.cpp)
    ament_target_dependencies(utest_inds_utils rclcpp urdf)
    target_link_libraries(utest_inds_utils ${PROJECT_NAME})
endif()


install(
    TARGETS ${PROJECT_NAME}
    EXPORT industrial_utilsTargets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)

install(
    DIRECTORY include/${PROJECT_NAME}/
    DESTINATION include/${PROJECT_NAME})

ament_export_targets(industrial_utilsTargets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(rclcpp urdf)

ament_package()
