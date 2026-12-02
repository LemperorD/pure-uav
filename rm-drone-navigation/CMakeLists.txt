cmake_minimum_required(VERSION 3.16)
project(rm_drone_navigation LANGUAGES CXX)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)

option(RM_DRONE_WITH_GAZEBO "Build read-only Gazebo Harmonic adapters" OFF)

add_library(rm_drone_navigation
    src/core/frames.cpp
    src/core/pointcloud_transform.cpp
    src/core/pose_transform.cpp
    src/core/types.cpp
    src/sensor/depth_frame.cpp
    src/sensor/depth_projector.cpp
    src/pose/openvins_pose_source.cpp
    src/mapping/voxel_map.cpp
    src/mapping/raycaster.cpp
    src/mapping/occupancy_model.cpp
    src/mapping/rolling_map.cpp
    src/collision/collision_checker.cpp
    src/planning/grid_astar.cpp
    src/replanning/reactive_replanner.cpp
    src/trajectory/path_shortcut.cpp
    src/trajectory/path_smoothing.cpp
    src/trajectory/trajectory_parameterizer.cpp
)
target_compile_features(rm_drone_navigation PUBLIC cxx_std_17)
target_include_directories(rm_drone_navigation PUBLIC include)
target_link_libraries(rm_drone_navigation PUBLIC Eigen3::Eigen PRIVATE Threads::Threads)
set_target_properties(rm_drone_navigation PROPERTIES CXX_EXTENSIONS OFF)

if(RM_DRONE_WITH_GAZEBO)
    find_package(gz-transport13 REQUIRED)
    add_library(rm_drone_gazebo
        src/pose/gazebo_pose_source.cpp
        src/pose/gt_pose_source.cpp
        src/sensor/gazebo_depth_source.cpp
    )
    target_link_libraries(rm_drone_gazebo
        PUBLIC rm_drone_navigation
        PRIVATE gz-transport13::core Threads::Threads
    )
    set_target_properties(rm_drone_gazebo PROPERTIES CXX_EXTENSIONS OFF)

    add_executable(rmuc2025_depth_snapshot apps/rmuc2025_depth_snapshot.cpp)
    target_link_libraries(rmuc2025_depth_snapshot PRIVATE rm_drone_gazebo Threads::Threads)
    set_target_properties(rmuc2025_depth_snapshot PROPERTIES CXX_EXTENSIONS OFF)
endif()
