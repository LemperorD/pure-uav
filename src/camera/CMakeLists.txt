# camera_server：唯一相机采集进程（AR0234 UVC 双目 + 帧内嵌 IMU）。
find_package(OpenCV 4 REQUIRED)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(uvc_camera STATIC uvc_camera.cpp embedded_imu.cpp)
target_include_directories(
  uvc_camera PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/src/common
                    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(uvc_camera PUBLIC ${OpenCV_LIBS} Threads::Threads)

add_executable(camera_server camera_server_main.cpp frame_publisher.cpp)
if(PURE_VIO_PERF_FLAGS)
  target_compile_options(camera_server PRIVATE ${PURE_VIO_PERF_FLAGS})
endif()
target_include_directories(
  camera_server
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/src/common
          ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(
  camera_server PRIVATE pure_camera_config pure_camera_ipc uvc_camera
                        ${OpenCV_LIBS} yaml-cpp Threads::Threads
)
set_target_properties(
  camera_server PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin
)
if(TARGET vio_live)
  add_dependencies(vio_live camera_server)
endif()
if(TARGET vio_bench)
  add_dependencies(vio_bench camera_server)
endif()

# ---------------------------------------------------------------------------
# sim_camera_server：Gazebo 相机 -> V3 共享内存（仅仿真构建；需要 gz-transport）。
# ---------------------------------------------------------------------------
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(GZ_TRANSPORT QUIET IMPORTED_TARGET gz-transport13)
  pkg_check_modules(GZ_MSGS QUIET IMPORTED_TARGET gz-msgs10)
endif()
if(TARGET PkgConfig::GZ_TRANSPORT AND TARGET PkgConfig::GZ_MSGS)
  add_executable(sim_camera_server sim_camera_server.cpp)
  target_include_directories(
    sim_camera_server
    PRIVATE ${CMAKE_SOURCE_DIR}/src/common
            ${CMAKE_SOURCE_DIR}/src/detection-rt/include
            ${CMAKE_SOURCE_DIR}/src/camera
  )
  target_link_libraries(
    sim_camera_server PRIVATE pure_camera_ipc PkgConfig::GZ_TRANSPORT
                              PkgConfig::GZ_MSGS
  )
  set_target_properties(
    sim_camera_server PROPERTIES RUNTIME_OUTPUT_DIRECTORY
                                 ${CMAKE_SOURCE_DIR}/bin
  )
  message(STATUS "sim_camera_server: enabled (gz-transport13)")
else()
  message(
    STATUS "sim_camera_server: skipped (gz-transport13/gz-msgs10 not found)"
  )
endif()
