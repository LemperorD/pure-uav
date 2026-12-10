# camera_server：唯一 Orbbec 采集进程。 vio_camera 只在 PURE_VIO_BUILD_LIVE 启用（且能找到
# OrbbecSDK/MAVLink）时存在， 因此本目录必须放在 add_subdirectory(vio) 之后。
if(NOT TARGET vio_camera)
  message(STATUS "camera_server: skipped (vio_camera target unavailable)")
  return()
endif()

find_package(OpenCV 4 REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(camera_server camera_server_main.cpp frame_publisher.cpp)
if(PURE_VIO_PERF_FLAGS)
  target_compile_options(camera_server PRIVATE ${PURE_VIO_PERF_FLAGS})
endif()
target_include_directories(
  camera_server
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/src/common
          ${CMAKE_SOURCE_DIR}/src/vio/src ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(
  camera_server PRIVATE pure_camera_config pure_camera_ipc vio_camera
                        ${OpenCV_LIBS}
)

# 相机服务直接链接 OrbbecSDK，把 SDK 目录写进 RPATH，运行时无需 LD_LIBRARY_PATH。
set(_orbbec_rpath
    "${CMAKE_SOURCE_DIR}/src/driver/orbbec/lib/${CMAKE_SYSTEM_PROCESSOR}"
    "${CMAKE_SOURCE_DIR}/src/driver/orbbec/lib"
)
set_target_properties(
  camera_server
  PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin
             BUILD_RPATH "${_orbbec_rpath}"
             INSTALL_RPATH "${_orbbec_rpath}"
)
if(TARGET vio_live)
  add_dependencies(vio_live camera_server)
endif()

# ---------------------------------------------------------------------------
# sim_camera_server：Gazebo 相机 -> V2 共享内存（仅仿真构建；需要 gz-transport）。 不改变
# camera_server 的 Orbbec 路径，只用同一份 camera_frame.hpp 协议。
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
