add_subdirectory(mission)

add_library(guidance_sim_tools STATIC sim/guidance_sim_tools.cpp)
target_include_directories(
  guidance_sim_tools PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(guidance_sim_tools PUBLIC guidance_flight)

add_library(guidance_application STATIC startup/guidance_application.cpp)
target_include_directories(
  guidance_application PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(
  guidance_application PUBLIC guidance_sim_tools guidance_flight
)

add_executable(main main.cpp startup/app_options.cpp glue/guidance_session.cpp)
target_link_libraries(
  main PRIVATE communicate guidance_application mission_ports pure_depth_range
)
if(TARGET pure_vio_runtime)
  find_package(OpenCV 4 REQUIRED)
  add_library(
    target_adapter STATIC glue/camera_undistort.cpp glue/target_adapter.cpp
  )
  target_include_directories(
    target_adapter
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/src/common
           ${CMAKE_SOURCE_DIR}/src/guidance/flight ${OpenCV_INCLUDE_DIRS}
  )
  target_link_libraries(target_adapter PUBLIC guidance_flight ${OpenCV_LIBS})

  add_library(
    app_support STATIC app_config.cpp pose_gate.cpp glue/comm_imu_source.cpp
                       glue/mission_service.cpp
  )
  target_include_directories(
    app_support
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
           ${CMAKE_SOURCE_DIR}/src/vio/src
           ${CMAKE_SOURCE_DIR}/src/factory_core
  )
  target_link_libraries(
    app_support PUBLIC communicate pure_camera_config pure_vio_runtime mission_ports
                       target_adapter
  )
  add_subdirectory(../factory_core ${CMAKE_CURRENT_BINARY_DIR}/factory_core)
  target_sources(
    main PRIVATE runtime/uav_application.cpp runtime/landing_failsafe.cpp
                 startup/app_startup.cpp
  )
  target_link_libraries(main PRIVATE factory_core pure_camera_process)
  target_compile_definitions(main PRIVATE PURE_APP_HAS_VIO=1)
  if(TARGET camera_server)
    add_dependencies(main camera_server)
  endif()

  # 制导撞板专项测试：与 main 同一套机载栈，只换默认配置文件。
  # 目标名加 _flight 后缀避开 src/test 里已有的单测 test_guidance；
  # 产物名仍叫 bin/test_guidance（单测在 bin/test/test_guidance，互不覆盖）。
  add_executable(
    test_guidance_flight test_guidance.cpp startup/app_options.cpp
                         glue/guidance_session.cpp runtime/uav_application.cpp
                         runtime/landing_failsafe.cpp startup/app_startup.cpp
  )
  set_target_properties(
    test_guidance_flight PROPERTIES OUTPUT_NAME test_guidance
  )
  target_link_libraries(
    test_guidance_flight PRIVATE communicate guidance_application mission_ports
                                 pure_depth_range app_support
  )
  target_link_libraries(test_guidance_flight PRIVATE factory_core
                                                    pure_camera_process)
  target_compile_definitions(test_guidance_flight PRIVATE PURE_APP_HAS_VIO=1)
  if(TARGET camera_server)
    add_dependencies(test_guidance_flight camera_server)
  endif()
  if(TARGET detect_rt)
    add_dependencies(test_guidance_flight detect_rt)
  endif()
endif()

# VIO 接入的无硬件回归；不打开串口或相机。
if(TARGET app_support)
  add_executable(
    test_landing_failsafe
    ${CMAKE_SOURCE_DIR}/src/test/test_app/test_landing_failsafe.cpp
    runtime/landing_failsafe.cpp
  )
  target_include_directories(
    test_landing_failsafe PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
  )
  target_link_libraries(test_landing_failsafe PRIVATE communicate)
  add_test(NAME landing_failsafe COMMAND test_landing_failsafe)

  add_executable(
    test_target_adapter
    ${CMAKE_SOURCE_DIR}/src/test/test_app/test_target_adapter.cpp
  )
  target_link_libraries(test_target_adapter PRIVATE target_adapter)
  add_test(NAME target_adapter COMMAND test_target_adapter)

  add_executable(
    test_pose_gate ${CMAKE_SOURCE_DIR}/src/test/test_app/test_pose_gate.cpp
  )
  target_link_libraries(test_pose_gate PRIVATE app_support)
  add_test(NAME pose_gate COMMAND test_pose_gate)

  add_executable(
    test_heartbeat_wait
    ${CMAKE_SOURCE_DIR}/src/test/test_app/test_heartbeat_wait.cpp
  )
  target_link_libraries(test_heartbeat_wait PRIVATE app_support)
  add_test(NAME heartbeat_wait COMMAND test_heartbeat_wait)
endif()
if(TARGET detect_rt)
  # 检测通过 fork/exec 隔离；main 不链接推理库或 Orbbec 采集实现。
  add_dependencies(main detect_rt)
endif()

add_executable(guidance_example startup/guidance_example.cpp)
target_link_libraries(guidance_example PRIVATE guidance_application)

# 真机流程测试：只链接 communicate，不依赖相机 / VIO / 检测模块。
add_executable(test_drone test_drone.cpp)
target_link_libraries(test_drone PRIVATE communicate)

# 单进程融合真机测试：内嵌 AR0234 VIO + test_drone 起飞流程，共用同一条飞控串口。
if(TARGET app_support)
  add_executable(
    test_drone_vio test_drone_vio.cpp embedded_vio_feeder.cpp test_drone.cpp
  )
  target_compile_definitions(test_drone_vio PRIVATE PURE_TEST_DRONE_LIBRARY=1)
  if(PURE_VIO_PERF_FLAGS)
    target_compile_options(test_drone_vio PRIVATE ${PURE_VIO_PERF_FLAGS})
  endif()
  target_link_libraries(
    test_drone_vio PRIVATE app_support pure_vio_runtime pure_camera_process
  )
  set_target_properties(
    test_drone_vio PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin
  )
  if(TARGET camera_server)
    add_dependencies(test_drone_vio camera_server)
  endif()
  add_test(
    NAME test_drone_vio_config
    COMMAND $<TARGET_FILE:test_drone_vio> --check-config
  )
  set_tests_properties(
    test_drone_vio_config
    PROPERTIES WORKING_DIRECTORY ${CMAKE_SOURCE_DIR} TIMEOUT 15
  )
endif()

# 可执行文件统一放到 <仓库>/bin（与 test/CMakeLists.txt 的 TEST_OUTPUT_DIR 一致）， 这样文档里的
# `./bin/main` / `./bin/guidance_example` / `./bin/test_drone` 在 Windows 与 WSL
# 上都成立。
set_target_properties(
  main guidance_example test_drone PROPERTIES RUNTIME_OUTPUT_DIRECTORY
                                              ${CMAKE_SOURCE_DIR}/bin
)
if(TARGET test_guidance_flight)
  set_target_properties(
    test_guidance_flight PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin
  )
endif()

if(TARGET app_support)
  find_package(
    Python3
    COMPONENTS Interpreter
    REQUIRED
  )
  add_test(
    NAME app_config
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_SOURCE_DIR}/src/test/test_app/test_app_config.py
      $<TARGET_FILE:main> ${CMAKE_SOURCE_DIR}
  )
  set_tests_properties(app_config PROPERTIES TIMEOUT 30)
  add_test(
    NAME main_firmware
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_SOURCE_DIR}/src/test/test_app/test_main_firmware.py
      $<TARGET_FILE:main> ${CMAKE_SOURCE_DIR}
  )
  set_tests_properties(main_firmware PROPERTIES TIMEOUT 40)
endif()
