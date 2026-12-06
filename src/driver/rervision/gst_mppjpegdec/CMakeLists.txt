cmake_minimum_required(VERSION 3.16)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(gst_mppjpegdec LANGUAGES C)
  if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  endif()
  enable_testing()
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED IMPORTED_TARGET gstreamer-1.0)
find_package(JPEG REQUIRED)

add_library(gstmppjpegdec MODULE gst_mppjpegdec.c)
set_target_properties(
  gstmppjpegdec
  PROPERTIES PREFIX "lib"
             C_STANDARD 11
             C_STANDARD_REQUIRED ON
             C_VISIBILITY_PRESET default
)
target_compile_options(gstmppjpegdec PRIVATE -O3 -Wall -Wextra -Werror)
target_link_libraries(gstmppjpegdec PRIVATE PkgConfig::GST JPEG::JPEG)

if(NOT CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set_target_properties(
    gstmppjpegdec
    PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/lib/gstreamer-1.0"
  )
endif()

pkg_check_modules(GST_APP QUIET IMPORTED_TARGET gstreamer-app-1.0)
if(GST_APP_FOUND)
  add_executable(test_mppjpegdec test_mppjpegdec.c)
  set_target_properties(
    test_mppjpegdec
    PROPERTIES C_STANDARD 11
               C_STANDARD_REQUIRED ON
  )
  target_compile_options(test_mppjpegdec PRIVATE -O2 -Wall -Wextra -Werror)
  target_link_libraries(
    test_mppjpegdec PRIVATE PkgConfig::GST PkgConfig::GST_APP JPEG::JPEG
  )
  add_dependencies(test_mppjpegdec gstmppjpegdec)
  add_test(
    NAME mppjpegdec_shim
    COMMAND
      ${CMAKE_COMMAND} -E env
      "GST_PLUGIN_PATH=$<TARGET_FILE_DIR:gstmppjpegdec>"
      $<TARGET_FILE:test_mppjpegdec>
  )
  set_tests_properties(mppjpegdec_shim PROPERTIES TIMEOUT 30)
endif()
