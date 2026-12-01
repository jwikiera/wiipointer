cmake_minimum_required(VERSION 3.13)
project(wiipointer VERSION 0.1.0 LANGUAGES C)

include(GNUInstallDirs)
include(CTest)

set(WIIPOINTER_IS_LINUX OFF)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  set(WIIPOINTER_IS_LINUX ON)
endif()
option(WIIPOINTER_LINUX "Build the Linux backend and wiipointer-mouse" ${WIIPOINTER_IS_LINUX})
option(WIIPOINTER_X11 "Let wiipointer-mouse warp the pointer in X11 windows" ON)

# The pointer must be computed exactly as written: single precision, no fused multiply-add,
# no reassociation.
set(WIIPOINTER_FP_FLAGS)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  set(WIIPOINTER_FP_FLAGS -ffp-contract=off -fno-fast-math)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(i[3-6]86|x86)$")
    list(APPEND WIIPOINTER_FP_FLAGS -msse2 -mfpmath=sse)
  endif()
elseif(MSVC)
  set(WIIPOINTER_FP_FLAGS /fp:precise)
endif()

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  set(WIIPOINTER_WARNINGS -Wall -Wextra -pedantic)
endif()

add_library(wiipointer src/wiipointer.c)
target_include_directories(wiipointer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_compile_features(wiipointer PUBLIC c_std_99)
target_compile_options(wiipointer PRIVATE ${WIIPOINTER_FP_FLAGS} ${WIIPOINTER_WARNINGS})
find_library(MATH_LIBRARY m)
if(MATH_LIBRARY)
  target_link_libraries(wiipointer PUBLIC ${MATH_LIBRARY})
endif()
set_target_properties(wiipointer PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION ${PROJECT_VERSION_MAJOR})
install(TARGETS wiipointer EXPORT wiipointer-targets)
install(FILES include/wiipointer/wiipointer.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/wiipointer)

if(WIIPOINTER_LINUX)
  add_library(wiipointer-linux src/linux.c)
  target_link_libraries(wiipointer-linux PUBLIC wiipointer)
  target_compile_options(wiipointer-linux PRIVATE ${WIIPOINTER_WARNINGS})
  set_target_properties(wiipointer-linux PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION ${PROJECT_VERSION_MAJOR})
  install(TARGETS wiipointer-linux EXPORT wiipointer-targets)
  install(FILES include/wiipointer/linux.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/wiipointer)

  add_executable(wiipointer-mouse tools/mouse/main.c)
  target_link_libraries(wiipointer-mouse PRIVATE wiipointer-linux)
  target_compile_options(wiipointer-mouse PRIVATE ${WIIPOINTER_WARNINGS})
  if(WIIPOINTER_X11)
    find_package(X11)
    if(X11_FOUND)
      target_compile_definitions(wiipointer-mouse PRIVATE WITH_X11)
      target_include_directories(wiipointer-mouse PRIVATE ${X11_INCLUDE_DIR})
      target_link_libraries(wiipointer-mouse PRIVATE ${X11_X11_LIB})
    else()
      message(STATUS "X11 not found: wiipointer-mouse moves the pointer through uinput only")
    endif()
  endif()
  install(TARGETS wiipointer-mouse)
  set(WIIPOINTER_UDEV_RULES_DIR "${CMAKE_INSTALL_PREFIX}/lib/udev/rules.d" CACHE PATH
      "Where to install the udev rule (udev may not read /usr/local; /etc/udev/rules.d always works)")
  install(FILES udev/70-wiipointer.rules DESTINATION ${WIIPOINTER_UDEV_RULES_DIR})
  install(FILES examples/mouse.ini examples/hotline-miami.ini
          DESTINATION ${CMAKE_INSTALL_DATADIR}/wiipointer/examples)
endif()

install(EXPORT wiipointer-targets NAMESPACE wiipointer:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/wiipointer)
configure_file(cmake/wiipointer-config.cmake.in wiipointer-config.cmake @ONLY)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/wiipointer-config.cmake DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/wiipointer)
configure_file(cmake/wiipointer.pc.in wiipointer.pc @ONLY)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/wiipointer.pc DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig)

if(NINTENDO_WII)
  # Wii homebrew: cmake -B build-wii -DCMAKE_TOOLCHAIN_FILE=$DEVKITPRO/cmake/Wii.cmake
  add_library(wiipointer-ogc src/ogc.c)
  target_link_libraries(wiipointer-ogc PUBLIC wiipointer)
  target_compile_options(wiipointer-ogc PRIVATE ${WIIPOINTER_WARNINGS})
  install(TARGETS wiipointer-ogc EXPORT wiipointer-targets)
  install(FILES include/wiipointer/ogc.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/wiipointer)

  find_package(ZLIB REQUIRED)
  dkp_add_embedded_binary_library(wiipointer-vectors tests/data/bar_above.vec.gz tests/data/bar_below.vec.gz)
  add_executable(wiipointer-demo examples/wii/demo.c tests/replay.c)
  target_include_directories(wiipointer-demo PRIVATE tests)
  target_link_libraries(wiipointer-demo PRIVATE wiipointer-ogc wiipointer-vectors ZLIB::ZLIB)
  target_compile_options(wiipointer-demo PRIVATE ${WIIPOINTER_WARNINGS})
  ogc_create_dol(wiipointer-demo)
  # Homebrew Channel folder: copy sd/apps/wiipointer to the SD card's apps folder
  add_custom_command(TARGET wiipointer-demo POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/sd/apps/wiipointer
    COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_BINARY_DIR}/wiipointer-demo.dol ${CMAKE_CURRENT_BINARY_DIR}/sd/apps/wiipointer/boot.dol
    COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_SOURCE_DIR}/examples/wii/meta.xml ${CMAKE_CURRENT_SOURCE_DIR}/examples/wii/icon.png ${CMAKE_CURRENT_BINARY_DIR}/sd/apps/wiipointer/
    VERBATIM)
endif()

if(BUILD_TESTING AND NOT NINTENDO_WII)
  add_executable(test-vectors tests/vectors.c tests/replay.c)
  target_link_libraries(test-vectors PRIVATE wiipointer)
  add_test(NAME vectors-bar-above COMMAND test-vectors ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/bar_above.vec.gz)
  add_test(NAME vectors-bar-below COMMAND test-vectors ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/bar_below.vec.gz)

  add_executable(test-ogc-cal tests/ogc_cal.c)
  add_test(NAME ogc-calibration COMMAND test-ogc-cal)

  add_executable(test-unit tests/unit.c)
  target_link_libraries(test-unit PRIVATE wiipointer)
  add_test(NAME unit COMMAND test-unit)

  if(WIIPOINTER_LINUX)
    add_executable(test-linux tests/linux.c)
    target_link_libraries(test-linux PRIVATE wiipointer)
    add_test(NAME linux COMMAND test-linux)
  endif()
endif()
