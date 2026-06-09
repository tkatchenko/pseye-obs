cmake_minimum_required(VERSION 4.0)

set(CMAKE_XCODE_GENERATE_TOP_LEVEL_PROJECT_ONLY TRUE)
set(CMAKE_OSX_DEPLOYMENT_TARGET "15.0" CACHE STRING "Minimum macOS version" FORCE)

project(PSEyeOBSPlugin LANGUAGES C CXX OBJCXX)

set(PSEYE_OBS_APP "/Applications/OBS.app" CACHE PATH "OBS Studio app bundle used for libobs.framework")
set(PSEYE_OBS_SOURCE_DIR "" CACHE PATH "OBS Studio source checkout used for plugin headers")
set(PSEYE_SIMDE_SOURCE_DIR "" CACHE PATH "simde source checkout used by OBS headers")

if(NOT PSEYE_OBS_SOURCE_DIR AND EXISTS "/private/tmp/obs-studio-32.1.2/libobs/obs-module.h")
    set(PSEYE_OBS_SOURCE_DIR "/private/tmp/obs-studio-32.1.2" CACHE PATH "OBS Studio source checkout used for plugin headers" FORCE)
endif()

if(NOT PSEYE_SIMDE_SOURCE_DIR AND EXISTS "/private/tmp/simde-master/simde/x86/sse2.h")
    set(PSEYE_SIMDE_SOURCE_DIR "/private/tmp/simde-master" CACHE PATH "simde source checkout used by OBS headers" FORCE)
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)

find_library(LIBUSB_STATIC_LIBRARY
    NAMES libusb-1.0.a
    PATHS ${LIBUSB_LIBRARY_DIRS}
    NO_DEFAULT_PATH
    REQUIRED
)

find_path(PSEYE_OBS_INCLUDE_DIR
    NAMES obs-module.h
    PATHS "${PSEYE_OBS_SOURCE_DIR}/libobs"
    NO_DEFAULT_PATH
    REQUIRED
)

find_library(PSEYE_LIBOBS_FRAMEWORK
    NAMES libobs
    PATHS "${PSEYE_OBS_APP}/Contents/Frameworks"
    NO_DEFAULT_PATH
    REQUIRED
)

file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/obsconfig.h"
"#pragma once
#define OBS_INSTALL_PREFIX \"${PSEYE_OBS_APP}/Contents/Resources\"
#define OBS_DATA_PATH \"data\"
#define OBS_PLUGIN_PATH \"obs-plugins\"
#define OBS_PLUGIN_DESTINATION \"obs-plugins\"
#define OBS_RELEASE_CANDIDATE 0
#define OBS_BETA 0
")

add_library(pseye-obs MODULE
    obs-plugin/pseye_backend_usb.cpp
    obs-plugin/pseye_macos.mm
    obs-plugin/pseye_obs_plugin.cpp
)

target_compile_features(pseye-obs PRIVATE cxx_std_17)

target_include_directories(pseye-obs PRIVATE
    "${PSEYE_OBS_INCLUDE_DIR}"
    "${PSEYE_OBS_SOURCE_DIR}/libobs"
    "${PSEYE_OBS_SOURCE_DIR}/libobs/graphics"
    "${PSEYE_OBS_SOURCE_DIR}/libobs/media-io"
    "${PSEYE_OBS_SOURCE_DIR}/libobs/util"
    "${PSEYE_SIMDE_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/obs-plugin"
    ${LIBUSB_INCLUDE_DIRS}
    "${CMAKE_CURRENT_BINARY_DIR}"
)

target_link_libraries(pseye-obs PRIVATE
    "${PSEYE_LIBOBS_FRAMEWORK}"
    "${LIBUSB_STATIC_LIBRARY}"
    "-framework CoreFoundation"
    "-framework Foundation"
    "-framework IOKit"
    "-framework Security"
    objc
)

set_target_properties(pseye-obs PROPERTIES
    BUNDLE TRUE
    BUNDLE_EXTENSION "plugin"
    OUTPUT_NAME "pseye-obs"
    PREFIX ""
    MACOSX_BUNDLE_INFO_PLIST "${CMAKE_CURRENT_SOURCE_DIR}/obs-plugin/Info.plist.in"
    XCODE_ATTRIBUTE_PRODUCT_BUNDLE_IDENTIFIER "com.tommy.pseye.obs-plugin"
    XCODE_ATTRIBUTE_CODE_SIGN_IDENTITY "-"
    XCODE_ATTRIBUTE_CODE_SIGN_STYLE "Manual"
    XCODE_ATTRIBUTE_LD_RUNPATH_SEARCH_PATHS "${PSEYE_OBS_APP}/Contents/Frameworks"
)
