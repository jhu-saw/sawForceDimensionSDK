# SPDX-License-Identifier: MIT OR LicenseRef-CISST

cmake_minimum_required (VERSION 3.10)
project (sawForceDimensionSDKInitProbe LANGUAGES CXX)

# Standalone diagnostic using cisstCommon and the Force Dimension SDK.
find_package (cisst 1.5 REQUIRED COMPONENTS cisstCommon)
set (force_dimension_sdk_DIR "" CACHE PATH "Force Dimension SDK root")
find_path (FD_INCLUDE_DIR dhdc.h HINTS ${force_dimension_sdk_DIR}/include)
find_library (FD_DRD_LIBRARY drd HINTS
  ${force_dimension_sdk_DIR}/lib/release/lin-x86_64-gcc
  ${force_dimension_sdk_DIR}/lib/release/lin-x86_64)
find_library (FD_DHD_LIBRARY dhd HINTS
  ${force_dimension_sdk_DIR}/lib/release/lin-x86_64-gcc
  ${force_dimension_sdk_DIR}/lib/release/lin-x86_64)
if (NOT FD_INCLUDE_DIR OR NOT FD_DRD_LIBRARY OR NOT FD_DHD_LIBRARY)
  message (FATAL_ERROR "Set force_dimension_sdk_DIR to the SDK installation")
endif ()
find_package (Threads REQUIRED)
find_library (USB_LIBRARY usb-1.0)
if (NOT USB_LIBRARY)
  message (FATAL_ERROR "libusb-1.0 development library is required")
endif ()

add_executable (sawForceDimensionSDKInitProbe main.cpp)
target_compile_features (sawForceDimensionSDKInitProbe PRIVATE cxx_std_11)
target_include_directories (sawForceDimensionSDKInitProbe PRIVATE ${FD_INCLUDE_DIR})
target_link_libraries (sawForceDimensionSDKInitProbe PRIVATE
  ${FD_DRD_LIBRARY} ${FD_DHD_LIBRARY} ${USB_LIBRARY} cisst::cisstCommon Threads::Threads ${CMAKE_DL_LIBS})
