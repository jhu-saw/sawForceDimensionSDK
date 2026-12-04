# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2016-2026 Johns Hopkins University

cmake_minimum_required(VERSION 3.10)
project (sawForceDimensionSDKCore VERSION 2.2.0)

find_package (cisst 1.5 REQUIRED)
cisst_cpack_settings (
  VENDOR "JHU"
  MAINTAINER "anton.deguet@jhu.edu")

add_subdirectory (components)

set (sawForceDimensionSDK_DIR "${sawForceDimensionSDKCore_BINARY_DIR}/components")
add_subdirectory (examples)
add_subdirectory (share)

include (CPack)
cpack_add_component (sawForceDimensionSDK)
cpack_add_component (sawForceDimensionSDK-dev
                     DEPENDS sawForceDimensionSDK)
cpack_add_component (sawForceDimensionSDK-Qt
                     DEPENDS sawForceDimensionSDK)
cpack_add_component (sawForceDimensionSDK-Examples
                     DEPENDS sawForceDimensionSDK sawForceDimensionSDK-Qt)
cpack_add_component (sawForceDimensionSDK-Share
                     DEPENDS sawForceDimensionSDK sawForceDimensionSDK-Share)
