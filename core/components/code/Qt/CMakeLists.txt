# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2014-2026 Johns Hopkins University

set (REQUIRED_CISST_LIBRARIES
     cisstCommon
     cisstVector
     cisstVectorQt
     cisstOSAbstraction
     cisstMultiTask
     cisstMultiTaskQt
     cisstParameterTypes
     cisstParameterTypesQt
)

# cisst
find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# for Qt generated header files
include_directories (${CMAKE_CURRENT_BINARY_DIR})
set (CMAKE_AUTOMOC ON)

add_library (sawForceDimensionSDKQt
             ${sawForceDimensionSDK_HEADER_DIR}/mtsForceDimensionQtWidget.h
             mtsForceDimensionQtWidget.cpp)
set_target_properties (sawForceDimensionSDKQt PROPERTIES
                       VERSION ${sawForceDimensionSDK_VERSION}
                       FOLDER "sawForceDimensionSDK")
target_link_libraries (sawForceDimensionSDKQt
                       ${cisst_LIBRARIES})

install (TARGETS sawForceDimensionSDKQt COMPONENT sawForceDimensionSDK-Qt
         RUNTIME DESTINATION bin
         LIBRARY DESTINATION lib
         ARCHIVE DESTINATION lib)
