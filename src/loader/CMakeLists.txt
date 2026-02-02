# CMakeLists.txt for RealityScan loader module
# This file integrates the RealityScan CSV+PLY loader with LichtFeld-Studio

cmake_minimum_required(VERSION 3.20)

# Define the RealityScan loader library
add_library(realityscan_loader STATIC
    realityscan_loader.cpp
    realityscan_loader.h
    realityscan_integration.cpp
    realityscan_integration.h
)

target_include_directories(realityscan_loader PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

# C++17 or higher required for std::filesystem and std::optional
target_compile_features(realityscan_loader PUBLIC cxx_std_17)

# Find nlohmann_json (required for transforms.json export)
find_package(nlohmann_json 3.9 QUIET)
if(nlohmann_json_FOUND)
    target_link_libraries(realityscan_loader PUBLIC nlohmann_json::nlohmann_json)
else()
    # Try to use header-only version from external/
    if(EXISTS "${CMAKE_SOURCE_DIR}/external/json/single_include")
        target_include_directories(realityscan_loader PUBLIC
            ${CMAKE_SOURCE_DIR}/external/json/single_include
        )
    else()
        message(STATUS "nlohmann_json not found, will use system include path")
    endif()
endif()

# Optional: stb_image for automatic image dimension detection
find_path(STB_IMAGE_INCLUDE_DIR stb_image.h PATHS
    ${CMAKE_SOURCE_DIR}/external/stb
    /usr/include/stb
    /usr/local/include/stb
)
if(STB_IMAGE_INCLUDE_DIR)
    target_include_directories(realityscan_loader PRIVATE ${STB_IMAGE_INCLUDE_DIR})
    target_compile_definitions(realityscan_loader PRIVATE LICHTFELD_HAS_STB_IMAGE)
    message(STATUS "Found stb_image: ${STB_IMAGE_INCLUDE_DIR}")
endif()

# Compiler warnings
if(MSVC)
    target_compile_options(realityscan_loader PRIVATE /W4)
else()
    target_compile_options(realityscan_loader PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Export targets for use by parent project
set_target_properties(realityscan_loader PROPERTIES
    EXPORT_NAME RealityScanLoader
    POSITION_INDEPENDENT_CODE ON
)
