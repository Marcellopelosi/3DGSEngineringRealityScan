# CMakeLists.txt for LichtFeld-Studio RealityScan Extension
#
# This project adds RealityScan CSV+PLY input format support to LichtFeld-Studio.
# It can be built standalone for the conversion tool, or integrated into the
# main LichtFeld-Studio build.

cmake_minimum_required(VERSION 3.20)
project(LichtFeldRealityScan VERSION 1.0.0 LANGUAGES CXX)

# Options
option(BUILD_STANDALONE_TOOL "Build standalone conversion tool" ON)
option(INTEGRATE_WITH_LICHTFELD "Build as part of LichtFeld-Studio" OFF)

# C++ Standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Add the loader library
add_subdirectory(src/loader)

# Build standalone conversion tool
if(BUILD_STANDALONE_TOOL)
    add_executable(realityscan_to_transforms
        tools/realityscan_to_transforms.cpp
    )
    target_link_libraries(realityscan_to_transforms PRIVATE realityscan_loader)

    # Install the tool
    install(TARGETS realityscan_to_transforms
        RUNTIME DESTINATION bin
    )
endif()

# When integrated with LichtFeld-Studio, export the library
if(INTEGRATE_WITH_LICHTFELD)
    # Add to parent's loader module
    target_link_libraries(loader PUBLIC realityscan_loader)
endif()

# Print configuration summary
message(STATUS "")
message(STATUS "LichtFeld-Studio RealityScan Extension")
message(STATUS "======================================")
message(STATUS "Version:            ${PROJECT_VERSION}")
message(STATUS "Build standalone:   ${BUILD_STANDALONE_TOOL}")
message(STATUS "Integrate:          ${INTEGRATE_WITH_LICHTFELD}")
message(STATUS "")
