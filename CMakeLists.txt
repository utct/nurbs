cmake_minimum_required(VERSION 3.16)
project(nurbs_haptics LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)   
if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif ()
if (CMAKE_BUILD_TYPE STREQUAL "Debug")
    message(WARNING "Debug build: surface evaluation is ~12x slower (sculpting stutters). "
                    "Use Release; in VS Code: CMake: Select Variant -> Release.")
endif ()

if (POLICY CMP0144)
    cmake_policy(SET CMP0144 NEW)
endif ()
set(CHAI3D_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/chai3d"
    CACHE PATH "CHAI3D source folder (the one containing build/)")
if (NOT EXISTS "${CHAI3D_ROOT}/build/chai3dConfig.cmake")
    message(FATAL_ERROR "CHAI3D is not built yet. From this folder run:\n"
        "  git submodule update --init\n"
        "  cmake -S chai3d -B chai3d/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5\n"
        "  cmake --build chai3d/build --target chai3d glfw -j 8")
endif ()
find_package(chai3d REQUIRED CONFIG PATHS "${CHAI3D_ROOT}/build" NO_DEFAULT_PATH)
find_package(GLFW   REQUIRED CONFIG PATHS "${CHAI3D_ROOT}/build/extras/GLFW" NO_DEFAULT_PATH)

# Settings every target needs to use CHAI3D (and GLFW for the window)
add_library(chai3d_deps INTERFACE)
target_include_directories(chai3d_deps INTERFACE src ${CHAI3D_INCLUDE_DIRS} ${GLFW_INCLUDE_DIRS}
    "${CHAI3D_ROOT}/externals/DHD/include")   # Force Dimension driver (Falcon)
target_link_directories(chai3d_deps INTERFACE ${CHAI3D_LIBRARY_DIRS})
target_compile_definitions(chai3d_deps INTERFACE ${CHAI3D_DEFINITIONS})
if (APPLE)
    target_compile_definitions(chai3d_deps INTERFACE MACOSX)
    target_compile_options(chai3d_deps INTERFACE -Wno-deprecated)
elseif (UNIX)
    target_compile_definitions(chai3d_deps INTERFACE LINUX)
endif ()
target_link_libraries(chai3d_deps INTERFACE ${CHAI3D_LIBRARIES} ${GLFW_LIBRARIES})

add_library(geometry STATIC src/BSpline.cpp src/Surface.cpp src/NurbsSurface.cpp src/ClosestPoint.cpp)
target_link_libraries(geometry PUBLIC chai3d_deps)

add_executable(nurbs-haptics src/main.cpp)
target_link_libraries(nurbs-haptics PRIVATE geometry)
