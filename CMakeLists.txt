cmake_minimum_required(VERSION 3.16)
project(NurbsCanvas LANGUAGES CXX)

if(UNIX AND EXISTS "/usr/lib/x86_64-linux-gnu")
    set(CMAKE_BUILD_RPATH "/usr/lib/x86_64-linux-gnu")
    add_link_options(-Wl,--disable-new-dtags)
endif()

find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(Eigen3 REQUIRED)

add_executable(canvas src/main.cpp include/nurbs.h)
target_include_directories(canvas PRIVATE include)
target_compile_features(canvas PRIVATE cxx_std_17)
target_link_libraries(canvas PRIVATE Qt5::Widgets Eigen3::Eigen)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_nurbs.cpp")
    enable_testing()
    add_executable(test_nurbs tests/test_nurbs.cpp include/nurbs.h)
    target_include_directories(test_nurbs PRIVATE include)
    target_compile_features(test_nurbs PRIVATE cxx_std_17)
    target_link_libraries(test_nurbs PRIVATE Qt5::Core Eigen3::Eigen)
    add_test(NAME NurbsVerification COMMAND test_nurbs)
endif()
