cmake_minimum_required(VERSION 3.20)
project(Physics3 LANGUAGES CXX)

find_package(SFML 2.6 COMPONENTS graphics window system REQUIRED)

add_executable(Physics3 main.cpp)
target_compile_features(Physics3 PRIVATE cxx_std_17)
target_link_libraries(Physics3 PRIVATE sfml-graphics sfml-window sfml-system)

if(MSVC)
    target_compile_options(Physics3 PRIVATE /W4 /utf-8)
else()
    target_compile_options(Physics3 PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(WIN32)
    add_custom_command(TARGET Physics3 POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:sfml-graphics> $<TARGET_FILE:sfml-window>
            $<TARGET_FILE:sfml-system> $<TARGET_FILE_DIR:Physics3>)
endif()

enable_testing()
add_test(NAME PhysicsChecks COMMAND Physics3 --check)
