cmake_minimum_required(VERSION 3.16)

# This directory can be built standalone or opted into from the root project.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(prbs_isid_experiment LANGUAGES C)
    set(CMAKE_C_STANDARD 11)
    set(CMAKE_C_STANDARD_REQUIRED ON)
    set(CMAKE_C_EXTENSIONS OFF)
    option(YAW_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
    include(CTest)
endif()

add_library(prbs_isid STATIC
    src/prbs_excitation.c
    src/nonparametric_id.c
    src/parametric_isid.c
    src/prbs_isid.c
)
target_include_directories(prbs_isid PUBLIC include)
target_link_libraries(prbs_isid PUBLIC m)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(prbs_isid PRIVATE -Wall -Wextra -Wpedantic
        -Werror -Wconversion -Wshadow)
    if(YAW_SANITIZERS)
        target_compile_options(prbs_isid PUBLIC
            -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(prbs_isid PUBLIC -fsanitize=address,undefined)
    endif()
endif()

add_executable(host_id_check examples/host_id_check.c)
target_link_libraries(host_id_check PRIVATE prbs_isid)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(host_id_check PRIVATE -Wall -Wextra -Wpedantic
        -Werror -Wconversion -Wshadow)
endif()

if(BUILD_TESTING)
    foreach(suite IN ITEMS prbs_isid prbs_windows)
        add_executable(test_${suite} tests/test_${suite}.c)
        target_link_libraries(test_${suite} PRIVATE prbs_isid)
        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(test_${suite} PRIVATE -Wall -Wextra -Wpedantic
                -Werror -Wconversion -Wshadow -UNDEBUG)
        endif()
        add_test(NAME ${suite} COMMAND test_${suite})
    endforeach()
endif()
