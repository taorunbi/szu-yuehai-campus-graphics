# CPU-only checks exercise the actual scene and character implementation.
set(scene_root "${CMAKE_CURRENT_SOURCE_DIR}/..")
add_library(campus_check_core STATIC
    ../camera_obstacles.cpp ../scene.cpp ../scene_characters.cpp ../character.cpp
    ../campus_ground.cpp ../campus_landmarks.cpp ../campus_districts.cpp
    ../campus_exhibits.cpp ../campus_visits.cpp ../campus_swimming.cpp)
target_include_directories(campus_check_core PUBLIC "${scene_root}")
target_compile_features(campus_check_core PUBLIC cxx_std_17)
if(MSVC)
    # Release normally defines NDEBUG; these checks rely on assert().
    target_compile_options(campus_check_core PUBLIC /utf-8 /UNDEBUG)
    set_property(TARGET campus_check_core PROPERTY
        MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
else()
    target_compile_options(campus_check_core PUBLIC -UNDEBUG)
endif()

file(GLOB check_sources CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/*_check.cpp")
foreach(check_source IN LISTS check_sources)
    get_filename_component(check_name "${check_source}" NAME_WE)
    add_executable("${check_name}" "${check_source}")
    target_link_libraries("${check_name}" PRIVATE campus_check_core)
    if(MSVC)
        set_property(TARGET "${check_name}" PROPERTY
            MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
    endif()
    set(check_args)
    if(check_name MATCHES "^(campus_camera|guide_motion|scene_character)_check$")
        set(check_args assets/characters)
    elseif(check_name STREQUAL "character_check")
        set(check_args assets/characters/athlete_male.skin)
    elseif(check_name STREQUAL "locomotion_check")
        set(check_args assets/characters/nilou.skin)
    endif()
    add_test(NAME "${check_name}" COMMAND "${check_name}" ${check_args})
    set_tests_properties("${check_name}" PROPERTIES
        WORKING_DIRECTORY "${scene_root}" TIMEOUT 180)
endforeach()

find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME python_tools COMMAND "${Python3_EXECUTABLE}"
    -m unittest discover -v -s tools -p "test_*.py")
set_tests_properties(python_tools PROPERTIES
    WORKING_DIRECTORY "${scene_root}" TIMEOUT 180)
