cmake_minimum_required(VERSION 3.20)
project(SzuYuehai LANGUAGES CXX)

if(NOT WIN32)
    message(FATAL_ERROR "This scene uses Win32, WGL, and Windows Imaging Component.")
endif()
enable_language(RC)

add_executable(SzuYuehai WIN32
    main.cpp scene.cpp campus_ground.cpp campus_landmarks.cpp campus_districts.cpp campus_exhibits.cpp
    campus_visits.cpp campus_swimming.cpp character.cpp scene_characters.cpp camera_obstacles.cpp renderer.cpp hud.cpp hud_map.cpp cursors/cursors.rc)
target_include_directories(SzuYuehai PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/cursors")
target_compile_features(SzuYuehai PRIVATE cxx_std_17)
target_compile_definitions(SzuYuehai PRIVATE UNICODE _UNICODE)
target_link_libraries(SzuYuehai PRIVATE opengl32 gdi32 user32 windowscodecs ole32 uuid shell32)
if(MSVC)
    target_compile_options(SzuYuehai PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:/W4;/utf-8>")
    set_property(TARGET SzuYuehai PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
elseif(MINGW)
    target_compile_options(SzuYuehai PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra>")
    target_link_options(SzuYuehai PRIVATE -municode -static)
endif()

# 直接修改贴图或着色器后也同步资源，不依赖 C++ 目标重新链接。
add_custom_target(SzuYuehaiResources
    COMMAND "${CMAKE_COMMAND}" -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/assets" "$<TARGET_FILE_DIR:SzuYuehai>/assets"
    COMMAND "${CMAKE_COMMAND}" -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/shaders" "$<TARGET_FILE_DIR:SzuYuehai>/shaders"
    VERBATIM)
add_dependencies(SzuYuehai SzuYuehaiResources)

option(BUILD_TESTING "Build the tools regression checks" OFF)
include(CTest)
if(BUILD_TESTING)
    add_subdirectory(tools)
endif()
