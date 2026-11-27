cmake_minimum_required(VERSION 3.16)
project(blob CXX C)
set(CMAKE_CXX_STANDARD 17)

# GLFW 和 GLM 用 vcpkg 装：vcpkg install glfw3 glm
find_package(glfw3 CONFIG REQUIRED)
find_package(glm CONFIG REQUIRED)

add_executable(blob main.cpp glad/src/glad.c)
target_include_directories(blob PRIVATE glad/include ${CMAKE_SOURCE_DIR})
target_link_libraries(blob PRIVATE glfw glm::glm dwmapi)  # dwmapi：跟桌面合成器对齐帧节拍
if(MSVC)
  target_compile_options(blob PRIVATE /utf-8)
  target_compile_definitions(blob PRIVATE NOMINMAX)  # 防止 windows.h 的 min/max 宏破坏 std::min/std::max
  set_target_properties(blob PROPERTIES WIN32_EXECUTABLE ON LINK_FLAGS "/ENTRY:mainCRTStartup")
endif()

# 图片和音效复制到 exe 旁边
file(GLOB ASSETS ${CMAKE_SOURCE_DIR}/assets/*)
add_custom_command(TARGET blob POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different ${ASSETS} $<TARGET_FILE_DIR:blob>)
