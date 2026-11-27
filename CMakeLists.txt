cmake_minimum_required(VERSION 3.16)
project(blob LANGUAGES CXX C RC)  # 只支持 Windows
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 运行库也静态链接：出来的 blob.exe 不依赖任何另装的 DLL
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

# GLFW 要静态版：vcpkg install glfw3:x64-windows-static glm:x64-windows-static
find_package(glfw3 CONFIG REQUIRED)
find_package(glm CONFIG REQUIRED)
if(TARGET glm::glm-header-only)
  set(BLOB_GLM glm::glm-header-only)  # 只用头文件，免得预编译的 glm 库和静态运行库对不上
else()
  set(BLOB_GLM glm::glm)
endif()

# 图片和音效打进 exe（清单在 assets.rc）；素材改了要重新编进去
file(GLOB BLOB_ASSETS CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/assets/*)
set_source_files_properties(${CMAKE_SOURCE_DIR}/assets.rc PROPERTIES OBJECT_DEPENDS "${BLOB_ASSETS}")

# 程序和测试共用的编译设置
add_library(blob_deps INTERFACE)
target_include_directories(blob_deps INTERFACE ${CMAKE_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/glad/include)
target_link_libraries(blob_deps INTERFACE glfw ${BLOB_GLM} dwmapi)  # dwmapi：跟桌面合成器对齐帧节拍
if(MSVC)
  target_compile_options(blob_deps INTERFACE /utf-8)
  target_compile_definitions(blob_deps INTERFACE NOMINMAX)  # 防止 windows.h 的 min/max 宏破坏 std::min/std::max
endif()

add_executable(blob main.cpp glad/src/glad.c assets.rc)
target_link_libraries(blob PRIVATE blob_deps)
if(MSVC)
  set_target_properties(blob PROPERTIES WIN32_EXECUTABLE ON LINK_FLAGS "/ENTRY:mainCRTStartup")
endif()

option(BLOB_TESTS "编译 tests 里的验证程序" OFF)
if(BLOB_TESTS)
  add_subdirectory(tests)
endif()
