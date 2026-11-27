# 每个 .cpp 编成一个独立程序，里面直接包含 ../main.cpp。运行方法见 README
foreach(name regress physics adapt audio face windows scale screen compose)
  add_executable(test_${name} ${name}.cpp ${CMAKE_SOURCE_DIR}/glad/src/glad.c ${CMAKE_SOURCE_DIR}/assets.rc)
  target_link_libraries(test_${name} PRIVATE blob_deps)
endforeach()
