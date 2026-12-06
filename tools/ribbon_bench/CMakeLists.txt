add_executable(ribbon_bench main.cpp)
target_link_libraries(ribbon_bench PRIVATE rg_core rg_warnings rg_options)
target_compile_definitions(ribbon_bench PRIVATE RG_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
