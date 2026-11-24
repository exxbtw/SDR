cmake_minimum_required(VERSION 3.16)
project(PlutoSDR CXX)

set(CMAKE_BUILD_TYPE Debug)

find_package(SoapySDR REQUIRED)

set(MAIN_SOURCE_FILES
    src/main.cpp
)

add_executable(main ${MAIN_SOURCE_FILES})

target_link_libraries(main ${SoapySDR_LIBRARIES})

option(BUILD_GUI "Собрать ImGui интерфейс" OFF)
if(BUILD_GUI)
  include(FetchContent)
  FetchContent_Declare(imgui  GIT_REPOSITORY https://github.com/ocornut/imgui.git  GIT_TAG v1.91.5)
  FetchContent_Declare(implot GIT_REPOSITORY https://github.com/epezent/implot.git  GIT_TAG v0.16)
  FetchContent_MakeAvailable(imgui implot)

  list(APPEND CMAKE_PREFIX_PATH /opt/homebrew)
  find_package(glfw3 REQUIRED)
  find_package(OpenGL REQUIRED)
  find_package(Threads REQUIRED)

  add_executable(gui
    src/gui.cpp
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
    ${implot_SOURCE_DIR}/implot.cpp
    ${implot_SOURCE_DIR}/implot_items.cpp)

  set_target_properties(gui PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_compile_options(gui PRIVATE -O2)
  target_include_directories(gui PRIVATE ${imgui_SOURCE_DIR} ${implot_SOURCE_DIR} /opt/homebrew/include)
  target_link_libraries(gui ${SoapySDR_LIBRARIES} glfw OpenGL::GL Threads::Threads)
  target_compile_definitions(gui PRIVATE GL_SILENCE_DEPRECATION)
  set_target_properties(gui PROPERTIES BUILD_RPATH "/opt/homebrew/lib")
endif()
