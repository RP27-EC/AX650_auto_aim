cmake_minimum_required(VERSION 3.22.0)
project(rp_detect_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn)

add_executable(test_ax_postprocess
  test_ax_postprocess.cpp
  ../src/detect/src/InferCommon.cpp
  ../src/detect/src/ax_engine/AxPostprocess.cpp)
target_include_directories(test_ax_postprocess PRIVATE ../src/detect/inc)
target_link_libraries(test_ax_postprocess PRIVATE ${OpenCV_LIBS})

add_executable(test_fast_debayer
  test_fast_debayer.cpp
  ../src/sensors/src/hikrobot/fast_debayer.cpp)
target_include_directories(test_fast_debayer PRIVATE ../src/sensors/inc)
target_link_libraries(test_fast_debayer PRIVATE ${OpenCV_LIBS})

enable_testing()
add_test(NAME ax_postprocess COMMAND test_ax_postprocess)
add_test(NAME fast_debayer COMMAND test_fast_debayer)
