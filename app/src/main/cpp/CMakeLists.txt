cmake_minimum_required(VERSION 3.18)
project(scan3dlive CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Своя живая модель: слежение, глубина, объём, сетка. Без сторонних библиотек.
add_library(scan3dlive SHARED
        lf_image.cpp
        lf_geom.cpp
        lf_dense.cpp lf_align.cpp
        lf_engine.cpp lf_refine.cpp
        lf_jni.cpp)

target_compile_options(scan3dlive PRIVATE -O3 -fno-strict-aliasing -Wall -Wno-sign-compare)
target_link_libraries(scan3dlive log)
