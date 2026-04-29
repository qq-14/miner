cmake_minimum_required(VERSION 3.10)
project(mining_system)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(include)

find_package(OpenCV 4 REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# 收集 src 目录下所有 .cpp 文件
file(GLOB SOURCES "src/*.cpp")

# 生成可执行文件，使用所有收集到的源文件
add_executable(mining ${SOURCES})

target_link_libraries(mining ${OpenCV_LIBS})