# 最小装配示例:用 find_package 消费已安装的 unimux,链接主机 OS 后端。
# 固件工程把 unimux::system_host 换成自己的 OS 后端即可,应用代码不需要改。
cmake_minimum_required(VERSION 3.20)
project(unimux_example LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(unimux 0.1 REQUIRED)

add_executable(unimux_example main.cpp)
target_link_libraries(unimux_example PRIVATE unimux::system_host unimux::pal_ports)
