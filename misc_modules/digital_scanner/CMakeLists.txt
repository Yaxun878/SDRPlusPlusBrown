cmake_minimum_required(VERSION 3.13)
project(digital_scanner)

file(GLOB SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(digital_scanner PRIVATE "src/")
