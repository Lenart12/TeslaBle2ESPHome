# Builds the library and its tests on a PC, with the crypto source from ESP-IDF:
#   cmake -B build -DIDF_PATH=/path/to/esp-idf && cmake --build build -j
#   CAR=/path/to/simulated-car ctest --test-dir build --output-on-failure   # upstream/generate.sh builds the car
cmake_minimum_required(VERSION 3.22)
project(vehicle_command_test C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)
endif()
set(IDF_PATH "$ENV{IDF_PATH}" CACHE PATH "ESP-IDF 6.1 or newer")
option(SANITIZE "Stop on undefined behaviour" ON)

# Espressif's copy includes two headers under their old names
file(WRITE ${CMAKE_BINARY_DIR}/shim/mbedtls/bignum.h "#include <mbedtls/private/bignum.h>\n")
file(WRITE ${CMAKE_BINARY_DIR}/shim/mbedtls/ecp.h "#include <mbedtls/private/ecp.h>\n")
include_directories(${CMAKE_BINARY_DIR}/shim)
add_compile_definitions(MBEDTLS_THREADING_C MBEDTLS_THREADING_PTHREAD)
find_package(Threads REQUIRED)

set(ENABLE_TESTING OFF CACHE BOOL "" FORCE)
set(ENABLE_PROGRAMS OFF CACHE BOOL "" FORCE)
set(MBEDTLS_FATAL_WARNINGS OFF CACHE BOOL "" FORCE)
set(GEN_FILES OFF CACHE BOOL "" FORCE)
add_subdirectory(${IDF_PATH}/components/mbedtls/mbedtls/tf-psa-crypto tf-psa-crypto EXCLUDE_FROM_ALL)

set(LIB ${CMAKE_CURRENT_SOURCE_DIR}/..)
file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS ${LIB}/go/*.cpp ${LIB}/internal/*.cpp ${LIB}/pkg/*.cpp ${LIB}/pkg/*.c
     ${LIB}/nanopb/*.c)
# The worker doesn't need ESPHome, so it is tested here too
set(CAR_WORKER ${LIB}/../car_worker)
file(GLOB TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp ${LIB}/../../tests/*.cpp ${CAR_WORKER}/car_worker.cpp
     ${CAR_WORKER}/stream.pb.c ${CAR_WORKER}/passive_auth.pb.c)
add_executable(vehicle_command_test ${SOURCES} ${TESTS})
target_include_directories(vehicle_command_test PRIVATE ${LIB} ${LIB}/nanopb ${LIB}/pkg/protocol/protobuf ${CAR_WORKER}
                                                        ${CMAKE_CURRENT_SOURCE_DIR})
# Like ESPHome: no exceptions and no RTTI
target_compile_options(vehicle_command_test PRIVATE -Wall -Wextra -Wno-unused-parameter
                                                    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>)
if(SANITIZE)  # enums from messages may hold values that Tesla added later
  target_compile_options(vehicle_command_test PRIVATE -fsanitize=undefined -fno-sanitize=enum -fsanitize-undefined-trap-on-error)
endif()
target_compile_definitions(vehicle_command_test PRIVATE PB_ENABLE_MALLOC=1 PB_VALIDATE_UTF8=1 _GLIBCXX_ASSERTIONS
                                                        TESTDATA="${CMAKE_CURRENT_SOURCE_DIR}/testdata")
target_link_libraries(vehicle_command_test PRIVATE tfpsacrypto Threads::Threads)

enable_testing()
add_test(NAME vehicle_command_test COMMAND vehicle_command_test)
