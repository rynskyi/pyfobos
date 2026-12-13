cmake_minimum_required(VERSION 3.20)

project(pyfobos VERSION 1.0.0 LANGUAGES C)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0>=1.0.21)
find_package(Threads REQUIRED)

# ----- C core -----
add_library(pf STATIC
  src/pf_convert.c src/pf_device.c src/pf_firmware.c src/pf_header.c src/pf_limits.c)
target_include_directories(pf PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(pf PRIVATE c_std_11)
target_compile_options(pf PRIVATE -O3 -Wall -Wextra -Wpedantic)
target_compile_definitions(pf PRIVATE _POSIX_C_SOURCE=200809L)
set_target_properties(pf PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(pf PUBLIC PkgConfig::LIBUSB Threads::Threads)

# ----- Python module (built through scikit-build-core) -----
if(SKBUILD)
  enable_language(CXX)
  find_package(Python 3.10 COMPONENTS Interpreter Development.Module REQUIRED)
  execute_process(
    COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
    OUTPUT_STRIP_TRAILING_WHITESPACE OUTPUT_VARIABLE NB_CMAKE_DIR)
  find_package(nanobind CONFIG REQUIRED HINTS "${NB_CMAKE_DIR}")

  nanobind_add_module(pyfobos NB_STATIC python/pyfobos.cpp)
  target_link_libraries(pyfobos PRIVATE pf)
  target_compile_features(pyfobos PRIVATE cxx_std_17)
  target_compile_definitions(pyfobos PRIVATE PYFOBOS_VERSION="${PROJECT_VERSION}")
  install(TARGETS pyfobos LIBRARY DESTINATION .)
endif()
