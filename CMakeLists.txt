
cmake_minimum_required(VERSION 3.25)

project ("CS Algorithms" VERSION 0.0.1 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Link the MSVC runtime statically (/MT) so the simulation executables don't
# need the VC++ redistributable. Not required by CppModel: since SDK 0.8 it is
# a DLL with its own runtime, and only C crosses its boundary.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

enable_testing()

add_subdirectory ("simulations")

