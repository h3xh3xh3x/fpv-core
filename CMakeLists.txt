cmake_minimum_required(VERSION 3.25)

project(
	fpvcore
	VERSION 0.1.0
	LANGUAGES CXX
)

if("${PROJECT_SOURCE_DIR}" STREQUAL "${PROJECT_BINARY_DIR}")
	message(FATAL_ERROR "in-source builds are not allowed")
endif()

# Tests are on when this is the top-level project, off when a consumer adds it with
# add_subdirectory().
if(PROJECT_IS_TOP_LEVEL)
	set(_fpvcore_tests_default ON)
else()
	set(_fpvcore_tests_default OFF)
endif()
option(FPVCORE_BUILD_TESTS "Build the game-free harness and register it with CTest." ${_fpvcore_tests_default})

# libfpv headers. A consumer that already has libfpv gives its include folder, so there is
# only one copy. Empty: the submodule extern/libfpv.
set(FPVCORE_LIBFPV_INCLUDE_DIR "" CACHE PATH "Folder with libfpv.h. Empty: extern/libfpv/include.")
if(FPVCORE_LIBFPV_INCLUDE_DIR)
	set(_fpvcore_libfpv_include "${FPVCORE_LIBFPV_INCLUDE_DIR}")
else()
	set(_fpvcore_libfpv_include "${PROJECT_SOURCE_DIR}/extern/libfpv/include")
endif()
if(NOT EXISTS "${_fpvcore_libfpv_include}/libfpv.h")
	message(FATAL_ERROR
		"fpvcore: libfpv.h is not in '${_fpvcore_libfpv_include}'. Set FPVCORE_LIBFPV_INCLUDE_DIR, "
		"or run: git submodule update --init extern/libfpv")
endif()

find_path(SIMPLEINI_INCLUDE_DIRS "SimpleIni.h" REQUIRED)

add_library(
	fpvcore STATIC
	include/fpvcore/Audio.h
	include/fpvcore/Coords.h
	include/fpvcore/EnvironmentCore.h
	include/fpvcore/ExitTaskDispatch.h
	include/fpvcore/FlightInput.h
	include/fpvcore/FlightMath.h
	include/fpvcore/FlightMode.h
	include/fpvcore/FpvLoader.h
	include/fpvcore/FrameDriver.h
	include/fpvcore/GameControls.h
	include/fpvcore/GamepadGate.h
	include/fpvcore/InputSource.h
	include/fpvcore/KeyGate.h
	include/fpvcore/KeyMap.h
	include/fpvcore/OsdCore.h
	include/fpvcore/OverlayCore.h
	include/fpvcore/Settings.h
	include/fpvcore/Utf8.h
	include/fpvcore/VersionCore.h
	include/fpvcore/VideoCore.h
	src/Audio.cpp
	src/FpvLoader.cpp
	src/KeyGate.cpp
	src/Settings.cpp
)
add_library(fpvcore::fpvcore ALIAS fpvcore)
target_compile_features(fpvcore PUBLIC cxx_std_23)
target_link_libraries(fpvcore PUBLIC winmm)
# Consumers include <fpvcore/X.h>. SimpleIni is used only in src/Settings.cpp.
target_include_directories(fpvcore PUBLIC "${PROJECT_SOURCE_DIR}/include" "${_fpvcore_libfpv_include}")
target_include_directories(fpvcore PRIVATE ${SIMPLEINI_INCLUDE_DIRS})
# Declarations only: nothing links libfpv. FpvLoader resolves the functions with
# GetProcAddress at run time.
target_compile_definitions(fpvcore PUBLIC LIBFPV_STATIC NOMINMAX WIN32_LEAN_AND_MEAN)
if(MSVC)
	target_compile_options(fpvcore PRIVATE /W4 /permissive- /utf-8)
endif()

if(FPVCORE_BUILD_TESTS)
	enable_testing()
	add_subdirectory(tests)
endif()
