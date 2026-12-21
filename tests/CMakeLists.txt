# Game-free harness: the logic tests need no DLL. The libfpv tests load libfpv.dll from
# FPVCORE_LIBFPV_BIN and drop a drone on a flat ground (a raycast plane at z = 0).
set(FPVCORE_LIBFPV_BIN "" CACHE PATH "Folder with libfpv.dll (a split build) for the libfpv tests. Empty: these tests are skipped.")

add_executable(fpvcore-harness Harness.cpp)
target_link_libraries(fpvcore-harness PRIVATE fpvcore)
target_compile_definitions(fpvcore-harness PRIVATE FPVCORE_SAMPLE_INI_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/sample.ini")
if(MSVC)
	target_compile_options(fpvcore-harness PRIVATE /W4 /permissive- /utf-8)
endif()

add_test(NAME coords COMMAND fpvcore-harness coords)
add_test(NAME flight COMMAND fpvcore-harness flight)
add_test(NAME overlay COMMAND fpvcore-harness overlay)
add_test(NAME osd COMMAND fpvcore-harness osd)
add_test(NAME video COMMAND fpvcore-harness video)
add_test(NAME game-controls COMMAND fpvcore-harness game-controls)
add_test(NAME version COMMAND fpvcore-harness version)
add_test(NAME environment COMMAND fpvcore-harness environment)
add_test(NAME settings COMMAND fpvcore-harness settings --scratch "${CMAKE_CURRENT_BINARY_DIR}/harness-data/settings")

# The libfpv tests. Without FPVCORE_LIBFPV_BIN they are registered as skipped (exit code 77,
# shown as "Skipped" by CTest), never as passed. With FPVCORE_LIBFPV_BIN, a missing DLL fails.
if(FPVCORE_LIBFPV_BIN)
	message(STATUS "fpvcore: libfpv tests use ${FPVCORE_LIBFPV_BIN}/libfpv.dll")
else()
	message(STATUS "fpvcore: FPVCORE_LIBFPV_BIN is not set: the libfpv tests are skipped")
endif()

function(fpvcore_dll_test a_name a_command a_timing)
	if(FPVCORE_LIBFPV_BIN)
		add_test(
			NAME ${a_name}
			COMMAND fpvcore-harness ${a_command}
				--dll "${FPVCORE_LIBFPV_BIN}/libfpv.dll"
				--timing ${a_timing}
				--data "${CMAKE_CURRENT_BINARY_DIR}/harness-data/${a_name}")
	else()
		add_test(NAME ${a_name} COMMAND fpvcore-harness skip "${a_name}: FPVCORE_LIBFPV_BIN is not set (the folder with libfpv.dll)")
	endif()
	set_tests_properties(${a_name} PROPERTIES TIMEOUT 180 SKIP_RETURN_CODE 77)
endfunction()

# Two timing modes: manual (fpv_step, deterministic) and thread (real time).
fpvcore_dll_test(drop.manual drop manual)
fpvcore_dll_test(drop.thread drop thread)
# Re-initialization support: init -> drone -> terminate twice in one process.
fpvcore_dll_test(cycle.manual cycle manual)
# The deterministic input normalization used at flight start.
fpvcore_dll_test(input-cycle.manual input-cycle manual)
# The flight mode (acro/angle/horizon) reaches Betaflight through the AUX2 mode range.
fpvcore_dll_test(flight-mode.manual flight-mode manual)
# Device input on: keyboard fallback with no device, and host channels that own their switches.
fpvcore_dll_test(device-input.manual device-input manual)
# libfpv's F8 overlay gives draw data when it is open.
fpvcore_dll_test(overlay-render.manual overlay-render manual)
# The plugin declares its game controls (Exit FPV, Reset drone); a key press is a press.
fpvcore_dll_test(game-controls-dll.manual game-controls-dll manual)
# libfpv's Betaflight OSD gives draw data after ticks; the OSD disable switch hides it.
fpvcore_dll_test(osd-render.manual osd-render manual)
# With FPV_INIT_VIDEO_FEED, libfpv fills frame.video_feed (and lines[] for analog) after ticks.
fpvcore_dll_test(video-render.manual video-render manual)
# Water drag (push), water damage (per prop) and the weather wind reach libfpv.
fpvcore_dll_test(environment-dll.manual environment-dll manual)

# Deterministic backend tests: no audio device or game required.
add_executable(fpvcore-audio-tests AudioTests.cpp)
target_link_libraries(fpvcore-audio-tests PRIVATE fpvcore)
if(MSVC)
	target_compile_options(fpvcore-audio-tests PRIVATE /W4 /permissive- /utf-8)
endif()
add_test(NAME audio COMMAND fpvcore-audio-tests)
set_tests_properties(audio PROPERTIES TIMEOUT 15)
