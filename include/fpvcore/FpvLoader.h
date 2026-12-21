#pragma once

// Not named LibFpv.h: on a case-insensitive file system, #include <libfpv.h> would find it.

#include "Utf8.h"

#include <libfpv.h>

#include <filesystem>
#include <string>

// Loads libfpv.dll at run time and resolves the functions that the plugin uses.
// The header is included with LIBFPV_STATIC, so nothing links against libfpv.
// Game-free: the plugin and the harness use it.
namespace fpvcore
{
	// Every libfpv function that the plugin calls. Add a name here to use it.
#define FPVCORE_LIBFPV_FUNCTIONS(X)        \
	X(fpv_abi_version)                  \
	X(fpv_version_string)               \
	X(fpv_result_string)                \
	X(fpv_last_error)                   \
	X(fpv_coords_preset)                \
	X(fpv_global_config_defaults)       \
	X(fpv_shared_data_dir)              \
	X(fpv_global_init)                  \
	X(fpv_global_terminate)             \
	X(fpv_is_initialized)               \
	X(fpv_world_set_raycast_callback)   \
	X(fpv_drone_desc_defaults)          \
	X(fpv_drone_create)                 \
	X(fpv_drone_delete)                 \
	X(fpv_drone_tick)                   \
	X(fpv_step)                         \
	X(fpv_input_key)                    \
	X(fpv_drone_reset)                  \
	X(fpv_drone_repair)                 \
	X(fpv_drone_push)                   \
	X(fpv_drone_damage_props)           \
	X(fpv_wind_defaults)                \
	X(fpv_wind_set)                     \
	X(fpv_set_paused)                   \
	X(fpv_input_get_status)             \
	X(fpv_input_set_channels)           \
	X(fpv_input_clear_channels)         \
	X(fpv_controls_set)                 \
	X(fpv_control_poll)                 \
	X(fpv_cli_exec)                     \
	X(fpv_overlay_set_open)             \
	X(fpv_overlay_is_open)              \
	X(fpv_overlay_wants_input)          \
	X(fpv_overlay_set_display)          \
	X(fpv_overlay_mouse_move)           \
	X(fpv_overlay_mouse_button)         \
	X(fpv_overlay_mouse_wheel)          \
	X(fpv_overlay_text)                 \
	X(fpv_overlay_render)               \
	X(fpv_texture_get)                  \
	X(fpv_osd_draw_data)                \
	X(fpv_free)

	struct LibFpvApi
	{
#define FPVCORE_LIBFPV_MEMBER(name) decltype(&::name) name{ nullptr };
		FPVCORE_LIBFPV_FUNCTIONS(FPVCORE_LIBFPV_MEMBER)
		// Optional: older ABI-compatible DLLs can still provide silent flight.
		FPVCORE_LIBFPV_MEMBER(fpv_audio_configure)
		FPVCORE_LIBFPV_MEMBER(fpv_audio_read)
#undef FPVCORE_LIBFPV_MEMBER
	};

	class LibFpv
	{
	public:
		LibFpv() = default;
		LibFpv(const LibFpv&) = delete;
		LibFpv& operator=(const LibFpv&) = delete;

		// Loads the DLL, resolves every function and checks fpv_abi_version against
		// LIBFPV_ABI_VERSION of the header. On failure, a_error tells why and the DLL is
		// not kept loaded.
		[[nodiscard]] bool Load(const std::filesystem::path& a_dll, std::string& a_error);

		[[nodiscard]] bool               IsLoaded() const noexcept { return _module != nullptr; }
		[[nodiscard]] const LibFpvApi&   Api() const noexcept { return _api; }
		[[nodiscard]] const std::filesystem::path& Path() const noexcept { return _path; }

		// The text of fpv_last_error, or "" when the DLL is not loaded.
		[[nodiscard]] std::string LastError() const;

	private:
		void* _module{ nullptr };  // HMODULE. Never freed: fpv_global_init pins libfpv anyway.
		LibFpvApi             _api{};
		std::filesystem::path _path;
	};
}
