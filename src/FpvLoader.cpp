#include "fpvcore/FpvLoader.h"

#include <Windows.h>

#include <format>

namespace fpvcore
{
	bool LibFpv::Load(const std::filesystem::path& a_dll, std::string& a_error)
	{
		if (_module) {
			return true;
		}
		std::error_code ec;
		const auto      dll = std::filesystem::absolute(a_dll, ec);
		if (ec || !std::filesystem::exists(dll, ec)) {
			a_error = std::format("{} does not exist", Utf8(a_dll));
			return false;
		}
		// Dependencies come only from the folder of libfpv.dll and from System32, never from
		// the game folder or the PATH. dll must be absolute for LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR.
		const HMODULE module =
			::LoadLibraryExW(dll.c_str(), nullptr, LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
		if (!module) {
			a_error = std::format("LoadLibrary({}) failed, Windows error {}", Utf8(dll), ::GetLastError());
			return false;
		}

		LibFpvApi   api{};
		std::string missing;
#define FPVCORE_LIBFPV_RESOLVE(name)                                                                \
	api.name = reinterpret_cast<decltype(api.name)>(::GetProcAddress(module, #name)); \
	if (!api.name) {                                                                             \
		missing += missing.empty() ? #name : ", " #name;                                         \
	}
		FPVCORE_LIBFPV_FUNCTIONS(FPVCORE_LIBFPV_RESOLVE)
#undef FPVCORE_LIBFPV_RESOLVE
		api.fpv_audio_configure = reinterpret_cast<decltype(api.fpv_audio_configure)>(::GetProcAddress(module, "fpv_audio_configure"));
		api.fpv_audio_read = reinterpret_cast<decltype(api.fpv_audio_read)>(::GetProcAddress(module, "fpv_audio_read"));

		if (!missing.empty()) {
			a_error = std::format("{} does not export: {}", Utf8(dll), missing);
			::FreeLibrary(module);
			return false;
		}
		const auto abi = api.fpv_abi_version();
		if (abi != LIBFPV_ABI_VERSION) {
			a_error = std::format("{} has ABI version {}, the plugin needs {}", Utf8(dll), abi, LIBFPV_ABI_VERSION);
			::FreeLibrary(module);
			return false;
		}
		_module = module;
		_api = api;
		_path = dll;
		return true;
	}

	std::string LibFpv::LastError() const
	{
		if (!_module || !_api.fpv_last_error) {
			return {};
		}
		const char* text = _api.fpv_last_error();
		return text ? text : "";
	}
}
