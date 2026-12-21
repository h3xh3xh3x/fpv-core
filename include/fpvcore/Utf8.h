#pragma once

#include <filesystem>
#include <string>

namespace fpvcore
{
	// UTF-8 text of a path. libfpv takes UTF-8 paths, and the log is UTF-8.
	// path::string() uses the ANSI code page and can fail on other characters.
	[[nodiscard]] inline std::string Utf8(const std::filesystem::path& a_path)
	{
		const auto text = a_path.u8string();
		return { reinterpret_cast<const char*>(text.data()), text.size() };
	}
}
