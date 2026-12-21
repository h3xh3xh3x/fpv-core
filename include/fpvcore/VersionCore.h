#pragma once

#include <charconv>
#include <cstdint>
#include <optional>
#include <string_view>

// Game-free logic of the libfpv version check (docs/fpv-flight.md, "libfpv version check"):
// parse the text of fpv_version_string and compare it with the version of the libfpv header
// that the plugin was built against.
namespace fpvcore::VersionCore
{
	struct Version
	{
		std::uint32_t major{ 0 };
		std::uint32_t minor{ 0 };
		std::uint32_t patch{ 0 };
		friend bool operator==(const Version&, const Version&) = default;
	};

	enum class Verdict
	{
		kSame,          // the same version
		kDiffers,       // another version: warn only, flights continue
		kUnreadable,    // the version text did not parse: warn and continue
	};

	// "MAJOR.MINOR.PATCH" with an optional suffix after the patch number (for example "1.1.3-rc1"
	// or "1.1.3+abc"). Any other text gives no value.
	[[nodiscard]] inline std::optional<Version> Parse(std::string_view a_text)
	{
		Version  result;
		std::uint32_t* const parts[3]{ &result.major, &result.minor, &result.patch };
		const char*          cursor = a_text.data();
		const char* const    end = a_text.data() + a_text.size();
		for (int i = 0; i < 3; ++i) {
			const auto [next, error] = std::from_chars(cursor, end, *parts[i]);
			if (error != std::errc{} || next == cursor) {
				return std::nullopt;
			}
			cursor = next;
			if (i < 2) {
				if (cursor == end || *cursor != '.') {
					return std::nullopt;
				}
				++cursor;
			}
		}
		if (cursor != end && *cursor != '-' && *cursor != '+' && *cursor != ' ') {
			return std::nullopt;
		}
		return result;
	}

	[[nodiscard]] inline Verdict Compare(const std::optional<Version>& a_found, const Version& a_builtAgainst)
	{
		if (!a_found) {
			return Verdict::kUnreadable;
		}
		return *a_found == a_builtAgainst ? Verdict::kSame : Verdict::kDiffers;
	}
}
