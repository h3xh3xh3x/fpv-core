#pragma once

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <format>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>

// Game-free logic of the flight mode (docs/fpv-flight.md, "Flight mode").
//
// libfpv's keyboard fallback always sends AUX2 high (InputManager::mapKeyboard,
// src/client/input/input.cpp: out[kAux2] = 1.0f), and libfpv's first-run Betaflight
// setup puts ANGLE on AUX2 high (src/shared/config/bf_config.cpp:
// "aux 1 1 1 1700 2100 0 0"). There is no API for the mode. So the mode is the
// Betaflight mode range on AUX2, changed with fpv_cli_exec:
// - ACRO:    the AUX2 range is unused (start = end): no self-levelling mode is active;
// - ANGLE:   ANGLE (box 1) on AUX2 1700..2100;
// - HORIZON: HORIZON (box 2) on AUX2 1700..2100.
// The mode stays on a channel. A radio switch on AUX2 can select it later.
namespace fpvcore::FlightMode
{
	enum class Mode : std::uint8_t
	{
		kAcro,
		kAngle,
		kHorizon
	};

	inline constexpr int kBoxAngle = 1;    // Betaflight box id of ANGLE
	inline constexpr int kBoxHorizon = 2;  // Betaflight box id of HORIZON
	inline constexpr int kAux2 = 1;        // `aux` channel index: 0 = AUX1, 1 = AUX2

	// Betaflight's fpv_frame.flags bits (libfpv.h, fpv_drone_flags).
	inline constexpr std::uint32_t kFlagAngle = 1u << 6;    // FPV_DRONE_MODE_ANGLE
	inline constexpr std::uint32_t kFlagHorizon = 1u << 7;  // FPV_DRONE_MODE_HORIZON

	[[nodiscard]] constexpr std::string_view Name(Mode a_mode) noexcept
	{
		switch (a_mode) {
		case Mode::kAngle:
			return "ANGLE";
		case Mode::kHorizon:
			return "HORIZON";
		default:
			return "ACRO";
		}
	}

	// ACRO -> ANGLE -> HORIZON -> ACRO.
	[[nodiscard]] constexpr Mode Next(Mode a_mode) noexcept
	{
		switch (a_mode) {
		case Mode::kAcro:
			return Mode::kAngle;
		case Mode::kAngle:
			return Mode::kHorizon;
		default:
			return Mode::kAcro;
		}
	}

	// "acro", "angle" or "horizon", any case, blanks around ignored.
	[[nodiscard]] inline std::optional<Mode> Parse(std::string_view a_text)
	{
		std::string s;
		for (const char c : a_text) {
			if (!std::isspace(static_cast<unsigned char>(c))) {
				s += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
			}
		}
		if (s == "acro") {
			return Mode::kAcro;
		}
		if (s == "angle") {
			return Mode::kAngle;
		}
		if (s == "horizon") {
			return Mode::kHorizon;
		}
		return std::nullopt;
	}

	// The mode Betaflight flies in now, from fpv_frame.flags.
	[[nodiscard]] constexpr Mode FromFlags(std::uint32_t a_flags) noexcept
	{
		if (a_flags & kFlagAngle) {
			return Mode::kAngle;
		}
		if (a_flags & kFlagHorizon) {
			return Mode::kHorizon;
		}
		return Mode::kAcro;
	}

	// One `aux` line of the Betaflight CLI: aux <index> <box> <channel> <start> <end> <logic> <linked>.
	struct AuxSlot
	{
		int  index{ -1 }, box{}, channel{}, start{}, end{}, logic{}, linked{};
		friend bool operator==(const AuxSlot&, const AuxSlot&) = default;
	};

	// One `aux` line, or nothing when the line is not an `aux` line.
	[[nodiscard]] inline std::optional<AuxSlot> ParseLine(const std::string& a_line)
	{
		std::istringstream words(a_line);
		std::string        cmd;
		AuxSlot            s;
		if (!(words >> cmd) || cmd != "aux" || !(words >> s.index >> s.box >> s.channel >> s.start >> s.end)) {
			return std::nullopt;
		}
		words >> s.logic >> s.linked;
		return s;
	}

	// The mode slot in the output of the CLI command `aux`: the first slot with ANGLE or
	// HORIZON on AUX2. Nothing when the pilot moved the mode to another channel.
	[[nodiscard]] inline std::optional<AuxSlot> FindSlot(std::string_view a_cliOutput)
	{
		std::istringstream in{ std::string(a_cliOutput) };
		std::string        line;
		while (std::getline(in, line)) {
			const auto s = ParseLine(line);
			if (s && (s->box == kBoxAngle || s->box == kBoxHorizon) && s->channel == kAux2) {
				return s;
			}
		}
		return std::nullopt;
	}

	// The slot with this index in the output of `aux`.
	[[nodiscard]] inline std::optional<AuxSlot> FindIndex(std::string_view a_cliOutput, int a_index)
	{
		std::istringstream in{ std::string(a_cliOutput) };
		std::string        line;
		while (std::getline(in, line)) {
			if (const auto s = ParseLine(line); s && s->index == a_index) {
				return s;
			}
		}
		return std::nullopt;
	}

	// The slot as it must be for the mode. The keyboard sends AUX2 = 2000.
	[[nodiscard]] constexpr AuxSlot Target(AuxSlot a_slot, Mode a_mode) noexcept
	{
		a_slot.channel = kAux2;
		a_slot.box = a_mode == Mode::kHorizon ? kBoxHorizon : kBoxAngle;
		// ACRO: start = end, Betaflight does not use the range, so neither mode is on.
		a_slot.start = a_mode == Mode::kAcro ? 900 : 1700;
		a_slot.end = a_mode == Mode::kAcro ? 900 : 2100;
		return a_slot;
	}

	// The CLI command that writes the slot exactly.
	[[nodiscard]] inline std::string Line(const AuxSlot& a_slot)
	{
		return std::format("aux {} {} {} {} {} {} {}", a_slot.index, a_slot.box, a_slot.channel, a_slot.start, a_slot.end, a_slot.logic,
			a_slot.linked);
	}

	// The CLI command that puts the slot in the mode.
	[[nodiscard]] inline std::string Command(const AuxSlot& a_slot, Mode a_mode) { return Line(Target(a_slot, a_mode)); }

	// Betaflight's CLI reports a bad command in its output, not in the result code:
	// "###ERROR IN aux: ...###", "ERR_CMD_NA: ..."; libfpv adds "# refused: ...".
	[[nodiscard]] inline bool CliFailed(std::string_view a_output) noexcept
	{
		return a_output.find("ERROR") != std::string_view::npos || a_output.find("ERR_") != std::string_view::npos ||
		       a_output.find("refused") != std::string_view::npos;
	}
}
