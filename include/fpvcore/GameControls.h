#pragma once

#include "FpvLoader.h"

#include <array>
#include <cstdint>

// The plugin actions that the pilot can put on a radio switch, a gamepad button or a key in
// libfpv (F8 > Radio > "Set up game controls"). Game-free: the plugin and the harness use it.
// libfpv reads these controls only while it polls its input, that is during a flight. So
// they can end a flight and reset the drone, but they cannot start a flight (the fly key does).
namespace fpvcore::GameControls
{
	// The ids are the plugin's own.
	inline constexpr std::uint32_t kExitId = 1;
	inline constexpr std::uint32_t kResetId = 2;

	// The names are the keys of the saved bindings in libfpv: never rename them after a
	// release. The consumer gives them, with its game as the prefix (Skyrim:
	// "skyrimfpv.exit_fpv" and "skyrimfpv.reset_drone"). The strings must stay valid for
	// the call that uses them (static strings are best).
	struct Names
	{
		const char* exit{ nullptr };
		const char* reset{ nullptr };
	};

	// No default key and no default gamepad button: the plugin's fly and reset keys stay
	// the keyboard keys, and the player chooses the radio switch. Both are instant actions
	// (one press).
	[[nodiscard]] inline std::array<fpv_control_desc, 2> Descriptors(const Names& a_names) noexcept
	{
		std::array<fpv_control_desc, 2> out{};
		const auto fill = [](fpv_control_desc& a_desc, std::uint32_t a_id, const char* a_name, const char* a_label) {
			a_desc.struct_size = sizeof(fpv_control_desc);
			a_desc.id = a_id;
			a_desc.name = a_name;
			a_desc.label = a_label;
			a_desc.kind = FPV_CONTROL_INSTANT;
			a_desc.key = 0;
			a_desc.gamepad_button = FPV_GAMEPAD_NONE;
		};
		fill(out[0], kExitId, a_names.exit, "Exit FPV");
		fill(out[1], kResetId, a_names.reset, "Reset drone");
		return out;
	}

	// What the presses of one frame ask for.
	struct Request
	{
		bool exitFlight{ false };
		bool resetDrone{ false };
		[[nodiscard]] bool Any() const noexcept { return exitFlight || resetDrone; }
		friend bool operator==(const Request&, const Request&) = default;
	};

	// Pure mapping: presses since the last poll -> actions. Exit wins: a reset on the frame
	// of an exit is moot, so it is dropped.
	[[nodiscard]] constexpr Request Decide(std::uint32_t a_exitPresses, std::uint32_t a_resetPresses) noexcept
	{
		Request out;
		out.exitFlight = a_exitPresses > 0;
		out.resetDrone = !out.exitFlight && a_resetPresses > 0;
		return out;
	}

	// After fpv_global_init. Declares the controls to libfpv.
	[[nodiscard]] inline fpv_result Declare(const LibFpvApi& a_api, const Names& a_names)
	{
		const auto descs = Descriptors(a_names);
		return a_api.fpv_controls_set(descs.data(), static_cast<std::uint32_t>(descs.size()));
	}

	// Reads the presses of both controls since the last poll (call it once per frame).
	[[nodiscard]] inline Request Poll(const LibFpvApi& a_api)
	{
		std::uint32_t exitPresses = 0;
		std::uint32_t resetPresses = 0;
		(void)a_api.fpv_control_poll(kExitId, &exitPresses);
		(void)a_api.fpv_control_poll(kResetId, &resetPresses);
		return Decide(exitPresses, resetPresses);
	}
}
