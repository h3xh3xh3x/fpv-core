#pragma once

#include <libfpv.h>

#include <cstring>
#include <format>
#include <string>
#include <string_view>

// Game-free rules for libfpv's input source (docs/fpv-flight.md, "Radio and gamepad").
//
// libfpv picks one source each fpv_step (src/client/input/input.cpp, InputManager::update):
// host channels > a mapped radio > a lost radio (failsafe) > a gamepad > the keyboard.
// - Keyboard and gamepad hold their arm and turtle switches as toggles inside libfpv, and
//   always send AUX2 high (mapKeyboard, mapGamepad). The plugin selects the flight mode for
//   them through the Betaflight AUX2 range (FlightMode.h).
// - A radio (also a lost radio, which keeps its last channels) and host channels own all of
//   their switches. Their AUX2 selects the mode, and Betaflight's arm safety guards AUX1.
namespace fpvcore::InputSource
{
	// The plugin may change the flight mode (the mode key, sFlightMode): AUX2 is high.
	[[nodiscard]] constexpr bool ModeKeyAllowed(fpv_input_source a_source) noexcept
	{
		return a_source == FPV_INPUT_SOURCE_KEYBOARD || a_source == FPV_INPUT_SOURCE_GAMEPAD || a_source == FPV_INPUT_SOURCE_NONE;
	}

	// The flight-start normalization may drive the arm and turtle switches through keyboard
	// edges: only when the keyboard (or nothing) sends the channels. A gamepad toggle or a
	// radio switch does not change with keyboard edges.
	[[nodiscard]] constexpr bool KeyboardNormalize(fpv_input_source a_source) noexcept
	{
		return a_source == FPV_INPUT_SOURCE_KEYBOARD || a_source == FPV_INPUT_SOURCE_NONE;
	}

	[[nodiscard]] constexpr std::string_view Name(fpv_input_source a_source) noexcept
	{
		switch (a_source) {
		case FPV_INPUT_SOURCE_RADIO:
			return "radio";
		case FPV_INPUT_SOURCE_GAMEPAD:
			return "gamepad";
		case FPV_INPUT_SOURCE_KEYBOARD:
			return "keyboard";
		case FPV_INPUT_SOURCE_HOST:
			return "host";
		default:
			return "none";
		}
	}

	// A copy of fpv_input_status, comparable, for change detection.
	struct Status
	{
		fpv_input_source source{ FPV_INPUT_SOURCE_NONE };
		std::string      device;
		bool             needsSetup{ false };
		int              deviceCount{ 0 };

		friend bool operator==(const Status&, const Status&) = default;
	};

	[[nodiscard]] inline Status From(const fpv_input_status& a_status)
	{
		Status s;
		s.source = a_status.source;
		s.device = std::string(a_status.device_name, strnlen(a_status.device_name, sizeof(a_status.device_name)));
		s.needsSetup = a_status.needs_setup != 0;
		s.deviceCount = a_status.device_count;
		return s;
	}

	// libfpv's name for a radio that flew and is disconnected now (InputManager::update).
	inline constexpr std::string_view kRadioLost = "radio disconnected";

	// The radio was lost: libfpv keeps its last channels (Betaflight failsafe) until the
	// drone is disarmed. Until then no other source flies.
	[[nodiscard]] inline bool RadioLost(const Status& a_status)
	{
		return a_status.source == FPV_INPUT_SOURCE_RADIO && a_status.device == kRadioLost;
	}

	// The source changed to the keyboard from another source: its old toggles must go OFF.
	[[nodiscard]] constexpr bool KeyboardTookOver(fpv_input_source a_before, fpv_input_source a_now) noexcept
	{
		return a_now == FPV_INPUT_SOURCE_KEYBOARD && a_before != FPV_INPUT_SOURCE_KEYBOARD && a_before != FPV_INPUT_SOURCE_NONE;
	}

	// One line for the debug overlay.
	[[nodiscard]] inline std::string Text(const Status& a_status)
	{
		auto text = std::format("INPUT: {} '{}' (devices={})", Name(a_status.source), a_status.device, a_status.deviceCount);
		if (RadioLost(a_status)) {
			text += " - radio lost: failsafe until disarm, the keyboard does not take over";
		}
		if (a_status.needsSetup) {
			text += " - radio needs setup (F8)";
		}
		if (!ModeKeyAllowed(a_status.source)) {
			text += " - mode from AUX2 switch";
		}
		return text;
	}
}
