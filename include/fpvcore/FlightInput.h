#pragma once

#include "FlightMode.h"
#include "FpvLoader.h"
#include "InputSource.h"

#include <string>

// Session input switches survive libfpv create/delete AND init/terminate. Normalize
// through public keyboard edges and deterministic manual steps, without changing
// EEPROM, presets, mappings or settings. Only use with MANUAL timing. With device
// input, libfpv can take the channels from a radio, a gamepad or the host: then the
// keyboard switches do not fly the drone, and Normalize only releases the keys.
namespace fpvcore::FlightInput
{
	inline fpv_result Advance(const LibFpvApi& api, fpv_drone* drone, fpv_frame& frame)
	{
		for (int i = 0; i < 10; ++i) {
			const auto step = api.fpv_step(0.01f);
			if (step != FPV_OK) {
				return step;
			}
			frame.struct_size = sizeof(frame);
			const auto tick = api.fpv_drone_tick(drone, 0.01f, &frame);
			if (tick != FPV_OK) {
				return tick;
			}
		}
		return FPV_OK;
	}

	// The keyboard sends the channels in a_frame: turn its arm (AUX1) and turtle (AUX4)
	// toggles OFF with one Enter/T edge each, as defined in pinned InputManager::mapKeyboard.
	// The caller has released all flight keys. Ends with a_frame after the change.
	inline fpv_result SwitchesOff(const LibFpvApi& api, fpv_drone* drone, fpv_frame& a_frame)
	{
		if (a_frame.channels[4] <= 0.0f && a_frame.channels[7] <= 0.0f) {
			return FPV_OK;
		}
		api.fpv_input_key(FPV_KEY_ENTER, a_frame.channels[4] > 0.0f ? 1 : 0);
		api.fpv_input_key('T', a_frame.channels[7] > 0.0f ? 1 : 0);
		auto result = Advance(api, drone, a_frame);
		api.fpv_input_key(FPV_KEY_ENTER, 0);
		api.fpv_input_key('T', 0);
		if (result != FPV_OK) {
			return result;
		}
		return Advance(api, drone, a_frame);
	}

	// libfpv keeps the keyboard toggles while another source flies (a gamepad or host
	// channels). When the keyboard takes over in flight (the gamepad is disconnected),
	// a toggle from an earlier flight can be ON: the drone could arm. Call this on the
	// change to the keyboard source, with the frame of that step: it turns the keyboard
	// arm and turtle OFF. The pilot arms again with a fresh Enter.
	inline fpv_result SecureKeyboard(const LibFpvApi& api, fpv_drone* drone, fpv_frame& a_frame)
	{
		fpv_input_status status{};
		status.struct_size = sizeof(status);
		if (api.fpv_input_get_status(&status) != FPV_OK || status.source != FPV_INPUT_SOURCE_KEYBOARD) {
			return FPV_OK;
		}
		return SwitchesOff(api, drone, a_frame);
	}

	// a_source (optional) gets the input source that libfpv used after the first steps.
	inline fpv_result Normalize(const LibFpvApi& api, fpv_drone* drone, fpv_input_source* a_source = nullptr)
	{
		constexpr int keys[]{ 'W', 'S', 'A', 'D', 'T', 'B', FPV_KEY_ENTER,
			FPV_KEY_UP, FPV_KEY_DOWN, FPV_KEY_LEFT, FPV_KEY_RIGHT };
		for (const auto key : keys) {
			api.fpv_input_key(key, 0);
		}
		api.fpv_set_paused(0);
		fpv_frame frame{};
		auto result = Advance(api, drone, frame);
		if (result != FPV_OK) {
			return result;
		}
		fpv_input_status status{};
		status.struct_size = sizeof(status);
		const auto source = api.fpv_input_get_status(&status) == FPV_OK ? status.source : FPV_INPUT_SOURCE_NONE;
		if (a_source) {
			*a_source = source;
		}
		// A radio, gamepad or host owns its switches: Betaflight's arm safety guards them
		// (an arm switch that is ON at the start does not arm the drone).
		if (!InputSource::KeyboardNormalize(source)) {
			return FPV_OK;
		}
		result = SwitchesOff(api, drone, frame);
		if (result != FPV_OK) {
			return result;
		}
		// With keyboardHover=off, releasing W/S leaves throttle latched. A
		// complete arm cycle resets it through mapKeyboard, then ends disarmed.
		// Only do this after confirming both switches are already OFF.
		if (frame.channels[4] < 0.0f && frame.channels[7] < 0.0f && frame.channels[2] > -0.99f) {
			for (const int down : { 1, 0, 1, 0 }) {
				api.fpv_input_key(FPV_KEY_ENTER, down);
				result = Advance(api, drone, frame);
				if (result != FPV_OK) {
					api.fpv_input_key(FPV_KEY_ENTER, 0);
					return result;
				}
			}
		}
		return frame.channels[4] < 0.0f && frame.channels[7] < 0.0f &&
			frame.channels[2] <= -0.99f ? FPV_OK : FPV_ERROR_INTERNAL;
	}

	// Runs Betaflight CLI commands; a_output gets the CLI's text.
	inline fpv_result Cli(const LibFpvApi& api, const char* a_commands, std::string& a_output)
	{
		char* out = nullptr;
		const auto result = api.fpv_cli_exec(a_commands, &out);
		a_output = out ? out : "";
		if (out) {
			api.fpv_free(out);
		}
		return result;
	}

	// Writes one `aux` slot and reads it back. FPV_ERROR_PARSE: the CLI reported an error,
	// or the slot read back is not a_slot. a_detail gets the command, and the CLI's
	// error text on failure.
	inline fpv_result WriteSlot(const LibFpvApi& api, const FlightMode::AuxSlot& a_slot, std::string& a_detail)
	{
		a_detail = FlightMode::Line(a_slot);
		std::string out;
		auto        result = Cli(api, a_detail.c_str(), out);
		if (result == FPV_OK && FlightMode::CliFailed(out)) {
			a_detail += " (CLI: " + out + ")";
			return FPV_ERROR_PARSE;
		}
		if (result != FPV_OK) {
			return result;
		}
		result = Cli(api, "aux", out);
		if (result != FPV_OK) {
			return result;
		}
		if (FlightMode::FindIndex(out, a_slot.index) != a_slot) {
			a_detail += " (not confirmed by 'aux')";
			return FPV_ERROR_PARSE;
		}
		return FPV_OK;
	}

	// Puts the AUX2 mode slot in a_mode (FlightMode.h). The change is live and is not
	// saved: Betaflight keeps it until its next reboot. a_detail gets the command sent,
	// or why nothing was sent. a_before (optional) gets the slot as it was before the
	// change, to restore it later. FPV_ERROR_NOT_FOUND: no ANGLE/HORIZON slot on AUX2.
	inline fpv_result SetMode(const LibFpvApi& api, FlightMode::Mode a_mode, std::string& a_detail,
		FlightMode::AuxSlot* a_before = nullptr)
	{
		std::string out;
		auto        result = Cli(api, "aux", out);
		if (result != FPV_OK) {
			a_detail = "the CLI command 'aux' failed";
			return result;
		}
		const auto slot = FlightMode::FindSlot(out);
		if (!slot) {
			a_detail = "no ANGLE or HORIZON mode range on AUX2";
			return FPV_ERROR_NOT_FOUND;
		}
		if (a_before) {
			*a_before = *slot;
		}
		return WriteSlot(api, FlightMode::Target(*slot, a_mode), a_detail);
	}
}
