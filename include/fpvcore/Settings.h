#pragma once

#include "FlightMode.h"
#include "KeyMap.h"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace fpvcore
{
	// The game-specific part of the settings. The consumer gives it: the core knows no key
	// codes, no INI section and no plugin folder of a game.
	struct SettingsSpec
	{
		// The INI section that has the keys.
		std::string section{ "General" };

		// The game's key codes (KeyMap.h). Load uses the flight table: the fly, reset and mode
		// keys must not be flight keys.
		KeyMap keys{};

		// The default keys, in the game's key codes (Skyrim, DirectInput scan codes: 199
		// Home, 19 R, 50 M).
		std::uint32_t flyKey{ 0 };
		std::uint32_t resetKey{ 0 };
		std::uint32_t modeKey{ 0 };

		// Keys that can never be the fly, reset or mode key, in addition to code 0 (no key).
		// Skyrim: 1 (Esc) and 0x29 (the console key).
		std::vector<std::uint32_t> reservedKeys;

		// The default iRayLayer: the game's collision layer of the drone rays (Skyrim: 30,
		// kCharController). iRayLayer accepts 0..rayLayerMax.
		std::uint32_t rayLayer{ 0 };
		std::uint32_t rayLayerMax{ 127 };

		// The libfpv.dll to load when sLibfpvPath is empty, relative to the plugin folder
		// (Skyrim: SkyrimFPV/libfpv.dll).
		std::filesystem::path defaultLibfpvPath{ "libfpv.dll" };
	};

	// The plugin's own INI (the consumer gives the path). A missing key keeps the default.
	// The core never writes a file: libfpv's shared files in %APPDATA%\libfpv stay libfpv's.
	struct Settings
	{
		// Key codes of the game (SettingsSpec::keys). 0 = no key.
		std::uint32_t flyKey{ 0 };    // iFlyKey: start and stop a flight
		std::uint32_t resetKey{ 0 };  // iResetKey: the drone back to the spawn point, upright and repaired
		std::uint32_t modeKey{ 0 };   // iModeKey: the next flight mode (ACRO -> ANGLE -> HORIZON)

		// The flight mode at the start of each flight (sFlightMode = acro | angle | horizon).
		FlightMode::Mode flightMode{ FlightMode::Mode::kAcro };

		// Spawn point relative to the player's feet, metres.
		float spawnUp{ 2.0f };
		float spawnForward{ 1.5f };

		float logInterval{ 1.0f };  // seconds between periodic log lines (verbose log only)

		// bVerboseLog: the plugin log also gets debug lines (periodic telemetry).
		bool verboseLog{ false };  // raises the log level of the plugin log to debug

		// Near plane of the FPV view, metres. 0 = libfpv's camera near plane (1 cm).
		float nearPlane{ 0.05f };

		// iRayLayer: the game's collision layer of the drone rays (SettingsSpec::rayLayer).
		std::uint32_t rayLayer{ 0 };

		// libfpv reads radios and gamepads (SDL3 with HIDAPI) in the game process. With no
		// device, the keyboard flies the drone. Read once, at the first flight.
		bool          deviceInput{ true };
		bool          configurator{ false };  // Betaflight Configurator WebSocket on localhost
		std::uint32_t logLevel{ 1 };          // libfpv log level: 0 debug, 1 info, 2 warn, 3 error

		// Long range flight: the exterior cell grid follows the drone (a game feature).
		// Off by default: the player's area unloads while the player is guarded.
		bool longRange{ false };

		// The weather's wind moves the drone. false: the plugin gives libfpv no weather wind
		// (still air).
		bool weatherWind{ true };

		// libfpv's Betaflight OSD over the FPV view.
		bool osd{ true };
		// The OSD style: -1 the player's choice in libfpv (F8 > OSD), 0 analog, 1 HD.
		int osdStyle{ -1 };

		// libfpv's fisheye lens and video feed. false: the plugin does not ask libfpv for them
		// (a kill switch for ENB or ReShade problems). Read once, at the first flight.
		bool videoEffects{ true };

		// Empty: <plugin folder>/<SettingsSpec::defaultLibfpvPath>. A relative path is
		// relative to the plugin folder.
		std::string libfpvPath;

		// SettingsSpec::defaultLibfpvPath, kept for ResolveLibfpvPath.
		std::filesystem::path defaultLibfpvPath{ "libfpv.dll" };

		std::vector<std::string> warnings;

		// The defaults of the game: the default keys, ray layer and libfpv path of a_spec.
		[[nodiscard]] static Settings Defaults(const SettingsSpec& a_spec);

		[[nodiscard]] static Settings LoadFromFile(const std::filesystem::path& a_path, const SettingsSpec& a_spec);

		// The libfpv.dll to load, from libfpvPath and the plugin folder.
		[[nodiscard]] std::filesystem::path ResolveLibfpvPath(const std::filesystem::path& a_pluginDir) const;
	};
}
