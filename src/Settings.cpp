#include "fpvcore/Settings.h"

#include "fpvcore/Utf8.h"

#include <algorithm>

#include <SimpleIni.h>

#include <cmath>
#include <format>

namespace fpvcore
{
	namespace
	{
		// A value that is not finite or is out of [a_min, a_max] keeps the default, with a warning.
		float ReadFloat(const CSimpleIniA& a_ini, const char* a_section, const char* a_key, float a_default, float a_min, float a_max, Settings& a_out)
		{
			const auto value = a_ini.GetDoubleValue(a_section, a_key, static_cast<double>(a_default));
			if (!std::isfinite(value) || value < a_min || value > a_max) {
				a_out.warnings.push_back(std::format("{}: {} is not in {}..{}, using {}", a_key, value, a_min, a_max, a_default));
				return a_default;
			}
			return static_cast<float>(value);
		}

		std::uint32_t ReadUInt(const CSimpleIniA& a_ini, const char* a_section, const char* a_key, std::uint32_t a_default, std::uint32_t a_max, Settings& a_out)
		{
			const auto value = a_ini.GetLongValue(a_section, a_key, static_cast<long>(a_default));
			if (value < 0 || static_cast<unsigned long>(value) > a_max) {
				a_out.warnings.push_back(std::format("{}: {} is not in 0..{}, using {}", a_key, value, a_max, a_default));
				return a_default;
			}
			return static_cast<std::uint32_t>(value);
		}
	}

	Settings Settings::Defaults(const SettingsSpec& a_spec)
	{
		Settings s;
		s.flyKey = a_spec.flyKey;
		s.resetKey = a_spec.resetKey;
		s.modeKey = a_spec.modeKey;
		s.rayLayer = a_spec.rayLayer;
		s.defaultLibfpvPath = a_spec.defaultLibfpvPath;
		return s;
	}

	Settings Settings::LoadFromFile(const std::filesystem::path& a_path, const SettingsSpec& a_spec)
	{
		Settings    s = Defaults(a_spec);
		const char* section = a_spec.section.c_str();
		CSimpleIniA ini;
		ini.SetUnicode();
		if (ini.LoadFile(a_path.c_str()) < 0) {
			s.warnings.push_back(std::format("{} not found or not readable, using the defaults", Utf8(a_path)));
			return s;
		}
		s.flyKey = ReadUInt(ini, section, "iFlyKey", s.flyKey, 255, s);
		s.resetKey = ReadUInt(ini, section, "iResetKey", s.resetKey, 255, s);
		s.modeKey = ReadUInt(ini, section, "iModeKey", s.modeKey, 255, s);
		if (const char* mode = ini.GetValue(section, "sFlightMode", nullptr)) {
			if (const auto parsed = FlightMode::Parse(mode)) {
				s.flightMode = *parsed;
			} else {
				s.warnings.push_back(std::format("sFlightMode: '{}' is not acro, angle or horizon, using {}", mode, FlightMode::Name(s.flightMode)));
			}
		}
		s.spawnUp = ReadFloat(ini, section, "fSpawnUp", s.spawnUp, 0.0f, 100.0f, s);
		s.spawnForward = ReadFloat(ini, section, "fSpawnForward", s.spawnForward, 0.0f, 100.0f, s);
		s.logInterval = ReadFloat(ini, section, "fLogInterval", s.logInterval, 0.05f, 60.0f, s);
		s.verboseLog = ini.GetBoolValue(section, "bVerboseLog", s.verboseLog);
		s.nearPlane = ReadFloat(ini, section, "fNearPlane", s.nearPlane, 0.0f, 1.0f, s);
		s.rayLayer = ReadUInt(ini, section, "iRayLayer", s.rayLayer, a_spec.rayLayerMax, s);
		s.deviceInput = ini.GetBoolValue(section, "bDeviceInput", s.deviceInput);
		s.configurator = ini.GetBoolValue(section, "bConfigurator", s.configurator);
		s.logLevel = ReadUInt(ini, section, "iLibfpvLogLevel", s.logLevel, 3, s);
		s.osd = ini.GetBoolValue(section, "bOsd", s.osd);
		s.longRange = ini.GetBoolValue(section, "bLongRange", s.longRange);
		s.weatherWind = ini.GetBoolValue(section, "bWeatherWind", s.weatherWind);
		if (const auto style = ini.GetLongValue(section, "iOsdStyle", s.osdStyle); style >= -1 && style <= 1) {
			s.osdStyle = static_cast<int>(style);
		} else {
			s.warnings.push_back(std::format("iOsdStyle: {} is not -1, 0 or 1, using {}", style, s.osdStyle));
		}
		s.videoEffects = ini.GetBoolValue(section, "bVideoEffects", s.videoEffects);
		s.libfpvPath = ini.GetValue(section, "sLibfpvPath", "");
		const Settings defaults = Defaults(a_spec);
		const auto     reserved = [&](std::uint32_t a_key) {
			return a_key == 0 || std::ranges::find(a_spec.reservedKeys, a_key) != a_spec.reservedKeys.end();
		};
		const auto flightKey = [&](std::uint32_t a_key) { return a_spec.keys.Flight(a_key) != 0; };
		if (reserved(s.flyKey) || reserved(s.resetKey) || s.flyKey == s.resetKey || flightKey(s.flyKey) || flightKey(s.resetKey)) {
			s.warnings.push_back(std::format("iFlyKey {} and iResetKey {} must be two different keys that do not fly the drone, using {} and {}",
				s.flyKey, s.resetKey, defaults.flyKey, defaults.resetKey));
			s.flyKey = defaults.flyKey;
			s.resetKey = defaults.resetKey;
		}
		const auto modeKeyOk = [&](std::uint32_t a_key) {
			return !reserved(a_key) && a_key != s.flyKey && a_key != s.resetKey && !flightKey(a_key);
		};
		if (!modeKeyOk(s.modeKey)) {
			// The default mode key can be iFlyKey or iResetKey too: then no mode key (0 is no key).
			const auto fallback = modeKeyOk(defaults.modeKey) ? defaults.modeKey : 0u;
			s.warnings.push_back(std::format("iModeKey {} must be a key that is not iFlyKey, iResetKey or a flight key, using {}{}", s.modeKey,
				fallback, fallback == 0 ? " (no mode key: the default mode key is iFlyKey or iResetKey)" : ""));
			s.modeKey = fallback;
		}
		return s;
	}

	std::filesystem::path Settings::ResolveLibfpvPath(const std::filesystem::path& a_pluginDir) const
	{
		if (libfpvPath.empty()) {
			return a_pluginDir / defaultLibfpvPath;
		}
		// The INI is UTF-8 (SetUnicode).
		const std::filesystem::path path(std::u8string(reinterpret_cast<const char8_t*>(libfpvPath.data()), libfpvPath.size()));
		return path.is_absolute() ? path : a_pluginDir / path;
	}
}
