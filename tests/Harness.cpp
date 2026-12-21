// Game-free harness for fpvcore (taken from the SkyrimFPV harness). The test fixtures use
// Skyrim's values (DirectInput scan codes, about 70 game units per metre) as one example
// game. Commands:
//   coords                      the game <-> libfpv coordinate mapping (no DLL)
//   flight                      the FPV view math and the keyboard gate (no DLL)
//   overlay                     B-7b: draw-data copy, snapshots, overlay states, input routing (no DLL)
//   overlay-render (same options as drop)
//       B-7b: libfpv's F8 overlay gives draw data when open; F8 and Esc close it.
//   osd                         B-3: OSD visibility, style selection, snapshot clear (no DLL)
//   osd-render (same options as drop)
//       B-3: fpv_osd_draw_data gives draw data after ticks; the OSD disable switch hides it.
//   video                       B-5: init flags, lens UV math, video snapshot copy (no DLL)
//   video-render (same options as drop)
//       B-5: with FPV_INIT_VIDEO_FEED, frame.video_feed is filled and has lines after ticks.
//   game-controls               B-7c: the game controls the plugin declares and their press mapping (no DLL)
//   game-controls-dll (same options as drop)
//       B-7c: fpv_controls_set accepts the controls; an injected key press shows as a press.
//   environment                 B-10: water (hub to world, under water, drag) and wind mapping (no DLL)
//   environment-dll (same options as drop)
//       B-10: fpv_drone_push, fpv_drone_damage_props and fpv_wind_set are accepted and act.
//   settings --scratch <dir>    the INI parser and the sample INI (no DLL)
//   drop --dll <libfpv.dll> --timing manual|thread --data <dir> [--optional]
//       loads libfpv like the plugin, drops a disarmed drone from 2 m onto a flat
//       ground (a raycast plane at z = 0, world coordinates) and checks where it rests.
//   cycle (same options as drop)
//       init -> create -> delete -> terminate, two times in one process, as the plugin's
//       B-1 spawn and delete keys did.
//   flight-mode (same options as drop)
//       B-8: sets ACRO, ANGLE and HORIZON through the AUX2 mode range, checks the mode
//       bits in fpv_frame.flags, and checks that ACRO keeps a tilt and ANGLE levels.
//   skip <reason>               prints the reason and exits with 77 (CTest: skipped)
// Exit code 0 = pass, 1 = fail, 77 = skipped (skip, or --optional and the DLL is missing).

// FrameDriver tests pass always-throwing lambdas, so MSVC flags the code after them
// as unreachable (C4702) in those test instantiations only.
#pragma warning(disable : 4702)

#include <fpvcore/Coords.h>
#include <fpvcore/EnvironmentCore.h>
#include <fpvcore/ExitTaskDispatch.h>
#include <fpvcore/FlightInput.h>
#include <fpvcore/FlightMath.h>
#include <fpvcore/FpvLoader.h>
#include <fpvcore/FrameDriver.h>
#include <fpvcore/GameControls.h>
#include <fpvcore/GamepadGate.h>
#include <fpvcore/InputSource.h>
#include <fpvcore/KeyGate.h>
#include <fpvcore/KeyMap.h>
#include <fpvcore/OsdCore.h>
#include <fpvcore/OverlayCore.h>
#include <fpvcore/Settings.h>
#include <fpvcore/VersionCore.h>
#include <fpvcore/VideoCore.h>

#include <Windows.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <thread>
#include <chrono>
#include <cmath>
#include <limits>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <mutex>
#include <numbers>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace
{
	namespace C = fpvcore::Coords;
	constexpr int kSkip = 77;

	// The example game of the fixtures: Skyrim. Game units per metre = 1 / Havok scale.
	constexpr float                        kUnitsPerMeter = 1.0f / 0.0142875f;
	constexpr fpv_coord_system             kSystem = C::System(kUnitsPerMeter);
	constexpr fpvcore::KeyMap              kDik = fpvcore::KeyMaps::DirectInputScanCodes();
	constexpr float                        kFovAspect = 16.0f / 9.0f;  // Skyrim's worldFOV: Hor+ at 16:9
	constexpr fpvcore::GameControls::Names kControlNames{ "skyrimfpv.exit_fpv", "skyrimfpv.reset_drone" };

	[[nodiscard]] fpvcore::SettingsSpec SkyrimSpec()
	{
		fpvcore::SettingsSpec spec;
		spec.keys = kDik;
		spec.flyKey = 199;                // DIK_HOME
		spec.resetKey = 19;               // DIK_R
		spec.modeKey = 50;                // DIK_M
		spec.reservedKeys = { 1, 0x29 };  // Esc, the console key
		spec.rayLayer = 30;               // kCharController
		spec.defaultLibfpvPath = std::filesystem::path("SkyrimFPV") / "libfpv.dll";
		return spec;
	}

	std::mutex g_printLock;
	int        g_failures = 0;

	template <class... Args>
	void Print(std::format_string<Args...> a_fmt, Args&&... a_args)
	{
		const std::scoped_lock guard(g_printLock);
		std::fputs(std::format(a_fmt, std::forward<Args>(a_args)...).c_str(), stdout);
		std::fputc('\n', stdout);
		std::fflush(stdout);
	}

	void Check(bool a_ok, std::string_view a_what)
	{
		Print("{} {}", a_ok ? "PASS" : "FAIL", a_what);
		if (!a_ok) {
			++g_failures;
		}
	}

	[[nodiscard]] bool Near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }
	[[nodiscard]] bool Near(const C::Vec3& a, const C::Vec3& b, float tol)
	{
		return Near(a.x, b.x, tol) && Near(a.y, b.y, tol) && Near(a.z, b.z, tol);
	}
	[[nodiscard]] std::string Str(const C::Vec3& v) { return std::format("({:.4f}, {:.4f}, {:.4f})", v.x, v.y, v.z); }
	[[nodiscard]] float Deg(float rad) { return rad * 180.0f / std::numbers::pi_v<float>; }
	[[nodiscard]] float AngleDiff(float a, float b)
	{
		float d = std::fmod(a - b + std::numbers::pi_v<float>, 2.0f * std::numbers::pi_v<float>);
		if (d < 0.0f) {
			d += 2.0f * std::numbers::pi_v<float>;
		}
		return d - std::numbers::pi_v<float>;
	}

	// ---- coords -------------------------------------------------------------------

	int RunCoords()
	{
		Check(Near(kUnitsPerMeter, 69.9913f, 0.001f), std::format("units per metre = 1 / Havok scale = {:.4f}", kUnitsPerMeter));
		Check(kSystem.units_per_meter == kUnitsPerMeter, "libfpv coords: the scale is the one the consumer gives");
		Check(kSystem.right == FPV_AXIS_POS_X && kSystem.up == FPV_AXIS_POS_Z && kSystem.forward == FPV_AXIS_POS_Y,
			"libfpv coords: right +X (east), up +Z, forward +Y (north)");

		// Heading 0 faces north, 90 degrees faces east (clockwise seen from above).
		Check(Near(C::LocalForward(C::FromHeading(0.0f)), { 0.0f, 1.0f, 0.0f }, 1e-6f), "heading 0 -> forward +Y (north)");
		const float east = 0.5f * std::numbers::pi_v<float>;
		Check(Near(C::LocalForward(C::FromHeading(east)), { 1.0f, 0.0f, 0.0f }, 1e-6f), "heading 90 -> forward +X (east)");
		for (float deg = -180.0f; deg <= 180.0f; deg += 15.0f) {
			const float h = deg * std::numbers::pi_v<float> / 180.0f;
			const auto  q = C::FromHeading(h);
			const auto  f = C::LocalForward(q);
			const auto  u = C::LocalUp(q);
			const auto  r = C::LocalRight(q);
			const bool  ok = Near(f, C::HeadingForward(h), 1e-5f) && Near(u, { 0.0f, 0.0f, 1.0f }, 1e-5f) &&
			                Near(C::Cross(f, u), r, 1e-5f) && Near(AngleDiff(C::HeadingOf(f), h), 0.0f, 1e-5f);
			if (!ok) {
				Check(false, std::format("heading {}: forward {} up {} right {}", deg, Str(f), Str(u), Str(r)));
			}
		}
		Check(g_failures == 0, "every heading: forward = HeadingForward, up = +Z, forward x up = right (right-handed)");

		// Hit normals for libfpv: unit length, facing the ray origin (libfpv.h, fpv_raycast_hit).
		const C::Vec3 down{ 0.0f, 0.0f, -1.0f };
		const auto    kept = C::FaceRayOrigin({ 0.0f, 0.0f, 2.0f }, down);
		Check(kept && Near(*kept, { 0.0f, 0.0f, 1.0f }, 1e-6f), "a normal against the ray is kept and normalised");
		const auto turned = C::FaceRayOrigin({ 0.0f, 0.0f, -0.5f }, down);
		Check(turned && Near(*turned, { 0.0f, 0.0f, 1.0f }, 1e-6f), "a normal along the ray is turned round and normalised");
		const auto oblique = C::FaceRayOrigin({ 3.0f, 0.0f, 4.0f }, { 1.0f, 0.0f, 0.0f });
		Check(oblique && Near(*oblique, { -0.6f, 0.0f, -0.8f }, 1e-6f) && C::Dot(*oblique, { 1.0f, 0.0f, 0.0f }) < 0.0f,
			"an oblique normal along the ray is turned round");
		Check(!C::FaceRayOrigin({ 0.0f, 0.0f, 0.0f }, down), "a zero normal gives no normal");
		Check(!C::Normalize({ 0.0f, 0.0f, 0.0f }) && !C::Normalize({ NAN, 0.0f, 0.0f }), "a zero or NaN direction has no unit vector");
		const auto unit = C::Normalize({ 0.0f, 3.0f, 4.0f });
		Check(unit && Near(*unit, { 0.0f, 0.6f, 0.8f }, 1e-6f), "Normalize gives a unit vector");
		return g_failures == 0 ? 0 : 1;
	}

	// ---- settings -----------------------------------------------------------------

	int RunSettings(const std::filesystem::path& a_scratch)
	{
		const auto spec = SkyrimSpec();
		const auto defaults = fpvcore::Settings::Defaults(spec);
		const auto sample = fpvcore::Settings::LoadFromFile(FPVCORE_SAMPLE_INI_PATH, spec);
		Check(sample.warnings.empty(), "the sample INI loads without warnings");
		Check(sample.flyKey == defaults.flyKey && sample.resetKey == defaults.resetKey && sample.spawnUp == defaults.spawnUp &&
				  sample.spawnForward == defaults.spawnForward && sample.logInterval == defaults.logInterval && sample.nearPlane == defaults.nearPlane &&
				  sample.rayLayer == defaults.rayLayer && sample.deviceInput == defaults.deviceInput &&
				  sample.configurator == defaults.configurator && sample.logLevel == defaults.logLevel && sample.libfpvPath.empty(),
			"the sample INI has the default values");

		const auto missing = fpvcore::Settings::LoadFromFile(a_scratch / "does-not-exist.ini", spec);
		Check(missing.warnings.size() == 1 && missing.flyKey == defaults.flyKey, "a missing INI gives the defaults and one warning");
		Check(defaults.flyKey == 199 && defaults.resetKey == 19, "the default keys are Home (fly) and R (reset)");

		std::filesystem::create_directories(a_scratch);
		const auto bad = a_scratch / "bad.ini";
		{
			std::ofstream out(bad);
			out << "[General]\niFlyKey = 300\niResetKey = 34\nfSpawnUp = -1\nfLogInterval = 0.5\niRayLayer = 6\nbDeviceInput = true\n"
			       "sLibfpvPath = C:\\x\\libfpv.dll\n";
		}
		const auto s = fpvcore::Settings::LoadFromFile(bad, spec);
		Check(s.flyKey == defaults.flyKey && s.resetKey == 34, "an out-of-range key keeps the default, a valid key (G) is read");
		Check(s.spawnUp == defaults.spawnUp && s.logInterval == 0.5f && s.rayLayer == 6 && s.deviceInput, "values are read and range-checked");
		Check(s.libfpvPath == "C:\\x\\libfpv.dll", "sLibfpvPath is read");
		Check(s.warnings.size() == 2, std::format("two warnings for two bad values (got {})", s.warnings.size()));

		// The fly and reset keys: two different keys, and not a key that flies the drone.
		const auto keys = a_scratch / "keys.ini";
		for (const auto* body : { "iFlyKey = 17\n", "iFlyKey = 40\niResetKey = 40\n", "iResetKey = 28\n", "iFlyKey = 1\n", "iResetKey = 41\n" }) {
			{
				std::ofstream out(keys);
				out << "[General]\n" << body;
			}
			const auto k = fpvcore::Settings::LoadFromFile(keys, spec);
			Check(k.flyKey == defaults.flyKey && k.resetKey == defaults.resetKey && k.warnings.size() == 1,
				std::format("bad key pair '{}' -> the default keys and one warning", std::string_view(body).substr(0, std::strlen(body) - 1)));
		}
		{
			std::ofstream out(keys);
			out << "[General]\niFlyKey = 210\niResetKey = 211\n";
		}
		const auto k = fpvcore::Settings::LoadFromFile(keys, spec);
		Check(k.flyKey == 210 && k.resetKey == 211 && k.warnings.empty(), "a good key pair is read");

		// B-8: the flight mode at flight start (sFlightMode) and the mode key (iModeKey).
		using fpvcore::FlightMode::Mode;
		Check(defaults.flightMode == Mode::kAcro && sample.flightMode == Mode::kAcro, "sFlightMode is acro by default and in the sample INI");
		Check(defaults.modeKey == 50 && sample.modeKey == 50, "iModeKey is M (50) by default and in the sample INI");
		const auto modeIni = a_scratch / "mode.ini";
		const auto loadMode = [&](std::string_view a_body) {
			{
				std::ofstream out(modeIni);
				out << "[General]\n" << a_body;
			}
			return fpvcore::Settings::LoadFromFile(modeIni, spec);
		};
		const auto angle = loadMode("sFlightMode = Angle\niModeKey = 49\n");
		Check(angle.flightMode == Mode::kAngle && angle.modeKey == 49 && angle.warnings.empty(), "sFlightMode and iModeKey are read");
		Check(loadMode("sFlightMode = horizon\n").flightMode == Mode::kHorizon, "sFlightMode = horizon is read");
		const auto badMode = loadMode("sFlightMode = 3d\n");
		Check(badMode.flightMode == Mode::kAcro && badMode.warnings.size() == 1, "an unknown sFlightMode keeps acro, with a warning");
		for (const auto* body : { "iModeKey = 199\n", "iModeKey = 19\n", "iModeKey = 17\n", "iModeKey = 41\n", "iModeKey = 1\n" }) {
			const auto m = loadMode(body);
			Check(m.modeKey == 50 && m.warnings.size() == 1, std::format("bad iModeKey '{}' -> M and one warning", std::string_view(body).substr(0, std::strlen(body) - 1)));
		}
		// The fallback M can collide with the fly or reset key: then there is no mode key.
		for (const auto* body : { "iFlyKey = 50\n", "iResetKey = 50\n", "iFlyKey = 50\niModeKey = 17\n" }) {
			const auto m = loadMode(body);
			Check(m.modeKey == 0 && m.modeKey != m.flyKey && m.modeKey != m.resetKey && m.warnings.size() == 1,
				std::format("'{}': M is taken -> no mode key and one warning", std::string_view(body).substr(0, std::strlen(body) - 1)));
		}
		const auto moved = loadMode("iFlyKey = 50\niModeKey = 49\n");
		Check(moved.flyKey == 50 && moved.modeKey == 49 && moved.warnings.empty(), "M as fly key with another mode key is valid");

		// B-7a: libfpv reads radios and gamepads by default; with no device the keyboard flies.
		Check(defaults.deviceInput && sample.deviceInput, "bDeviceInput is true by default and in the sample INI");
		{
			std::ofstream out(modeIni);
			out << "[General]\nbDeviceInput = false\n";
		}
		Check(!fpvcore::Settings::LoadFromFile(modeIni, spec).deviceInput, "bDeviceInput = false turns device input off");

		// sLibfpvPath: empty = the consumer's default (SkyrimFPV/libfpv.dll), relative = relative to the plugin folder.
		const std::filesystem::path pluginDir = a_scratch / "Plugins";
		Check(defaults.ResolveLibfpvPath(pluginDir) == pluginDir / "SkyrimFPV" / "libfpv.dll", "empty sLibfpvPath -> <plugin folder>/SkyrimFPV/libfpv.dll");
		auto relative = defaults;
		relative.libfpvPath = "other\\libfpv.dll";
		Check(relative.ResolveLibfpvPath(pluginDir) == pluginDir / "other" / "libfpv.dll", "a relative sLibfpvPath is relative to the plugin folder");
		Check(s.ResolveLibfpvPath(pluginDir) == std::filesystem::path("C:\\x\\libfpv.dll"), "an absolute sLibfpvPath is kept");
		Check(!defaults.verboseLog && !sample.verboseLog, "bVerboseLog is false by default and in the sample INI");
		{
			std::ofstream out(modeIni);
			out << "[General]\nbVerboseLog = true\n";
		}
		Check(fpvcore::Settings::LoadFromFile(modeIni, spec).verboseLog, "bVerboseLog = true is read");
		// B-3: the Betaflight OSD.
		Check(defaults.osd && sample.osd && defaults.osdStyle == -1 && sample.osdStyle == -1,
			"bOsd is true and iOsdStyle is -1 (the player's libfpv choice) by default and in the sample INI");
		{
			std::ofstream out(modeIni);
			out << "[General]\nbOsd = false\niOsdStyle = 1\nbVideoEffects = false\n";
		}
		const auto osdOff = fpvcore::Settings::LoadFromFile(modeIni, spec);
		Check(!osdOff.osd && osdOff.osdStyle == 1 && osdOff.warnings.empty(), "bOsd = false and iOsdStyle = 1 are read");
		Check(defaults.videoEffects && sample.videoEffects && !osdOff.videoEffects, "bVideoEffects: true by default and in the sample INI; false is read");
		for (const char* badStyle : { "2", "-2" }) {
			{
				std::ofstream out(modeIni);
				out << "[General]\niOsdStyle = " << badStyle << "\n";
			}
			const auto o = fpvcore::Settings::LoadFromFile(modeIni, spec);
			Check(o.osdStyle == -1 && o.warnings.size() == 1, std::format("iOsdStyle = {} keeps -1, with a warning", badStyle));
		}
		Check(!defaults.longRange && !sample.longRange, "bLongRange is false by default and in the sample INI");
		{
			std::ofstream out(modeIni);
			out << "[General]\nbLongRange = true\n";
		}
		const auto longRange = fpvcore::Settings::LoadFromFile(modeIni, spec);
		Check(longRange.longRange && longRange.warnings.empty(), "bLongRange = true is read");
		Check(defaults.weatherWind && sample.weatherWind, "bWeatherWind is true by default and in the sample INI");

		// The game-specific part comes from the consumer's SettingsSpec.
		{
			std::ofstream out(modeIni);
			out << "[Drone]\niFlyKey = 210\niRayLayer = 6\n[General]\niFlyKey = 211\n";
		}
		auto other = spec;
		other.section = "Drone";
		const auto drone = fpvcore::Settings::LoadFromFile(modeIni, other);
		Check(drone.flyKey == 210 && drone.rayLayer == 6 && drone.warnings.empty(), "settings: the section comes from the SettingsSpec");
		other = spec;
		other.reservedKeys = { 1, 0x29, 210 };
		{
			std::ofstream out(modeIni);
			out << "[General]\niFlyKey = 210\n";
		}
		const auto reservedKey = fpvcore::Settings::LoadFromFile(modeIni, other);
		Check(reservedKey.flyKey == 199 && reservedKey.warnings.size() == 1, "settings: a reserved key of the SettingsSpec is refused");
		other = spec;
		other.rayLayerMax = 31;
		{
			std::ofstream out(modeIni);
			out << "[General]\niRayLayer = 40\n";
		}
		const auto layer = fpvcore::Settings::LoadFromFile(modeIni, other);
		Check(layer.rayLayer == 30 && layer.warnings.size() == 1, "settings: iRayLayer above rayLayerMax keeps the default");
		other = spec;
		other.keys = fpvcore::KeyMap{};  // a game where 0x11 (W in DIK) is not a flight key
		{
			std::ofstream out(modeIni);
			out << "[General]\niFlyKey = 17\n";
		}
		const auto noFlightKeys = fpvcore::Settings::LoadFromFile(modeIni, other);
		Check(noFlightKeys.flyKey == 17 && noFlightKeys.warnings.empty(), "settings: the flight keys come from the SettingsSpec's KeyMap");
		return g_failures == 0 ? 0 : 1;
	}


	// ---- flight -------------------------------------------------------------------

	namespace M = fpvcore::FlightMath;

	[[nodiscard]] bool Near(const M::Mat3& a, const M::Mat3& b, float tol)
	{
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				if (!Near(a.m[r][c], b.m[r][c], tol)) {
					return false;
				}
			}
		}
		return true;
	}

	[[nodiscard]] bool Orthonormal(const M::Mat3& a_m)
	{
		if (!Near(M::Mul(M::Transpose(a_m), a_m), M::Mat3{}, 1e-4f)) {
			return false;
		}
		const auto det = C::Dot(C::Cross(a_m.Column(0), a_m.Column(1)), a_m.Column(2));
		return Near(det, 1.0f, 1e-4f);
	}

	// A rotation about a unit axis (Rodrigues), for test frames.
	[[nodiscard]] M::Mat3 AxisAngle(const C::Vec3& a, float a_rad)
	{
		const float c = std::cos(a_rad);
		const float s = std::sin(a_rad);
		const float t = 1.0f - c;
		M::Mat3     m;
		m.m[0][0] = t * a.x * a.x + c;
		m.m[0][1] = t * a.x * a.y - s * a.z;
		m.m[0][2] = t * a.x * a.z + s * a.y;
		m.m[1][0] = t * a.x * a.y + s * a.z;
		m.m[1][1] = t * a.y * a.y + c;
		m.m[1][2] = t * a.y * a.z - s * a.x;
		m.m[2][0] = t * a.x * a.z - s * a.y;
		m.m[2][1] = t * a.y * a.z + s * a.x;
		m.m[2][2] = t * a.z * a.z + c;
		return m;
	}

	void RunFov()
	{
		// worldFOV is the horizontal FOV at 16:9 (feasibility section 10). libfpv's default FPV
		// camera without the lens pass has fov_y = 100 degrees.
		const float w100 = M::WorldFovFromVertical(100.0f, kFovAspect);
		Check(Near(w100, 129.42f, 0.05f), std::format("fov_y 100 -> worldFOV {:.2f} (expected 129.42)", w100));
		const float tanRatio = std::tan(M::Radians(w100) / 2.0f) / std::tan(M::Radians(100.0f) / 2.0f);
		Check(Near(tanRatio, 16.0f / 9.0f, 1e-4f), "tan(worldFOV / 2) = tan(fov_y / 2) * 16 / 9");
		// The in-game evidence: fov 80 gave T = tan(40 deg) * 9 / 16 = 0.4720 (section 12.6).
		const float v80 = M::VerticalFromWorldFov(80.0f, kFovAspect);
		Check(Near(std::tan(M::Radians(v80) / 2.0f), 0.4720f, 1e-4f), std::format("worldFOV 80 -> fov_y {:.2f}, top plane 0.4720 as in the game", v80));
		bool roundTrip = true;
		for (float fy = 10.0f; fy <= 150.0f; fy += 10.0f) {
			const float w = M::WorldFovFromVertical(fy, kFovAspect);
			roundTrip = roundTrip && Near(M::VerticalFromWorldFov(w, kFovAspect), fy, 1e-3f) && w > fy && w < 180.0f;
		}
		Check(roundTrip, "fov_y -> worldFOV -> fov_y round trip; worldFOV is wider and below 180");
		const auto fr = M::FrustumFor(100.0f, 2.389f);
		Check(Near(fr.top, std::tan(M::Radians(50.0f)), 1e-5f) && Near(fr.bottom, -fr.top, 1e-6f) && Near(fr.right, fr.top * 2.389f, 1e-5f) &&
				  Near(fr.left, -fr.right, 1e-6f),
			"frustum: top = tan(fov_y / 2), right = top * aspect (Hor+)");
	}

	void RunDt()
	{
		Check(M::ClampFrameDt(0.016f) == 0.016f, "frame_dt: a normal frame is kept");
		Check(M::ClampFrameDt(0.1f) == 0.1f && M::ClampFrameDt(0.5f) == M::kMaxFrameDt && M::ClampFrameDt(30.0f) == 0.1f,
			"frame_dt: a hitch or a pause is clamped to 0.1 s");
		Check(M::ClampFrameDt(-0.01f) == 0.0f && M::ClampFrameDt(NAN) == 0.0f && M::ClampFrameDt(INFINITY) == 0.0f,
			"frame_dt: negative or not finite gives 0");
	}

	void RunFrameDriver()
	{
		fpvcore::FrameDriver driver;
		using Source = fpvcore::FrameDriver::Source;
		using Result = fpvcore::FrameDriver::Result;
		int originals = 0, services = 0, ticks = 0, publications = 0, resets = 0, exits = 0;
		bool flying = true, paused = false, fresh = true, resetRequested = false, exitRequested = false;
		const auto original = [&] { ++originals; };
		const auto service = [&] {
			++services;
			if (exitRequested) {
				++exits;
				flying = false;
				exitRequested = false;
			}
			if (!flying || paused || !fresh) { return false; }
			if (resetRequested) { ++resets; resetRequested = false; }
			++ticks;
			return true;
		};
		const auto publish = [&] { ++publications; };
		const auto mainFrame = [&] { return driver.Run(Source::kMainReturn, 42, 42, original, service, publish); };
		// No camera callbacks at all: Main return must independently service and publish.
		for (int i = 0; i < 5; ++i) { mainFrame(); }
		resetRequested = true;
		mainFrame();
		Check(originals == 6 && services == 6 && ticks == 6 && publications == 6 && resets == 1,
			"Main frames progress and publish without any camera/actor callbacks");
		for (const auto source : { Source::kCamera0, Source::kCamera1, Source::kCamera2 }) {
			Check(driver.Run(source, 42, 42, original, service, publish) == Result::kWrongSite,
				"camera callbacks cannot drive flight or duplicate publication");
		}
		Check(originals == 9 && services == 6 && ticks == 6 && publications == 6,
			"rejected camera sources preserve original calls without extra ticks");
		Check(driver.Run(Source::kMainReturn, 7, 42, original, service, publish) == Result::kWrongThread &&
			driver.Run(Source::kMainReturn, 42, 0, original, service, publish) == Result::kWrongThread &&
			originals == 11 && services == 6 && publications == 6,
			"wrong thread/missing Main call original once and cannot service/publish");
		paused = true;
		mainFrame();
		exitRequested = true;
		mainFrame();
		mainFrame();  // inactive held-key restoration still gets lifecycle service
		Check(services == 9 && ticks == 6 && publications == 6 && exits == 1 && !flying,
			"paused queued exit and inactive maintenance service without ticking/publishing");
		paused = false;
		flying = true;
		fresh = false;
		mainFrame();
		Check(services == 10 && publications == 6, "no successful fresh pose means no publication");
		fresh = true;
		Result nested = Result::kRan;
		const int beforeOriginals = originals;
		driver.Run(Source::kMainReturn, 42, 42,
			[&] { ++originals; nested = mainFrame(); }, service, publish);
		Check(nested == Result::kNested && originals == beforeOriginals + 2 && services == 11 && publications == 7,
			"recursion during original executes both originals but services/publishes only outer return");
		driver.Run(Source::kMainReturn, 42, 42, original,
			[&] { nested = mainFrame(); return false; }, publish);
		Check(nested == Result::kNested && services == 11 && publications == 7,
			"recursion during service cannot tick or publish a nested frame");
		try {
			driver.Run(Source::kMainReturn, 42, 42, [] { throw 1; }, service, publish);
		} catch (int) {}
		Check(services == 11 && publications == 7, "original unwind never services or publishes");
		try {
			driver.Run(Source::kMainReturn, 42, 42, original, []() -> bool { throw 1; }, publish);
		} catch (int) {}
		Check(mainFrame() == Result::kRan && services == 12 && publications == 8,
			"whole-frame recursion guard resets after original/service unwind");
		std::vector<int> order;
		driver.Run(Source::kMainReturn, 42, 42, [&] { order.push_back(1); },
			[&] { order.push_back(2); return true; }, [&] { order.push_back(3); });
		Check(order == std::vector<int>{ 1, 2, 3 }, "normal original return precedes service, then publication");
	}

	// B-7a: which input source lets the plugin drive the flight mode and the keyboard switches.
	void RunInputSourceLogic()
	{
		namespace I = fpvcore::InputSource;
		Check(I::ModeKeyAllowed(FPV_INPUT_SOURCE_KEYBOARD) && I::ModeKeyAllowed(FPV_INPUT_SOURCE_GAMEPAD) && I::ModeKeyAllowed(FPV_INPUT_SOURCE_NONE),
			"input: the mode key and sFlightMode work for keyboard and gamepad (libfpv sends AUX2 high)");
		Check(!I::ModeKeyAllowed(FPV_INPUT_SOURCE_RADIO) && !I::ModeKeyAllowed(FPV_INPUT_SOURCE_HOST),
			"input: a radio (also a lost radio) and host channels own AUX2: no mode key");
		Check(I::KeyboardNormalize(FPV_INPUT_SOURCE_KEYBOARD) && I::KeyboardNormalize(FPV_INPUT_SOURCE_NONE),
			"input: keyboard flight start normalizes the keyboard arm and turtle switches");
		Check(!I::KeyboardNormalize(FPV_INPUT_SOURCE_RADIO) && !I::KeyboardNormalize(FPV_INPUT_SOURCE_GAMEPAD) &&
				  !I::KeyboardNormalize(FPV_INPUT_SOURCE_HOST),
			"input: no keyboard normalization when a device owns the switches");

		fpv_input_status raw{};
		raw.struct_size = sizeof(raw);
		raw.source = FPV_INPUT_SOURCE_KEYBOARD;
		std::snprintf(raw.device_name, sizeof(raw.device_name), "%s", "keyboard");
		raw.needs_setup = 1;
		raw.device_count = 1;
		const auto status = I::From(raw);
		Check(status.source == FPV_INPUT_SOURCE_KEYBOARD && status.device == "keyboard" && status.needsSetup && status.deviceCount == 1,
			"input: fpv_input_status copies into a comparable status");
		const auto text = I::Text(status);
		Check(text.find("keyboard") != std::string::npos && text.find("radio needs setup (F8)") != std::string::npos &&
				  text.find("AUX2") == std::string::npos,
			std::format("input: overlay text names the source and asks for setup ('{}')", text));
		raw.source = FPV_INPUT_SOURCE_RADIO;
		raw.needs_setup = 0;
		std::snprintf(raw.device_name, sizeof(raw.device_name), "%s", "EdgeTX RM TX16S Joystick");
		const auto radio = I::From(raw);
		Check(radio != status && I::Text(radio).find("radio 'EdgeTX RM TX16S Joystick'") != std::string::npos &&
				  I::Text(radio).find("AUX2 switch") != std::string::npos && I::Text(radio).find("setup") == std::string::npos,
			"input: a radio source shows its device and that its AUX2 switch selects the mode");

		raw.source = FPV_INPUT_SOURCE_RADIO;
		std::snprintf(raw.device_name, sizeof(raw.device_name), "%s", "radio disconnected");
		const auto lost = I::From(raw);
		Check(I::RadioLost(lost) && !I::RadioLost(radio) && I::Text(lost).find("failsafe until disarm") != std::string::npos,
			"input: a lost radio shows failsafe until disarm in the overlay");
		Check(I::KeyboardTookOver(FPV_INPUT_SOURCE_GAMEPAD, FPV_INPUT_SOURCE_KEYBOARD) &&
				  I::KeyboardTookOver(FPV_INPUT_SOURCE_HOST, FPV_INPUT_SOURCE_KEYBOARD) &&
				  !I::KeyboardTookOver(FPV_INPUT_SOURCE_KEYBOARD, FPV_INPUT_SOURCE_KEYBOARD) &&
				  !I::KeyboardTookOver(FPV_INPUT_SOURCE_NONE, FPV_INPUT_SOURCE_KEYBOARD) &&
				  !I::KeyboardTookOver(FPV_INPUT_SOURCE_KEYBOARD, FPV_INPUT_SOURCE_GAMEPAD),
			"input: only a change from a device to the keyboard is a keyboard takeover");

		// GamepadControls' logic with a fake mapping array.
		using Gate = fpvcore::GamepadGate<std::vector<int>>;
		Gate             gate;
		std::vector<int> live{ 1, 2, 3 };
		Check(gate.Restore(&live) == Gate::Result::kNothing && live.size() == 3, "gamepad gate: restore before suppress does nothing");
		Check(gate.Suppress(&live) == Gate::Result::kDone && live.empty() && gate.Saved().size() == 3 && gate.IsSuppressed(),
			"gamepad gate: suppress empties the live mappings and keeps them");
		Check(gate.Suppress(&live) == Gate::Result::kNothing && gate.Saved().size() == 3, "gamepad gate: a second suppress does nothing");
		Check(gate.Restore(&live) == Gate::Result::kDone && live == std::vector<int>{ 1, 2, 3 } && !gate.IsSuppressed() && gate.Saved().empty(),
			"gamepad gate: restore puts the same mappings back");
		Check(gate.Restore(&live) == Gate::Result::kNothing && live.size() == 3, "gamepad gate: a second restore does nothing");
		gate.Suppress(&live);
		live = { 7 };  // the game loaded its control map again
		Check(gate.Restore(&live) == Gate::Result::kGameRebuilt && live == std::vector<int>{ 7 } && gate.Saved().empty(),
			"gamepad gate: mappings rebuilt by the game stay, the old ones are dropped");
		Check(gate.Suppress(nullptr) == Gate::Result::kNoContext && !gate.IsSuppressed(), "gamepad gate: no context, nothing suppressed");
		gate.Suppress(&live);
		Check(gate.Restore(nullptr) == Gate::Result::kNoContext && !gate.IsSuppressed(), "gamepad gate: no context at restore drops the saved array");

	}

	void RunFlightModeLogic()
	{
		namespace FM = fpvcore::FlightMode;
		using FM::Mode;
		Check(FM::Parse("acro") == Mode::kAcro && FM::Parse(" ANGLE ") == Mode::kAngle && FM::Parse("Horizon") == Mode::kHorizon &&
				  !FM::Parse("rate") && !FM::Parse("") && !FM::Parse("3d"),
			"flight mode: names parse in any case; unknown names do not");
		Check(FM::Next(Mode::kAcro) == Mode::kAngle && FM::Next(Mode::kAngle) == Mode::kHorizon && FM::Next(Mode::kHorizon) == Mode::kAcro,
			"flight mode: the mode key cycles ACRO -> ANGLE -> HORIZON -> ACRO");
		Check(FM::FromFlags(0) == Mode::kAcro && FM::FromFlags(FPV_DRONE_MODE_ANGLE | FPV_DRONE_ARMED) == Mode::kAngle &&
				  FM::FromFlags(FPV_DRONE_MODE_HORIZON) == Mode::kHorizon,
			"flight mode: fpv_frame.flags give the mode (no ANGLE or HORIZON = ACRO)");
		Check(FM::kFlagAngle == FPV_DRONE_MODE_ANGLE && FM::kFlagHorizon == FPV_DRONE_MODE_HORIZON, "flight mode: flag bits match libfpv.h");
		// The output of the CLI command `aux` after libfpv's first-run setup.
		constexpr std::string_view aux = "# aux\r\naux 0 0 0 1700 2100 0 0\r\naux 1 1 1 1700 2100 0 0\r\naux 2 13 2 1700 2100 0 0\r\n"
										 "aux 3 35 3 1700 2100 0 0\r\naux 4 0 0 900 900 0 0\r\n";
		const auto slot = FM::FindSlot(aux);
		Check(slot && slot->index == 1 && slot->box == 1 && slot->channel == 1, "flight mode: the ANGLE slot on AUX2 is found");
		Check(slot && FM::Command(*slot, Mode::kAcro) == "aux 1 1 1 900 900 0 0" && FM::Command(*slot, Mode::kAngle) == "aux 1 1 1 1700 2100 0 0" &&
				  FM::Command(*slot, Mode::kHorizon) == "aux 1 2 1 1700 2100 0 0",
			"flight mode: ACRO disables the AUX2 range, ANGLE and HORIZON put their box on AUX2 high");
		const auto again = FM::FindSlot("aux 0 0 0 1700 2100 0 0\naux 1 1 1 900 900 0 0\n");
		Check(again && again->index == 1, "flight mode: the slot is found again after ACRO");
		Check(!FM::FindSlot("aux 0 0 0 1700 2100 0 0\naux 1 1 2 1700 2100 0 0\n"), "flight mode: no slot when ANGLE is on another channel");
		// The original slot is written back exactly (a pilot's own range and logic).
		const FM::AuxSlot custom{ 3, 2, 1, 1300, 1700, 1, 0 };
		Check(FM::Line(custom) == "aux 3 2 1 1300 1700 1 0" && FM::ParseLine(FM::Line(custom)) == custom,
			"flight mode: Line writes a slot exactly, ParseLine reads it back");
		Check(FM::FindIndex(aux, 2) == FM::AuxSlot{ 2, 13, 2, 1700, 2100, 0, 0 } && !FM::FindIndex(aux, 9), "flight mode: FindIndex finds a slot by index");
		Check(FM::Command(custom, Mode::kAcro) == "aux 3 1 1 900 900 1 0", "flight mode: a mode change keeps the slot's logic and link");
		// Betaflight reports a bad command in the text only (seen from libfpv 1.1.3).
		Check(FM::CliFailed("###ERROR IN aux: INDEX NOT BETWEEN 0 AND 19###") && FM::CliFailed("ERR_CMD_NA: foo") &&
				  FM::CliFailed("# refused: bl: not available in the simulator") && !FM::CliFailed("aux 1 1 1 900 900 0 0\r\n"),
			"flight mode: CLI error text is a failure, an echoed command is not");
	}

	void RunExitTasks()
	{
		using Dispatch = fpvcore::ExitTaskDispatch;
		using Result = Dispatch::Result;
		// A fake AddTask boundary invokes the actual runtime policy and KeyGate.
		// This does not assert the game's scheduling/thread guarantees.
		struct Fixture
		{
			Dispatch dispatch;
			fpvcore::KeyGate keys{ kDik };
			std::recursive_mutex state;
			std::vector<Dispatch::Ticket> queue;
			bool flying{ true }, controls{ true }, legacyToggle{ false };
			int exits{ 0 }, releases{ 0 };
			double now{ 1.0 };

			void Input(std::uint32_t scan, bool down, bool fresh, bool paused = false)
			{
				const std::scoped_lock lock(state);
				now += 0.01;
				std::ignore = keys.OnEvent(scan, down, fresh, now, flying && !paused && !dispatch.ExitRequested());
				if (scan == 199 && down && fresh && !paused) {
					const auto action = dispatch.Home(flying, controls);
					legacyToggle = action == Dispatch::HomeAction::kStart;
				}
				if (const auto ticket = dispatch.Request(!down || fresh, !flying && controls)) {
					queue.push_back(*ticket);
				}
			}
			void Exit()
			{
				legacyToggle = false;
				if (flying) {
					++exits;
					flying = false;
					std::ignore = keys.ReleaseAll();
				}
				dispatch.EndFlight();
			}
			void Release()
			{
				if (!flying && controls && !keys.AnyHeld(now)) {
					controls = false;
					++releases;
				}
			}
			Result Drain(bool main)
			{
				const std::scoped_lock lock(state);
				const auto ticket = queue.front();
				queue.erase(queue.begin());
				return dispatch.Run(ticket, main, [&] { Exit(); }, [&] { Release(); });
			}
		};

		Fixture held;
		held.legacyToggle = true;  // Stale legacy toggle must not survive Home exit intent.
		held.Input(0x11, true, true);
		held.Input(199, true, true);
		held.Input(199, true, true);  // Even duplicate fresh Home is exit, never toggle back.
		for (int i = 0; i < 200; ++i) {
			held.Input(0x11, true, false);
		}
		Check(held.queue.size() == 1 && held.dispatch.ExitRequested() && !held.legacyToggle && held.exits == 0,
			"exit tasks: worker input records sticky exit, coalesces requests and never restores directly or queues held frames");
		Check(held.Drain(true) == Result::kServiced && held.exits == 1 && !held.flying && held.controls && held.queue.empty(),
			"exit tasks: one main callback exits once, preserves held-key controls, and never self-requeues");
		held.Input(199, false, false);
		Check(held.Drain(true) == Result::kServiced && held.controls && held.releases == 0,
			"exit tasks: Home up with W held cannot return gameplay controls");
		held.Input(0x11, false, false);
		Check(held.Drain(true) == Result::kServiced && !held.controls && held.releases == 1,
			"exit tasks: final W up requests main-thread control restoration after exit");

		Fixture before;
		before.Input(199, true, true);
		before.Input(199, false, false);
		Check(before.queue.size() == 1 && before.Drain(true) == Result::kServiced && before.exits == 1 && before.releases == 1,
			"exit tasks: final key-up before a queued callback is included in its release check");

		Fixture refused;
		refused.Input(199, true, true);
		Check(refused.Drain(false) == Result::kWrongThread && refused.flying && refused.controls && refused.exits == 0 &&
			refused.releases == 0 && refused.dispatch.ExitRequested() && !refused.dispatch.Pending() && refused.queue.empty(),
			"exit tasks: wrong/missing Main refuses engine work, retains intent and does not enqueue a retry");
		refused.Input(199, true, false);
		Check(refused.queue.empty(), "exit tasks: held repeat cannot retry a refused dispatch");
		refused.Input(199, false, false);
		Check(refused.queue.size() == 1 && refused.Drain(true) == Result::kServiced && refused.exits == 1 && refused.releases == 1,
			"exit tasks: a later producer release retries wrong-thread refusal on main");

		Fixture stale;
		stale.Input(199, true, true);
		const auto old = stale.queue.front();
		stale.dispatch.Invalidate();  // Load/new game/Shutdown invalidates captured session values.
		stale.dispatch.Invalidate();  // Successful entry into a subsequent flight.
		stale.Input(199, true, true);
		stale.Input(199, false, false);
		const auto newer = stale.dispatch.Pending();
		Check(stale.queue.size() == 2 && newer && *newer != old && stale.Drain(true) == Result::kStale &&
			stale.dispatch.Pending() == newer && stale.flying && stale.exits == 0,
			"exit tasks: old queue -> new session Home/up -> old callback cannot act or clear the new ticket");
		Check(stale.Drain(true) == Result::kServiced && stale.exits == 1 && stale.releases == 1 && !stale.dispatch.Pending(),
			"exit tasks: new callback exits/releases once without needing another input after stale retirement");
		Check(stale.dispatch.Run(old, true, [&] { stale.Exit(); }, [&] { stale.Release(); }) == Result::kStale && stale.exits == 1,
			"exit tasks: duplicate or retired tickets cannot execute again");

		Dispatch reentrant;
		std::ignore = reentrant.Home(true, true);
		const auto reentrantOld = *reentrant.Request(true, false);
		std::optional<Dispatch::Ticket> replacement;
		int oldReleases = 0;
		Check(reentrant.Run(reentrantOld, true, [&] {
			reentrant.Invalidate();
			std::ignore = reentrant.Home(true, true);
			replacement = reentrant.Request(true, false);
		}, [&] { ++oldReleases; }) == Result::kSessionChanged && reentrant.Pending() == replacement && replacement && oldReleases == 0,
			"exit tasks: reentrant lifecycle during exit preserves the new ticket and skips old release work");
		Check(reentrant.Run(*replacement, true, [] {}, [&] {
			reentrant.Invalidate();
			std::ignore = reentrant.Home(true, true);
			replacement = reentrant.Request(true, false);
		}) == Result::kSessionChanged && reentrant.Pending() == replacement && replacement,
			"exit tasks: reentrant lifecycle during release cannot let old completion clear a newer ticket");

		Fixture frame;
		frame.Input(199, true, true);
		frame.Exit();  // Existing verified-main frame driver wins before the queued task.
		frame.Input(199, false, false);
		Check(frame.Drain(true) == Result::kServiced && frame.exits == 1 && frame.releases == 1 && !frame.legacyToggle,
			"exit tasks: legacy driver can consume exit first; task still releases without re-entering or double exit");

		Fixture interleave;
		interleave.Input(199, true, true);
		Check(interleave.Drain(true) == Result::kServiced && interleave.controls, "exit tasks: prepare final release handoff");
		// Callback checks held, while a producer starts trying to take the same owner
		// lock. The producer must observe completed pending state after the callback.
		interleave.Input(0x11, true, true);
		const auto ticket = interleave.queue.front();
		interleave.queue.clear();
		std::atomic<bool> producerStarted{ false };
		std::thread producer;
		{
			const std::scoped_lock lock(interleave.state);
			const auto result = interleave.dispatch.Run(ticket, true, [&] { interleave.Exit(); }, [&] {
				interleave.Release();  // Both Home and W remain held here.
				producer = std::thread([&] {
					producerStarted = true;
					interleave.Input(199, false, false);
					interleave.Input(0x11, false, false);
				});
				while (!producerStarted.load()) {
					std::this_thread::yield();
				}
			});
			Check(result == Result::kServiced && !interleave.dispatch.Pending() && interleave.controls,
				"exit tasks: pending completion remains under the release-check owner lock");
		}
		producer.join();
		Check(interleave.queue.size() == 1 && interleave.Drain(true) == Result::kServiced && interleave.releases == 1,
			"exit tasks: producer after completion requests another task; final key-up cannot be lost");

		Fixture start;
		start.flying = false;
		start.controls = false;
		start.Input(199, true, true, true);
		Check(!start.legacyToggle && start.queue.empty(), "exit tasks: paused Home is not a plugin action");
		start.Input(199, true, true);
		Check(start.legacyToggle && start.queue.empty() && !start.dispatch.ExitRequested(),
			"exit tasks: initial Home remains a legacy-driver entry request, never starts from a task");
	}

	void RunCameraBasis()
	{
		// Level, looking north: forward +Y, up +Z, right +X (east).
		const auto north = M::CameraRotation({ 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }, M::kGamebryoCameraColumns);
		Check(north && Near(north->Column(0), { 0.0f, 1.0f, 0.0f }, 1e-6f) && Near(north->Column(1), { 0.0f, 0.0f, 1.0f }, 1e-6f) &&
				  Near(north->Column(2), { 1.0f, 0.0f, 0.0f }, 1e-6f),
			"level north: NiCamera columns = forward +Y, up +Z, right +X");
		// NiMatrix3 layout m[row][column]: column 0 of the matrix is m[0][0], m[1][0], m[2][0].
		Check(north && north->m[0][0] == 0.0f && north->m[1][0] == 1.0f && north->m[2][0] == 0.0f && north->m[0][2] == 1.0f,
			"NiMatrix3 layout: the view direction is in m[row][0]");
		// A vector in camera space (1, 0, 0) = the view direction goes to the world forward.
		Check(north && Near(M::Mul(*north, C::Vec3{ 1.0f, 0.0f, 0.0f }), { 0.0f, 1.0f, 0.0f }, 1e-6f), "M * (1, 0, 0) = view direction");

		const M::CameraColumns other{ 2, 0, 1 };
		const auto             swapped = M::CameraRotation({ 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }, other);
		Check(swapped && Near(swapped->Column(2), { 0.0f, 1.0f, 0.0f }, 1e-6f) && Near(swapped->Column(0), { 0.0f, 0.0f, 1.0f }, 1e-6f) &&
				  Near(swapped->Column(1), { 1.0f, 0.0f, 0.0f }, 1e-6f),
			"camera columns: another game's column layout puts forward, up and right in its columns");

		// Roll: a right bank of 30 degrees looking north.
		const float   r30 = M::Radians(30.0f);
		const C::Vec3 bankUp{ std::sin(r30), 0.0f, std::cos(r30) };
		const auto    bank = M::CameraRotation({ 0.0f, 1.0f, 0.0f }, bankUp, M::kGamebryoCameraColumns);
		Check(bank && Near(bank->Column(1), bankUp, 1e-5f) && Near(M::RollDegrees(bank->Column(1), bank->Column(2)), 30.0f, 1e-3f),
			"roll is kept: right bank 30 deg -> up tilts east, RollDegrees = 30");

		// Every attitude: the matrix is a rotation and keeps forward and up, also inverted and knife-edge.
		bool all = true;
		for (int yaw = -180; yaw < 180; yaw += 30) {
			for (int pitch = -180; pitch <= 180; pitch += 30) {
				for (int roll = -180; roll < 180; roll += 45) {
					const auto q = M::Mul(AxisAngle({ 0.0f, 0.0f, 1.0f }, M::Radians(static_cast<float>(yaw))),
						M::Mul(AxisAngle({ 1.0f, 0.0f, 0.0f }, M::Radians(static_cast<float>(pitch))),
							AxisAngle({ 0.0f, 1.0f, 0.0f }, M::Radians(static_cast<float>(roll)))));
					const C::Vec3 f = M::Mul(q, C::Vec3{ 0.0f, 1.0f, 0.0f });
					const C::Vec3 u = M::Mul(q, C::Vec3{ 0.0f, 0.0f, 1.0f });
					const C::Vec3 r = M::Mul(q, C::Vec3{ 1.0f, 0.0f, 0.0f });
					const auto    m = M::CameraRotation(f, u, M::kGamebryoCameraColumns);
					const bool    ok = m && Orthonormal(*m) && Near(m->Column(0), f, 1e-4f) && Near(m->Column(1), u, 1e-4f) && Near(m->Column(2), r, 1e-4f);
					if (!ok) {
						Check(false, std::format("attitude yaw {} pitch {} roll {}", yaw, pitch, roll));
						all = false;
					}
				}
			}
		}
		Check(all, "every yaw, pitch and roll (inverted and knife-edge too): an orthonormal right-handed matrix with columns forward, up, right");
		Check(!M::CameraRotation({ 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }, M::kGamebryoCameraColumns) &&
				  !M::CameraRotation({ 0.0f, 0.0f, 1.0f }, { 0.0f, 0.0f, 2.0f }, M::kGamebryoCameraColumns),
			"a zero forward, or up parallel to forward, gives no matrix");
		// A slightly skewed up (float noise from libfpv) is made orthogonal.
		const auto skew = M::CameraRotation({ 0.0f, 1.0f, 0.0f }, { 0.0f, 0.01f, 1.0f }, M::kGamebryoCameraColumns);
		Check(skew && Orthonormal(*skew) && Near(skew->Column(0), { 0.0f, 1.0f, 0.0f }, 1e-6f), "a skewed up is made orthogonal to forward");

		// The camera root: the NiCamera sits below the root with a fixed local rotation L. The
		// root rotation from RootRotationFor gives the NiCamera exactly the wanted rotation.
		const auto L = M::Mul(AxisAngle({ 0.0f, 0.0f, 1.0f }, M::Radians(90.0f)), AxisAngle({ 1.0f, 0.0f, 0.0f }, M::Radians(-90.0f)));
		const auto want = M::CameraRotation({ 0.3f, 0.8f, 0.52f }, { -0.1f, -0.5f, 0.86f }, M::kGamebryoCameraColumns);
		Check(want.has_value(), "test camera basis is valid");
		if (want) {
			const auto root = M::RootRotationFor(*want, L);
			Check(Orthonormal(root) && Near(M::Mul(root, L), *want, 1e-5f), "camera root rotation: root * local = the wanted NiCamera rotation");
			Check(Near(M::RootRotationFor(*want, M::Mat3{}), *want, 1e-6f), "with an identity local rotation the root gets the camera rotation");

			// Non-finite values (docs/fpv-flight.md, "Non-finite camera values").
			M::Mat3 nanRot = L;
			nanRot.m[1][2] = NAN;
			M::Mat3 scaled = L;
			scaled.m[0][0] = 2.0f;
			Check(M::IsRotation(L) && !M::IsRotation(nanRot) && !M::IsRotation(scaled), "IsRotation: a rotation yes, NaN or a scaled axis no");
			Check(Near(M::RotationAngleDegrees(L, L), 0.0f, 1e-3f) &&
					  Near(M::RotationAngleDegrees(L, M::Mul(L, AxisAngle({ 0.0f, 1.0f, 0.0f }, M::Radians(35.0f)))), 35.0f, 1e-2f) &&
					  Near(M::RotationAngleDegrees(M::Mat3{}, AxisAngle({ 0.0f, 0.0f, 1.0f }, M::Radians(170.0f))), 170.0f, 1e-2f),
				"RotationAngleDegrees: 0 for the same rotation, the angle of the rotation between two others");

			M::RelationGuard        guard;
			const M::CameraRelation good{ L, { 0.0f, 5.0f, 0.0f } };
			const M::CameraRelation badRot{ nanRot, { 0.0f, 5.0f, 0.0f } };
			const M::CameraRelation badPos{ L, { NAN, 0.0f, 0.0f } };
			Check(!guard.Use(badRot), "relation guard: no good relation yet gives nothing");
			const auto first = guard.Use(good);
			Check(first && Near(first->rotate, L, 0.0f), "relation guard: a good live relation is used");
			const auto kept = guard.Use(badRot);
			const auto kept2 = guard.Use(badPos);
			Check(kept && kept2 && Near(kept->rotate, L, 0.0f) && kept2->offset.y == 5.0f, "relation guard: a NaN live relation gives the last good one");
			guard.Reset();
			Check(!guard.Use(badPos), "relation guard: Reset forgets the last good relation");

			const C::Vec3 pos{ 100.0f, 200.0f, 300.0f };
			const auto    place = M::PlaceRoot(*want, pos, good, 1.0f);
			Check(place.has_value(), "PlaceRoot: finite input gives a placement");
			if (place) {
				// Camera world = root * relation: rotation root * L, position root.t + root.R * offset.
				const auto camOff = M::Mul(place->rotate, good.offset);
				const C::Vec3 camPos{ place->translate.x + camOff.x, place->translate.y + camOff.y, place->translate.z + camOff.z };
				Check(Near(M::Mul(place->rotate, L), *want, 1e-5f) && Near(camPos, pos, 1e-3f), "PlaceRoot: the NiCamera gets the wanted world pose");
			}
			Check(!M::PlaceRoot(*want, { NAN, 0.0f, 0.0f }, good, 1.0f) && !M::PlaceRoot(*want, pos, good, 0.0f) &&
					  !M::PlaceRoot(*want, pos, badPos, 1.0f) && !M::PlaceRoot(nanRot, pos, good, 1.0f),
				"PlaceRoot: a NaN position, a zero scale, a NaN offset or a NaN rotation gives nothing");
		}
	}

	void RunKeys()
	{
		using fpvcore::KeyGate;
		Check(kDik.Flight(0x11) == 'W' && kDik.Flight(0x1F) == 'S' && kDik.Flight(0x1E) == 'A' && kDik.Flight(0x20) == 'D',
			"W S A D -> libfpv 'W' 'S' 'A' 'D' (scan codes, physical positions)");
		Check(kDik.Flight(0xC8) == FPV_KEY_UP && kDik.Flight(0xD0) == FPV_KEY_DOWN && kDik.Flight(0xCB) == FPV_KEY_LEFT &&
				  kDik.Flight(0xCD) == FPV_KEY_RIGHT,
			"arrow keys -> FPV_KEY_UP DOWN LEFT RIGHT");
		Check(kDik.Flight(0x1C) == FPV_KEY_ENTER && kDik.Flight(0x14) == 'T' && kDik.Flight(0x30) == 'B',
			"Enter, T, B -> arm, turtle, beeper");
		Check(kDik.Flight(0x01) == 0 && kDik.Flight(199) == 0 && kDik.Flight(19) == 0 && kDik.Flight(0x29) == 0,
			"Esc, Home, R and the console key do not go to libfpv");
		Check(kDik.Flight(0x42) == FPV_KEY_F8 && kDik.Flight(0x3B) == FPV_KEY_F1 && kDik.Flight(0x44) == FPV_KEY_F10 &&
				  kDik.Flight(0x57) == FPV_KEY_F11 && kDik.Flight(0x58) == FPV_KEY_F12,
			"F1..F12 go to libfpv: F8 (or the key the player chose) toggles the overlay");

		using E = KeyGate::Edge;
		{
			KeyGate    g{ kDik };
			const auto down = g.OnEvent(0x11, true, true, 0.0, true);
			Check(down && *down == E{ 'W', true }, "a fresh press during the flight goes down in libfpv");
			Check(!g.OnEvent(0x11, true, false, 0.016, true), "held events send nothing more");
			const auto up = g.OnEvent(0x11, false, false, 0.032, true);
			Check(up && *up == E{ 'W', false }, "the release goes up in libfpv");
			Check(!g.OnEvent(0x11, false, false, 0.048, true), "a second release sends nothing");
		}
		{
			// Baseline: W is held when the flight starts. It does not go down until a new press.
			KeyGate g{ kDik };
			Check(!g.OnEvent(0x11, true, true, 0.0, false), "a press before the flight does not go to libfpv");
			Check(!g.OnEvent(0x11, true, false, 0.016, true), "a key held into the flight is the baseline, not a press");
			Check(!g.OnEvent(0x11, false, false, 0.032, true), "its release sends nothing (it never went down)");
			const auto again = g.OnEvent(0x11, true, true, 0.1, true);
			Check(again && again->down, "the next fresh press goes down");
		}
		{
			// A pause: the keys go up in libfpv; a key still held after the pause is a baseline.
			KeyGate g{ kDik };
			std::ignore = g.OnEvent(0x1C, true, true, 0.0, true);
			std::ignore = g.OnEvent(0xC8, true, true, 0.0, true);
			auto all = g.ReleaseAll();
			std::sort(all.begin(), all.end(), [](const E& a, const E& b) { return a.fpvKey < b.fpvKey; });
			Check(all.size() == 2 && all[0] == E{ FPV_KEY_ENTER, false } && all[1] == E{ FPV_KEY_UP, false }, "ReleaseAll lifts every forwarded key");
			Check(g.ReleaseAll().empty(), "ReleaseAll a second time lifts nothing");
			Check(!g.OnEvent(0xC8, true, false, 0.5, true), "after the pause, a still held key is a baseline");
			Check(!g.OnEvent(0x11, true, true, 0.5, false), "a fresh press in a pause does not go down");
		}
		{
			// The release rule: the controls come back only when no key is held.
			KeyGate g{ kDik };
			std::ignore = g.OnEvent(199, true, true, 0.0, false);  // the fly key
			Check(g.AnyHeld(0.0), "a held key (the fly key) counts as held");
			std::ignore = g.OnEvent(199, true, false, 0.3, false);
			Check(g.AnyHeld(0.4), "held while it sends held events");
			std::ignore = g.OnEvent(199, false, false, 0.45, false);
			Check(!g.AnyHeld(0.45), "released: no key is held, the game can get its controls back");
			std::ignore = g.OnEvent(0x11, true, true, 1.0, true);
			Check(g.AnyHeld(1.0 + KeyGate::kStaleSeconds) && !g.AnyHeld(1.01 + KeyGate::kStaleSeconds),
				"a key with no event for kStaleSeconds counts as released (focus lost)");
			Check(g.IsForwarded(0x11), "W is down in libfpv");
			Check(g.ReleaseStale(1.2).empty(), "a key with a recent event is not stale");
			const auto stale = g.ReleaseStale(1.6);
			Check(stale.size() == 1 && stale[0] == E{ 'W', false } && !g.IsForwarded(0x11), "a stale forwarded key goes up in libfpv");
		}
		{
			KeyGate g{ kDik };
			Check(!g.AnyHeld(0.0) && g.ReleaseAll().empty(), "a new gate holds nothing");
			Check(!g.OnEvent(300, true, true, 0.0, true), "an out-of-range scan code is ignored");
		}
		{
			// The gate uses the consumer's table: another game's code for W.
			fpvcore::KeyMap other;
			other.flight[0x57] = 'W';
			KeyGate    g{ other };
			const auto down = g.OnEvent(0x57, true, true, 0.0, true);
			Check(down && *down == E{ 'W', true } && g.FpvKeyOf(0x57) == 'W' && g.FpvKeyOf(0x11) == 0 && g.FpvKeyOf(300) == 0,
				"the gate maps the codes of the KeyMap it was given, and nothing else");
		}
	}

	// The scan-code mapping of SkyrimFPV (KeyGate::FpvKeyOf and Overlay::OverlayKeyOf), as it was
	// before the extraction. KeyMaps::DirectInputScanCodes() must give the same key for every code.
	[[nodiscard]] int ReferenceFlightKey(std::uint32_t a_scanCode)
	{
		if (a_scanCode >= 0x3B && a_scanCode <= 0x44) {
			return FPV_KEY_F1 + static_cast<int>(a_scanCode - 0x3B);
		}
		switch (a_scanCode) {
		case 0x57: return FPV_KEY_F11;
		case 0x58: return FPV_KEY_F12;
		case 0x11: return 'W';
		case 0x1F: return 'S';
		case 0x1E: return 'A';
		case 0x20: return 'D';
		case 0x14: return 'T';
		case 0x30: return 'B';
		case 0x1C: return FPV_KEY_ENTER;
		case 0xC8: return FPV_KEY_UP;
		case 0xD0: return FPV_KEY_DOWN;
		case 0xCB: return FPV_KEY_LEFT;
		case 0xCD: return FPV_KEY_RIGHT;
		default: return 0;
		}
	}

	[[nodiscard]] int ReferenceOverlayKey(std::uint32_t a_scanCode)
	{
		constexpr std::array<std::pair<std::uint32_t, char>, 26> kLetters{ {
			{ 0x10, 'Q' }, { 0x11, 'W' }, { 0x12, 'E' }, { 0x13, 'R' }, { 0x14, 'T' }, { 0x15, 'Y' }, { 0x16, 'U' },
			{ 0x17, 'I' }, { 0x18, 'O' }, { 0x19, 'P' }, { 0x1E, 'A' }, { 0x1F, 'S' }, { 0x20, 'D' }, { 0x21, 'F' },
			{ 0x22, 'G' }, { 0x23, 'H' }, { 0x24, 'J' }, { 0x25, 'K' }, { 0x26, 'L' }, { 0x2C, 'Z' }, { 0x2D, 'X' },
			{ 0x2E, 'C' }, { 0x2F, 'V' }, { 0x30, 'B' }, { 0x31, 'N' }, { 0x32, 'M' },
		} };
		for (const auto& [code, letter] : kLetters) {
			if (code == a_scanCode) {
				return letter;
			}
		}
		if (a_scanCode >= 0x02 && a_scanCode <= 0x0A) {
			return '1' + static_cast<int>(a_scanCode - 0x02);
		}
		if (a_scanCode >= 0x3B && a_scanCode <= 0x44) {
			return FPV_KEY_F1 + static_cast<int>(a_scanCode - 0x3B);
		}
		switch (a_scanCode) {
		case 0x0B: return '0';
		case 0x01: return FPV_KEY_ESCAPE;
		case 0x0F: return FPV_KEY_TAB;
		case 0x1C:
		case 0x9C: return FPV_KEY_ENTER;
		case 0x39: return FPV_KEY_SPACE;
		case 0x0E: return FPV_KEY_BACKSPACE;
		case 0xC8: return FPV_KEY_UP;
		case 0xD0: return FPV_KEY_DOWN;
		case 0xCB: return FPV_KEY_LEFT;
		case 0xCD: return FPV_KEY_RIGHT;
		case 0xC9: return FPV_KEY_PAGE_UP;
		case 0xD1: return FPV_KEY_PAGE_DOWN;
		case 0xC7: return FPV_KEY_HOME;
		case 0xCF: return FPV_KEY_END;
		case 0xD2: return FPV_KEY_INSERT;
		case 0xD3: return FPV_KEY_DELETE;
		case 0x2A: return FPV_KEY_LSHIFT;
		case 0x36: return FPV_KEY_RSHIFT;
		case 0x1D: return FPV_KEY_LCTRL;
		case 0x9D: return FPV_KEY_RCTRL;
		case 0x38: return FPV_KEY_LALT;
		case 0xB8: return FPV_KEY_RALT;
		case 0x57: return FPV_KEY_F11;
		case 0x58: return FPV_KEY_F12;
		default: return 0;
		}
	}

	void RunKeyMap()
	{
		int flightDiff = 0;
		int overlayDiff = 0;
		for (std::uint32_t code = 0; code < 300; ++code) {
			flightDiff += kDik.Flight(code) != ReferenceFlightKey(code) ? 1 : 0;
			overlayDiff += kDik.Overlay(code) != ReferenceOverlayKey(code) ? 1 : 0;
		}
		Check(flightDiff == 0, std::format("key map: the DirectInput flight table is SkyrimFPV's mapping for codes 0..299 ({} differences)", flightDiff));
		Check(overlayDiff == 0, std::format("key map: the DirectInput overlay table is SkyrimFPV's mapping for codes 0..299 ({} differences)", overlayDiff));
		const fpvcore::KeyMap empty;
		Check(empty.Flight(0x11) == 0 && empty.Overlay(0x01) == 0, "key map: an empty KeyMap has no keys (the core knows no key codes)");
	}

	int RunFlight()
	{
		RunFov();
		RunDt();
		RunFrameDriver();
		RunExitTasks();
		RunFlightModeLogic();
		RunInputSourceLogic();
		RunCameraBasis();
		RunKeyMap();
		RunKeys();
		return g_failures == 0 ? 0 : 1;
	}

	// ---- overlay (no DLL) ---------------------------------------------------------

	namespace O = fpvcore::Overlay;

	void RunOverlayDrawData()
	{
		O::DrawSnapshot snap;
		O::CopyDrawData(nullptr, snap);
		Check(snap.Empty() && snap.lists.empty(), "draw data: nullptr gives an empty snapshot (nothing to draw)");

		// Two lists. The second list has one good command and two malformed ones.
		const fpv_draw_vertex v[4]{ { { 0, 0 }, { 0, 0 }, 0xFFFFFFFFu }, { { 10, 0 }, { 1, 0 }, 0xFF0000FFu },
			{ { 10, 10 }, { 1, 1 }, 0xFF00FF00u }, { { 0, 10 }, { 0, 1 }, 0xFFFF0000u } };
		const std::uint32_t idx[6]{ 0, 1, 2, 0, 2, 3 };
		const fpv_draw_cmd  good{ { 0, 0, 100, 100 }, FPV_TEXTURE_OVERLAY_FONT, 0, 6, 0 };
		const fpv_draw_cmd  outside{ { 0, 0, 100, 100 }, FPV_TEXTURE_OVERLAY_FONT, 3, 6, 0 };  // indices 3..8 of 6
		const fpv_draw_cmd  noClip{ { 50, 50, 50, 60 }, FPV_TEXTURE_OVERLAY_FONT, 0, 3, 0 };
		const fpv_draw_cmd  osd{ { 0, 0, 100, 100 }, FPV_TEXTURE_OSD_FONT, 0, 3, 1 };
		const fpv_draw_cmd  cmds2[3]{ outside, osd, noClip };
		fpv_draw_list       lists[2]{ { v, 4, idx, 6, &good, 1 }, { v, 4, idx, 6, cmds2, 3 } };
		fpv_draw_data       data{ { 1920.0f, 1080.0f }, 2, lists, 8, 12 };
		O::CopyDrawData(&data, snap);
		Check(snap.lists.size() == 2 && snap.commandCount == 2 && snap.droppedCommands == 2,
			std::format("draw data: 2 lists, 2 good commands, 2 malformed dropped (got {} lists, {} commands, {} dropped)", snap.lists.size(),
				snap.commandCount, snap.droppedCommands));
		Check(snap.vertexCount == 8 && snap.indexCount == 12 && snap.displayWidth == 1920.0f && snap.displayHeight == 1080.0f,
			"draw data: vertex, index counts and display size are copied");
		Check(snap.lists[1].commands.size() == 1 && snap.lists[1].commands[0].texture_id == FPV_TEXTURE_OSD_FONT &&
				  snap.lists[1].commands[0].vertex_offset == 1,
			"draw data: a command keeps its texture id and vertex offset");
		Check(snap.lists[0].vertices[1].color == 0xFF0000FFu && snap.lists[0].indices[5] == 3, "draw data: vertices and indices are copied");
		// The copy does not point into libfpv's buffers: change the source after the copy.
		lists[0].command_count = 0;
		Check(snap.lists[0].commands.size() == 1, "draw data: the snapshot is a copy (libfpv may reuse its buffers)");
		const auto ids = O::TextureIds(snap);
		Check(ids.size() == 2 && ids[0] == FPV_TEXTURE_OVERLAY_FONT && ids[1] == FPV_TEXTURE_OSD_FONT, "draw data: texture ids without repeats");

		fpv_draw_data zero{ { 0.0f, 0.0f }, 2, lists, 8, 12 };
		O::CopyDrawData(&zero, snap);
		Check(snap.Empty(), "draw data: a zero display size gives an empty snapshot");
	}

	void RunOverlayTextures()
	{
		std::vector<std::uint8_t> pixels(4 * 4 * 4, 0x80);
		std::uint32_t             revision = 1;
		const auto                get = [&](std::uint64_t a_id, fpv_texture* a_out) {
			if (a_id != FPV_TEXTURE_OVERLAY_FONT) {
				return FPV_ERROR_INVALID_ARGUMENT;
			}
			*a_out = fpv_texture{ 4, 4, pixels.data(), revision };
			return FPV_OK;
		};
		O::DrawSnapshot snap;
		snap.lists.push_back({});
		snap.lists[0].commands.push_back({ { 0, 0, 1, 1 }, FPV_TEXTURE_OVERLAY_FONT, 0, 3, 0 });
		snap.lists[0].commands.push_back({ { 0, 0, 1, 1 }, FPV_TEXTURE_OSD_FONT, 0, 3, 0 });
		O::TextureCache cache;
		cache.Attach(snap, get);
		const auto first = snap.textures.empty() ? nullptr : snap.textures[0];
		Check(snap.textures.size() == 1 && first && first->rgba.size() == 64 && first->revision == 1 && cache.Copies() == 1,
			"textures: the font is copied once; a texture libfpv does not give is left out (drawn white)");
		cache.Attach(snap, get);
		Check(cache.Copies() == 1 && snap.textures[0] == first, "textures: the same revision is not copied again");
		revision = 2;
		pixels[0] = 0x11;
		cache.Attach(snap, get);
		Check(cache.Copies() == 2 && snap.textures[0]->revision == 2 && snap.textures[0]->rgba[0] == 0x11 && first->revision == 1,
			"textures: a new revision is copied; an older snapshot keeps its own copy");
		Check(snap.Texture(FPV_TEXTURE_OVERLAY_FONT) && !snap.Texture(FPV_TEXTURE_OSD_FONT), "textures: lookup by id");
	}

	void RunOverlaySnapshots()
	{
		O::SnapshotBuffer buffer;
		Check(!buffer.Latest(), "snapshots: nothing before the first publish");
		auto a = std::make_shared<O::DrawSnapshot>();
		a->commandCount = 1;
		buffer.Publish(a);
		const auto held = buffer.Latest();
		auto       b = std::make_shared<O::DrawSnapshot>();
		b->commandCount = 2;
		buffer.Publish(b);
		Check(held && held->commandCount == 1 && buffer.Latest()->commandCount == 2,
			"snapshots: latest wins; the render thread keeps drawing the one it took");
		buffer.Clear();
		Check(!buffer.Latest() && buffer.Serial() == 3, "snapshots: Clear removes the draw data");

		// One producer and one reader at the same time: the reader always sees a complete snapshot.
		std::atomic<bool> stop{ false };
		std::atomic<int>  torn{ 0 };
		std::thread       reader([&] {
			while (!stop) {
				if (const auto s = buffer.Latest(); s && s->vertexCount != s->commandCount * 3) {
					++torn;
				}
			}
		});
		for (std::uint32_t i = 1; i <= 20000; ++i) {
			auto s = std::make_shared<O::DrawSnapshot>();
			s->commandCount = i;
			s->vertexCount = i * 3;
			buffer.Publish(std::move(s));
		}
		stop = true;
		reader.join();
		Check(torn == 0, "snapshots: a producer and a render thread never see a half-written snapshot");
	}

	void RunOverlayStates()
	{
		O::StateMachine sm;
		auto            d = sm.Update({ true, false, false, false });
		Check(!d.render && !d.capture && !d.close, "state: not flying -> nothing drawn, no input taken");
		d = sm.Update({ true, false, false, true });
		Check(d.close && !d.render && !d.capture, "state: libfpv opened the overlay outside a flight -> it is closed");
		d = sm.Update({ true, true, false, false });
		Check(d.render && !d.capture && !d.close, "state: flying, overlay closed -> render (collision view), no input taken");
		d = sm.Update({ true, true, false, true });
		Check(d.render && d.capture && d.opened && !d.closed, "state: F8 opens the overlay -> render, take input, opened edge");
		d = sm.Update({ true, true, false, true });
		Check(d.capture && !d.opened, "state: the opened edge is sent once");
		d = sm.Update({ true, true, true, true });
		Check(d.close && !d.render && !d.capture && d.closed, "state: a game menu opens -> overlay closed, not drawn, input to the menu");
		d = sm.Update({ true, true, true, false });
		Check(!d.close && !d.render && !d.closed, "state: while the menu is open -> nothing");
		d = sm.Update({ true, true, false, false });
		Check(d.render && !d.capture && !d.opened, "state: the menu closes -> the overlay stays closed (F8 opens it again)");
		d = sm.Update({ true, true, false, true });
		d = sm.Update({ true, true, false, false });
		Check(d.closed && !d.close && !d.capture, "state: libfpv closed it (Esc or F8) -> closed edge, input back to the game");
		d = sm.Update({ true, true, false, true });
		d = sm.Update({ true, false, false, true });
		Check(d.close && d.closed && !d.render, "state: the flight ends (Home, load, death) with the overlay open -> closed");
		d = sm.Update({ false, false, false, false });
		Check(!d.close && !d.render && !d.capture, "state: libfpv not loaded -> nothing");
	}

	void RunOverlayInput()
	{
		using R = O::Route;
		{
			O::InputRouter r;
			auto           e = r.Button(0x01, true, true, true);  // Esc down, overlay open
			Check(e.route == R::kOverlay && e.edge, "input: Esc down with the overlay open goes to the overlay, not to the game");
			e = r.Button(0x01, false, false, false);  // the overlay closed on that Esc
			Check(e.route == R::kOverlay && e.edge, "input: its release also goes to the overlay (the game never sees that Esc)");
			e = r.Button(0x01, true, true, false);
			Check(e.route == R::kGame && !e.edge, "input: the next Esc with the overlay closed goes to the game (pause menu)");
		}
		{
			O::InputRouter r;
			auto           e = r.Button(0x11, true, true, false);  // W held for flight
			Check(e.route == R::kGame, "input: W down while the overlay is closed goes to the game side (the flight keys)");
			e = r.Button(0x11, true, false, true);  // the overlay opened, W is still held
			Check(e.route == R::kGame && !e.edge, "input: a key held from before the overlay stays with the game, no overlay edge");
			e = r.Button(0x11, false, false, true);
			Check(e.route == R::kGame, "input: its release goes to the game, so no key sticks there");
		}
		{
			O::InputRouter r;
			auto           e = r.Button(0x42, true, false, true);  // F8 already held when first seen
			Check(e.route == R::kOverlay && !e.edge, "input: a key held when the router first sees it is a baseline (no press)");
			e = r.Button(0x42, true, false, true);
			Check(e.route == R::kOverlay && !e.edge, "input: held repeats send no new edge");
			Check(r.OverlayHolds(0x42), "input: the overlay owns the key until it goes up");
			const auto held = r.Reset();
			Check(held.size() == 1 && held[0] == 0x42 && !r.OverlayHolds(0x42), "input: Reset returns the keys the overlay held");
			Check(r.AnyOverlayOwned(), "input: after Reset the key is still kept from the game");
			e = r.Button(0x42, false, false, false);
			Check(e.route == R::kOverlay && !e.edge && !r.AnyOverlayOwned(),
				"input: after Reset its release is dropped (libfpv got the up edge at Reset)");
		}
		{
			// Forced close (a game menu, the end of a flight) while the overlay owns a held key.
			O::InputRouter r;
			auto           e = r.Button(0x1E, true, true, true);
			Check(e.route == R::kOverlay && e.edge, "forced close: A goes down in the overlay");
			const auto held = r.Reset();
			Check(held.size() == 1 && held[0] == 0x1E, "forced close: Reset reports A for its libfpv up edge");
			bool repeatsKept = true;
			for (int i = 0; i < 5; ++i) {
				e = r.Button(0x1E, true, false, false);
				repeatsKept = repeatsKept && e.route == R::kOverlay && !e.edge;
			}
			Check(repeatsKept, "forced close: held repeats never reach the game as an ownerless held button");
			e = r.Button(0x1E, false, false, false);
			Check(e.route == R::kOverlay && !e.edge, "forced close: the release is dropped too");
			e = r.Button(0x1E, true, true, false);
			Check(e.route == R::kGame && !r.AnyOverlayOwned(), "forced close: the next press goes to the game");
		}
		{
			// A key held before F8: all its repeats and its release stay with the game.
			O::InputRouter r;
			auto           e = r.Button(0x11, true, true, false);
			bool           toGame = e.route == R::kGame;
			for (int i = 0; i < 5; ++i) {
				e = r.Button(0x11, true, false, true);  // the overlay is open now
				toGame = toGame && e.route == R::kGame && !e.edge;
			}
			e = r.Button(0x11, false, false, true);
			Check(toGame && e.route == R::kGame && !e.edge && !r.AnyOverlayOwned(),
				"held before F8: repeats and release go to the game, not to the overlay");
		}
		{
			O::InputRouter r;
			const auto     left = O::InputRouter::kMouseBase + 0;
			auto           e = r.Button(left, true, true, true);
			Check(e.route == R::kOverlay && e.edge, "input: a mouse click with the overlay open goes to the overlay");
			Check(O::InputRouter::Other(true) == R::kOverlay && O::InputRouter::Other(false) == R::kGame,
				"input: mouse moves, text and sticks go where the overlay capture says");
			e = r.Button(O::InputRouter::kSlots + 5, true, true, true);
			Check(e.route == R::kOverlay && !e.edge, "input: an unknown slot follows the capture and sends nothing");
		}
		Check(kDik.Overlay(0x01) == FPV_KEY_ESCAPE && kDik.Overlay(0x0F) == FPV_KEY_TAB && kDik.Overlay(0x0E) == FPV_KEY_BACKSPACE &&
				  kDik.Overlay(0x39) == FPV_KEY_SPACE && kDik.Overlay(0x1C) == FPV_KEY_ENTER && kDik.Overlay(0x9C) == FPV_KEY_ENTER,
			"overlay keys: Esc, Tab, Backspace, Space, Enter, keypad Enter");
		Check(kDik.Overlay(0x10) == 'Q' && kDik.Overlay(0x2C) == 'Z' && kDik.Overlay(0x32) == 'M' && kDik.Overlay(0x02) == '1' &&
				  kDik.Overlay(0x0B) == '0',
			"overlay keys: letters and digits by scan code (physical position)");
		Check(kDik.Overlay(0x42) == FPV_KEY_F8 && kDik.Overlay(0x58) == FPV_KEY_F12 && kDik.Overlay(0x1D) == FPV_KEY_LCTRL &&
				  kDik.Overlay(0xD3) == FPV_KEY_DELETE && kDik.Overlay(0xC7) == FPV_KEY_HOME && kDik.Overlay(0x29) == 0,
			"overlay keys: F8, F12, Ctrl, Delete, Home; the console key is not an overlay key");

		O::TextDecoder text;
		Check(text.Push('a') == std::optional<std::string>("a"), "text: ASCII");
		Check(text.Push(0xE4) == std::optional<std::string>("\xC3\xA4"), "text: a with umlaut -> 2 UTF-8 bytes");
		Check(!text.Push(0xD83D) && text.Push(0xDE00) == std::optional<std::string>("\xF0\x9F\x98\x80"), "text: a surrogate pair -> 4 UTF-8 bytes");
		Check(!text.Push(0x08) && !text.Push(0x0D) && !text.Push(0x1B), "text: Backspace, Enter, Esc are keys, not text");
		Check(!text.Push(0xDE00), "text: a lone low surrogate is dropped");

		O::Cursor cursor;
		cursor.SetDisplay(1920.0f, 1080.0f);
		cursor.Center();
		Check(cursor.X() == 960.0f && cursor.Y() == 540.0f, "cursor: opens at the centre");
		cursor.Move(-5000.0f, 30.0f);
		Check(cursor.X() == 0.0f && cursor.Y() == 570.0f, "cursor: relative moves, clamped to the display");
		cursor.SetDisplay(800.0f, 500.0f);
		Check(cursor.X() == 0.0f && cursor.Y() == 499.0f, "cursor: a smaller back buffer clamps the cursor");

		Check(O::UiScale(96, 1080.0f) == 1.0f && O::UiScale(144, 1080.0f) == 1.5f && O::UiScale(96, 2160.0f) == 2.0f && O::UiScale(96, 1440.0f) == 1.25f &&
				  O::UiScale(0, 720.0f) == 1.0f,
			"ui scale: DPI / 96, at least back buffer height / 1080 in 0.25 steps, never below 1");
	}

	int RunOverlay()
	{
		RunOverlayDrawData();
		RunOverlayTextures();
		RunOverlaySnapshots();
		RunOverlayStates();
		RunOverlayInput();
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// ---- osd ----------------------------------------------------------------------

	namespace Osd = fpvcore::Osd;

	void RunOsdStyle()
	{
		fpv_frame f{};
		f.struct_size = sizeof(f);
		f.video_feed.osd_style = FPV_OSD_STYLE_HD;
		Check(Osd::SelectStyle(Osd::kStylePlayer, f) == FPV_OSD_STYLE_HD, "osd style: -1 follows the player's libfpv choice (HD)");
		f.video_feed.osd_style = FPV_OSD_STYLE_ANALOG;
		Check(Osd::SelectStyle(Osd::kStylePlayer, f) == FPV_OSD_STYLE_ANALOG, "osd style: -1 follows the player's libfpv choice (analog)");
		Check(Osd::SelectStyle(Osd::kStyleHd, f) == FPV_OSD_STYLE_HD, "osd style: iOsdStyle = 1 overrides the player's analog with HD");
		f.video_feed.osd_style = FPV_OSD_STYLE_HD;
		Check(Osd::SelectStyle(Osd::kStyleAnalog, f) == FPV_OSD_STYLE_ANALOG, "osd style: iOsdStyle = 0 overrides the player's HD with analog");
		f.video_feed.osd_style = 7;
		Check(Osd::SelectStyle(Osd::kStylePlayer, f) == FPV_OSD_STYLE_ANALOG, "osd style: an unknown libfpv value draws analog");
		f.video_feed.osd_style = FPV_OSD_STYLE_HD;
		f.struct_size = static_cast<std::uint32_t>(offsetof(fpv_frame, video_feed));
		Check(Osd::SelectStyle(Osd::kStylePlayer, f) == FPV_OSD_STYLE_ANALOG, "osd style: a frame without video_feed (older libfpv) draws analog");
	}

	void RunOsdStates()
	{
		// Truth table: the OSD draws only with all of enabled, flying, a valid frame, no game
		// menu and no disable switch.
		int wrong = 0;
		for (int bits = 0; bits < 32; ++bits) {
			Osd::Conditions c;
			c.enabled = (bits & 1) != 0;
			c.flying = (bits & 2) != 0;
			c.frameValid = (bits & 4) != 0;
			c.gameMenu = (bits & 8) != 0;
			c.osdDisabled = (bits & 16) != 0;
			Osd::StateMachine m;
			const auto        d = m.Update(c);
			const bool        expected = c.enabled && c.flying && c.frameValid && !c.gameMenu && !c.osdDisabled;
			const bool        hidden = c.flying && c.frameValid && c.osdDisabled;
			if (d.draw != expected || d.hostUiHidden != hidden) {
				++wrong;
				Print("  bits {:05b}: draw {} (expected {}), hostUiHidden {} (expected {})", bits, d.draw, expected, d.hostUiHidden, hidden);
			}
		}
		Check(wrong == 0, "osd states: draw = enabled && flying && valid frame && !game menu && !OSD disable switch (32 cases)");

		Osd::StateMachine m;
		Osd::Conditions   fly{ .enabled = true, .flying = true, .frameValid = true };
		auto              d = m.Update(fly);
		Check(d.draw && !d.disabledChanged && !d.hostUiHidden, "osd states: a flight frame draws");
		fly.osdDisabled = true;
		d = m.Update(fly);
		Check(!d.draw && d.disabledChanged && d.hostUiHidden, "osd states: the disable switch hides the OSD and the host UI (edge)");
		d = m.Update({ .enabled = true, .flying = true, .frameValid = false, .gameMenu = true });
		Check(!d.draw && !d.disabledChanged && d.hostUiHidden, "osd states: with no new frame (paused) the switch keeps its last state");
		fly.osdDisabled = false;
		d = m.Update(fly);
		Check(d.draw && d.disabledChanged && !d.hostUiHidden, "osd states: switch off -> the OSD shows again (edge)");
		fly.osdDisabled = true;
		std::ignore = m.Update(fly);
		d = m.Update({});
		Check(!d.draw && d.disabledChanged && !d.hostUiHidden, "osd states: the flight end turns the host-UI hiding off");
		d = m.Update({ .enabled = false, .flying = true, .frameValid = true });
		Check(!d.draw, "osd states: bOsd = false never draws");
	}

	void RunOsdPublisher()
	{
		const auto snapshot = [](std::uint32_t a_commands) {
			auto s = std::make_shared<O::DrawSnapshot>();
			s->commandCount = a_commands;
			return s;
		};
		Osd::Publisher        p;
		const Osd::Conditions fly{ .enabled = true, .flying = true, .frameValid = true };
		Check(p.Update(fly).draw, "osd publisher: a flight frame draws");
		p.Publish(snapshot(3));
		Check(p.Latest() && p.Latest()->commandCount == 3, "osd publisher: the render thread gets the published OSD");
		Check(p.Hide(true) && !p.Latest(), "osd publisher: the flight end clears the snapshot at once");
		Check(!p.Hide(true), "osd publisher: a second Hide has nothing to clear");

		// A game menu with the OSD disable switch on: the snapshot clears, the switch state stays.
		std::ignore = p.Update(fly);
		auto off = p.Update({ .enabled = true, .flying = true, .frameValid = true, .osdDisabled = true });
		Check(off.disabledChanged && p.Disabled(), "osd publisher: switch on (edge)");
		std::ignore = p.Hide(false);
		Check(p.Disabled(), "osd publisher: a game menu Hide keeps the switch state (host UI stays hidden)");
		off = p.Update({ .enabled = true, .flying = true, .frameValid = true, .osdDisabled = true });
		Check(!off.disabledChanged && off.hostUiHidden && !off.draw, "osd publisher: after the menu, no new switch edge and no host-UI flash");
		std::ignore = p.Hide(true);
		Check(!p.Disabled(), "osd publisher: the flight end resets the switch state");

		std::ignore = p.Update(fly);
		p.Publish(snapshot(3));
		std::ignore = p.Update({ .enabled = true, .flying = true, .frameValid = false, .gameMenu = true });
		Check(!p.Latest(), "osd publisher: a game menu clears the snapshot");
		std::ignore = p.Update(fly);
		p.Publish(snapshot(3));
		std::ignore = p.Update({ .enabled = true, .flying = true, .frameValid = true, .osdDisabled = true });
		Check(!p.Latest(), "osd publisher: the OSD disable switch clears the snapshot");
		std::ignore = p.Update(fly);
		p.Publish(snapshot(3));
		p.Publish(snapshot(0));
		Check(!p.Latest(), "osd publisher: empty draw data (a blank OSD) clears the snapshot");
		p.Publish(snapshot(2));
		std::ignore = p.Update({});
		Check(!p.Latest(), "osd publisher: no flight (load, world change) clears the snapshot");
	}

	int RunOsd()
	{
		RunOsdStyle();
		RunOsdStates();
		RunOsdPublisher();
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// ---- video --------------------------------------------------------------------

	namespace V = fpvcore::Video;

	void RunVideoFlags()
	{
		constexpr std::uint32_t base = FPV_INIT_NO_CONFIGURATOR | FPV_INIT_NO_DEVICE_INPUT;
		Check(V::InitFlags(base, true, true) == (base | FPV_INIT_VIDEO_FEED), "video flags: renderer + bVideoEffects -> VIDEO_FEED, no NO_LENS_DISTORTION");
		Check(V::InitFlags(base, false, true) == (base | FPV_INIT_NO_LENS_DISTORTION), "video flags: no renderer -> NO_LENS_DISTORTION, no VIDEO_FEED");
		Check(V::InitFlags(base, true, false) == (base | FPV_INIT_NO_LENS_DISTORTION), "video flags: bVideoEffects = false -> the old flags");
		Check(V::InitFlags(base | FPV_INIT_NO_LENS_DISTORTION, true, true) == (base | FPV_INIT_VIDEO_FEED),
			"video flags: an old NO_LENS_DISTORTION in the base is dropped when the renderer draws the lens");
		Check(V::InitFlags(base | FPV_INIT_VIDEO_FEED, false, true) == (base | FPV_INIT_NO_LENS_DISTORTION),
			"video flags: VIDEO_FEED in the base is dropped without a renderer");
		Check(V::OsdInSignal(FPV_VIDEO_FEED_NOISE | FPV_VIDEO_FEED_OSD_IN_SIGNAL, FPV_VIDEO_NTSC, true), "video: analog OSD_IN_SIGNAL puts the OSD in the signal");
		Check(!V::OsdInSignal(FPV_VIDEO_FEED_OSD_IN_SIGNAL, FPV_VIDEO_DIGITAL, true), "video: a digital feed draws the OSD over the picture");
		Check(!V::OsdInSignal(FPV_VIDEO_FEED_OSD_IN_SIGNAL, FPV_VIDEO_PAL, false), "video: no OSD shown (bOsd, disable switch) -> nothing in the signal");
		Check(!V::OsdInSignal(FPV_VIDEO_FEED_NOISE, FPV_VIDEO_PAL, true), "video: without OSD_IN_SIGNAL the OSD goes over the picture");
		Check(V::Keep({ .enabled = true, .flying = true, .frameValid = false }), "video: a paused frame keeps the last picture");
		Check(!V::Keep({ .enabled = true, .flying = true, .frameValid = true, .gameMenu = true }), "video: a game menu clears the picture");
		Check(!V::Keep({ .enabled = true, .flying = false, .frameValid = true }), "video: no flight clears the picture");
		Check(!V::Keep({ .enabled = false, .flying = true, .frameValid = true }), "video: not asked for (bVideoEffects, no renderer) draws nothing");
	}

	void RunVideoLens()
	{
		const auto  near2 = [](V::Uv a, float x, float y) { return Near(a.x, x, 1e-5f) && Near(a.y, y, 1e-5f); };
		const float aspect = 16.0f / 9.0f;
		// k = 0, zoom 1, the picture at the scene's aspect: identity.
		bool identity = true;
		for (int i = 0; i <= 8; ++i) {
			for (int j = 0; j <= 8; ++j) {
				const float x = static_cast<float>(i) / 8.0f;
				const float y = static_cast<float>(j) / 8.0f;
				identity = identity && near2(V::LensSceneUv({ x, y }, aspect, aspect, 0.0f, 0.0f, 1.0f), x, y);
			}
		}
		Check(identity, "lens: k1 = k2 = 0, zoom 1 -> identity (9 x 9 points)");
		Check(near2(V::LensSceneUv({ 0.5f, 0.5f }, aspect, aspect, 0.3f, 0.1f, 1.3f), 0.5f, 0.5f), "lens: the centre stays at the centre");
		// r = 1 at the corners: suv = 0.5 + 0.5 * (1 + k1 + k2) / zoom (INTEGRATION.md formula).
		Check(near2(V::LensSceneUv({ 1.0f, 1.0f }, aspect, aspect, 0.2f, 0.05f, 1.25f), 1.0f, 1.0f), "lens: corner, (1 + 0.2 + 0.05) / 1.25 = 1 -> 1");
		Check(near2(V::LensSceneUv({ 0.0f, 0.0f }, aspect, aspect, 0.2f, 0.05f, 1.0f), -0.125f, -0.125f),
			"lens: corner, zoom 1 -> 0.5 - 0.5 * 1.25 = -0.125 (black)");
		Check(near2(V::LensSceneUv({ 1.0f, 0.0f }, 4.0f / 3.0f, 4.0f / 3.0f, 0.4f, 0.0f, 1.4f), 1.0f, 0.0f), "lens: 4:3 corner with zoom = 1 + k1 is filled exactly");
		// Edge middle at 16:9: r2 = (16/9)^2 / ((16/9)^2 + 1).
		const float r2 = aspect * aspect / (aspect * aspect + 1.0f);
		const float edge = 0.5f + 0.5f * (1.0f + 0.25f * r2);
		Check(near2(V::LensSceneUv({ 1.0f, 0.5f }, aspect, aspect, 0.25f, 0.0f, 1.0f), edge, 0.5f), std::format("lens: right edge middle -> {:.5f}", edge));
		// A 4:3 picture from a 16:9 scene uses the scene's middle: x is scaled by (4/3) / (16/9) = 0.75.
		Check(near2(V::LensSceneUv({ 1.0f, 0.5f }, 4.0f / 3.0f, aspect, 0.0f, 0.0f, 1.0f), 0.875f, 0.5f), "lens: a 4:3 picture uses the middle 75 % of a 16:9 scene");
		Check(near2(V::LensSceneUv({ 0.5f, 1.0f }, aspect, 4.0f / 3.0f, 0.0f, 0.0f, 1.0f), 0.5f, 0.875f),
			"lens: a 16:9 picture uses the middle 75 % of a 4:3 scene's height");
	}

	void RunVideoCopy()
	{
		auto f = std::make_unique<fpv_frame>();
		f->struct_size = sizeof(fpv_frame);
		f->camera.distortion_k1 = 0.3f;
		f->camera.distortion_k2 = 0.05f;
		f->camera.distortion_zoom = 1.2f;
		f->osd[5] = 'A';
		f->video_feed.flags = FPV_VIDEO_FEED_NOISE | FPV_VIDEO_FEED_RESOLUTION;
		f->video_feed.system = FPV_VIDEO_PAL;
		f->video_feed.field = 42;
		f->video_feed.line_count = 313;
		f->video_feed.lines[0] = 11;
		f->video_feed.lines[313 * 8 - 1] = 99;
		f->video_feed.chroma_boost = 0.5f;
		f->video_feed.display_aspect = 1.5f;
		f->video_feed.osd_rows = 16;
		V::Snapshot snap;
		V::Copy(*f, snap);
		Check(snap.k1 == 0.3f && snap.k2 == 0.05f && snap.zoom == 1.2f, "video copy: camera distortion k1, k2, zoom");
		Check(snap.Flags() == f->video_feed.flags && snap.feed.system == FPV_VIDEO_PAL && snap.feed.field == 42, "video copy: flags, system, field");
		Check(snap.feed.line_count == 313 && snap.feed.lines[0] == 11 && snap.feed.lines[313 * 8 - 1] == 99, "video copy: line_count and lines[]");
		Check(snap.hasUpset && snap.hasShown && snap.hasOsdRows && snap.feed.display_aspect == 1.5f, "video copy: the newer fields are known");
		Check(snap.osd[5] == 'A' && V::OsdRows(snap) == 16, "video copy: the OSD grid and its rows");
		Check(!snap.Identity(), "video copy: lens on -> not identity");

		f->video_feed.line_count = 100000;
		V::Copy(*f, snap);
		Check(snap.feed.line_count == FPV_VIDEO_MAX_LINES, "video copy: line_count is clamped to FPV_VIDEO_MAX_LINES");

		// An older libfpv: struct_size ends before display_aspect.
		f->struct_size = static_cast<std::uint32_t>(offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, display_aspect));
		V::Copy(*f, snap);
		Check(snap.hasUpset && !snap.hasShown && !snap.hasOsdRows && snap.feed.display_aspect == 0.0f && snap.feed.osd_rows == 0,
			"video copy: fields past struct_size stay 0");
		Check(V::OsdRows(snap) == 16, "video copy: no osd_rows -> 16 on PAL");
		// Older still: no video_feed at all.
		f->struct_size = static_cast<std::uint32_t>(offsetof(fpv_frame, video_feed));
		V::Copy(*f, snap);
		Check(snap.Flags() == 0 && snap.feed.line_count == 0 && !snap.hasUpset, "video copy: a frame without video_feed has flags 0");
		f->camera.distortion_k1 = f->camera.distortion_k2 = 0.0f;
		f->camera.distortion_zoom = 0.0f;
		V::Copy(*f, snap);
		Check(snap.zoom == 1.0f && snap.Identity(), "video copy: no lens and no feed -> identity (zoom 0 reads as 1)");

		V::SnapshotBuffer buffer;
		buffer.Publish(std::make_shared<V::Snapshot>(snap));
		Check(buffer.Latest() != nullptr, "video buffer: the render thread gets the snapshot");
		Check(buffer.Clear() && !buffer.Latest() && !buffer.Clear(), "video buffer: Clear removes it once");
	}

	int RunVideo()
	{
		RunVideoFlags();
		RunVideoLens();
		RunVideoCopy();
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// ---- drop ---------------------------------------------------------------------

	struct RayLog
	{
		std::mutex         lock;
		std::vector<DWORD> threads;
		std::uint64_t      calls{ 0 };
		std::uint64_t      hits{ 0 };
	};
	RayLog g_rays;

	void LogCallback(void*, fpv_log_level a_level, const char* a_message)
	{
		static constexpr const char* kLevel[] = { "debug", "info", "warn", "error" };
		const auto                   level = static_cast<std::size_t>(std::clamp(static_cast<int>(a_level), 0, 3));
		Print("[libfpv {} tid={}] {}", kLevel[level], ::GetCurrentThreadId(), a_message ? a_message : "");
	}

	// The ground: the plane z = 0 in world coordinates (game units). The normal faces the ray origin.
	int GroundRaycast(void*, const float o[3], const float d[3], float a_max, fpv_raycast_hit* a_out)
	{
		{
			const std::scoped_lock guard(g_rays.lock);
			++g_rays.calls;
			const DWORD tid = ::GetCurrentThreadId();
			if (std::find(g_rays.threads.begin(), g_rays.threads.end(), tid) == g_rays.threads.end()) {
				g_rays.threads.push_back(tid);
			}
		}
		if (std::fabs(d[2]) < 1e-6f) {
			return 0;
		}
		const float t = -o[2] / d[2];
		if (!(t >= 0.0f) || t > a_max) {
			return 0;
		}
		// The plane's normal is +Z. FaceRayOrigin turns it for a ray from below, as the plugin does.
		const auto n = C::FaceRayOrigin({ 0.0f, 0.0f, 1.0f }, { d[0], d[1], d[2] });
		if (!n) {
			return 0;
		}
		a_out->distance = t;
		a_out->normal[0] = n->x;
		a_out->normal[1] = n->y;
		a_out->normal[2] = n->z;
		a_out->material = 0;
		a_out->object_id = 0;
		{
			const std::scoped_lock guard(g_rays.lock);
			++g_rays.hits;
		}
		return 1;
	}

	struct DropArgs
	{
		std::filesystem::path dll;
		std::filesystem::path data;
		bool                  manual{ true };
		bool                  optional{ false };
	};

	fpv_frame g_frame{};

	// The plugin's settings, without the Configurator, and without devices unless a_devices
	// (bDeviceInput = true). a_dataDir must outlive the init.
	[[nodiscard]] fpv_global_config Config(const fpvcore::LibFpvApi& a_api, const std::string& a_dataDir, bool a_manual, bool a_devices = false)
	{
		fpv_global_config cfg;
		a_api.fpv_global_config_defaults(&cfg);
		cfg.data_dir = a_dataDir.c_str();
		cfg.coords = kSystem;
		cfg.log = &LogCallback;
		cfg.log_level = FPV_LOG_INFO;
		cfg.timing = a_manual ? FPV_TIMING_MANUAL : FPV_TIMING_THREAD;
		cfg.flags = FPV_INIT_NO_CONFIGURATOR | FPV_INIT_NO_LENS_DISTORTION;
		if (!a_devices) {
			cfg.flags |= FPV_INIT_NO_DEVICE_INPUT;
		}
		cfg.host_name = "fpvcore harness";
		cfg.host_build = "spike B-1";
		return cfg;
	}

	// ---- cycle --------------------------------------------------------------------

	// Re-initialization support: two init/create/delete/terminate rounds in one process.
	int RunCycle(const DropArgs& a_args)
	{
		if (!std::filesystem::exists(a_args.dll)) {
			Print("{} not found. Set FPVCORE_LIBFPV_BIN to the folder with libfpv.dll", fpvcore::Utf8(a_args.dll));
			return a_args.optional ? kSkip : 1;
		}
		fpvcore::LibFpv lib;
		std::string  error;
		if (!lib.Load(a_args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		std::filesystem::create_directories(a_args.data);
		const std::string dataDir = fpvcore::Utf8(a_args.data);
		const float       U = kUnitsPerMeter;
		constexpr float   kDt = 0.01f;

		for (int round = 1; round <= 2; ++round) {
			const auto cfg = Config(api, dataDir, a_args.manual);
			const auto init = api.fpv_global_init(&cfg);
			Check(init == FPV_OK, std::format("round {}: fpv_global_init -> {} {}", round, api.fpv_result_string(init), lib.LastError()));
			if (init != FPV_OK) {
				break;
			}
			api.fpv_world_set_raycast_callback(&GroundRaycast, nullptr);

			fpv_drone_desc desc;
			api.fpv_drone_desc_defaults(&desc);
			desc.position[2] = 2.0f * U;
			fpv_drone* drone = nullptr;
			const auto create = api.fpv_drone_create(&desc, &drone);
			Check(create == FPV_OK, std::format("round {}: fpv_drone_create -> {} {}", round, api.fpv_result_string(create), lib.LastError()));
			if (create != FPV_OK) {
				api.fpv_global_terminate();
				break;
			}

			// 1.5 s: the drone falls the 2 m and lands. Frames must advance in both rounds.
			double firstSim = -1.0;
			bool   tickOk = true;
			for (int i = 0; i < 150; ++i) {
				if (a_args.manual) {
					api.fpv_step(kDt);
				} else {
					std::this_thread::sleep_for(std::chrono::milliseconds(10));
				}
				g_frame.struct_size = sizeof(g_frame);
				tickOk = tickOk && api.fpv_drone_tick(drone, kDt, &g_frame) == FPV_OK;
				if (firstSim < 0.0) {
					firstSim = g_frame.sim_time;
				}
			}
			const double advanced = g_frame.sim_time - firstSim;
			Print("round {}: sim_time {:.3f} -> {:.3f}, z={:.2f} u, flags=0x{:X}", round, firstSim, g_frame.sim_time, g_frame.position[2], g_frame.flags);
			Check(tickOk, std::format("round {}: every fpv_drone_tick returned FPV_OK", round));
			Check(advanced >= 1.0, std::format("round {}: the simulation advanced {:.3f} s", round, advanced));
			Check(g_frame.position[2] > 0.0f && g_frame.position[2] < 0.10f * U && (g_frame.flags & FPV_DRONE_ON_GROUND) != 0,
				std::format("round {}: the new drone fell from 2 m and rests on the ground (z={:.2f} u)", round, g_frame.position[2]));

			// B-6: optional for gameplay compatibility, required by the pinned test DLL.
			Check(api.fpv_audio_configure && api.fpv_audio_read, "pinned DLL exports audio API");
			if (api.fpv_audio_configure && api.fpv_audio_read) {
				Check(api.fpv_audio_configure(44100, 2) == FPV_OK, "audio configures stereo");
				std::array<float, 1024> samples{};
				Check(api.fpv_audio_read(samples.data(), 512) == 512, "audio returns a full stereo block");
				Check(std::ranges::all_of(samples, [](float v) { return std::isfinite(v) && std::abs(v) <= 1.0f; }),
					"audio samples are finite and bounded across init cycles");
			}

			const auto del = api.fpv_drone_delete(drone);
			Check(del == FPV_OK, std::format("round {}: fpv_drone_delete", round));
			api.fpv_world_set_raycast_callback(nullptr, nullptr);
			api.fpv_global_terminate();
			Check(api.fpv_is_initialized() == 0, std::format("round {}: fpv_global_terminate", round));
		}
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}


	int RunInputCycle(const DropArgs& args)
	{
		fpvcore::LibFpv lib;
		std::string error;
		if (!lib.Load(args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		std::filesystem::create_directories(args.data);
		const auto dataDir = fpvcore::Utf8(args.data);
		{ std::ofstream settings(args.data / "settings.json"); settings << R"({"keyboardHover":"off"})"; }
		for (int round = 1; round <= 2; ++round) {
			const auto cfg = Config(api, dataDir, true);
			if (api.fpv_global_init(&cfg) != FPV_OK) {
				Check(false, "input cycle initializes");
				break;
			}
			api.fpv_world_set_raycast_callback(&GroundRaycast, nullptr);
			fpv_drone_desc desc;
			api.fpv_drone_desc_defaults(&desc);
			desc.position[2] = 2.0f * kUnitsPerMeter;
			fpv_drone* drone = nullptr;
			if (api.fpv_drone_create(&desc, &drone) != FPV_OK) {
				Check(false, "input cycle creates drone");
				api.fpv_global_terminate();
				break;
			}
			Check(fpvcore::FlightInput::Normalize(api, drone) == FPV_OK,
				std::format("round {}: normalization restores idle throttle, arm off and turtle off", round));
			fpv_frame frame{};
			// Leave both switches ON when the flight ends. The next init/create must
			// normalize them before accepting the player's first fresh Enter press.
			api.fpv_input_key(FPV_KEY_ENTER, 1);
			api.fpv_input_key('T', 1);
			Check(fpvcore::FlightInput::Advance(api, drone, frame) == FPV_OK, "switch press advances");
			api.fpv_input_key(FPV_KEY_ENTER, 0);
			api.fpv_input_key('T', 0);
			api.fpv_input_key('W', 1);
			Check(fpvcore::FlightInput::Advance(api, drone, frame) == FPV_OK, "switch release advances");
			api.fpv_input_key('W', 0);
			Check(frame.channels[4] > 0.0f && frame.channels[7] > 0.0f,
				std::format("round {}: first fresh Enter and T turn arm and turtle ON", round));
			Check(api.fpv_drone_delete(drone) == FPV_OK, "input cycle deletes drone");
			api.fpv_global_terminate();
		}
		return g_failures == 0 ? 0 : 1;
	}

	// B-7a: device input on (bDeviceInput = true), as the plugin starts a flight.
	// - With no radio or gamepad, the keyboard is the source and normalization works as before.
	//   (A machine with a device connected skips only this check: the device is the source.)
	// - A device that owns its switches (here host channels, a fake radio with the arm switch
	//   ON) does not fail the flight start: Normalize reports the source and leaves AUX1.
	int RunDeviceInput(const DropArgs& args)
	{
		fpvcore::LibFpv lib;
		std::string  error;
		if (!lib.Load(args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		std::filesystem::create_directories(args.data);
		const auto dataDir = fpvcore::Utf8(args.data);
		const auto cfg = Config(api, dataDir, true, true);
		if (api.fpv_global_init(&cfg) != FPV_OK) {
			Print("FAIL fpv_global_init: {}", lib.LastError());
			return 1;
		}
		api.fpv_world_set_raycast_callback(&GroundRaycast, nullptr);
		fpv_drone_desc desc;
		api.fpv_drone_desc_defaults(&desc);
		desc.position[2] = 2.0f * kUnitsPerMeter;
		fpv_drone* drone = nullptr;
		if (api.fpv_drone_create(&desc, &drone) != FPV_OK) {
			Print("FAIL fpv_drone_create: {}", lib.LastError());
			api.fpv_global_terminate();
			return 1;
		}

		fpv_input_source source = FPV_INPUT_SOURCE_HOST;
		Check(fpvcore::FlightInput::Normalize(api, drone, &source) == FPV_OK, "device input: flight-start normalization succeeds");
		fpv_input_status status{};
		status.struct_size = sizeof(status);
		Check(api.fpv_input_get_status(&status) == FPV_OK, "device input: fpv_input_get_status");
		Print("device input: source={} device='{}' devices={} needsSetup={}", fpvcore::InputSource::Name(status.source), status.device_name,
			status.device_count, status.needs_setup);
		// A connected radio that is not mapped does not fly: the keyboard stays the source.
		const bool keyboardExpected = status.device_count == 0 || status.source == FPV_INPUT_SOURCE_KEYBOARD;
		if (keyboardExpected) {
			Check(source == FPV_INPUT_SOURCE_KEYBOARD && status.source == FPV_INPUT_SOURCE_KEYBOARD,
				"device input: with no flying device, bDeviceInput = true keeps the keyboard source");
			Check(fpvcore::InputSource::ModeKeyAllowed(source), "device input: the keyboard keeps the mode key");
		} else {
			Print("NOTE: {} input device(s) connected and the source is {}: the keyboard-source check is skipped", status.device_count,
				fpvcore::InputSource::Name(status.source));
		}

		// A fake radio: arm switch (AUX1) ON, AUX2 low, throttle idle. Host channels stay fresh
		// for 0.5 s of wall time; Normalize takes far less.
		const float channels[10]{ 0.0f, 0.0f, -1.0f, 0.0f, 1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f };
		api.fpv_input_set_channels(channels, 10);
		source = FPV_INPUT_SOURCE_NONE;
		Check(fpvcore::FlightInput::Normalize(api, drone, &source) == FPV_OK,
			"device input: a device with its arm switch ON does not fail the flight start (no keyboard normalization)");
		Check(source == FPV_INPUT_SOURCE_HOST && !fpvcore::InputSource::ModeKeyAllowed(source),
			"device input: the device is the source and the mode key stands down");
		fpv_frame frame{};
		api.fpv_input_set_channels(channels, 10);
		Check(fpvcore::FlightInput::Advance(api, drone, frame) == FPV_OK && frame.channels[4] > 0.0f && frame.channels[5] < 0.0f,
			"device input: the device's AUX1 and AUX2 reach the drone unchanged");

		api.fpv_input_clear_channels();
		if (keyboardExpected) {
			Check(fpvcore::FlightInput::Normalize(api, drone, &source) == FPV_OK && source == FPV_INPUT_SOURCE_KEYBOARD,
				"device input: without the device the keyboard is the source again and normalizes");

			// Stale keyboard toggle: arm with the keyboard, a device flies, the device goes away.
			api.fpv_input_key(FPV_KEY_ENTER, 1);
			fpvcore::FlightInput::Advance(api, drone, frame);
			api.fpv_input_key(FPV_KEY_ENTER, 0);
			fpvcore::FlightInput::Advance(api, drone, frame);
			Check(frame.channels[4] > 0.0f, "device input: Enter turns the keyboard arm switch ON");
			const float off[10]{ 0.0f, 0.0f, -1.0f, 0.0f, -1.0f, 1.0f, -1.0f, -1.0f, -1.0f, -1.0f };
			api.fpv_input_set_channels(off, 10);
			fpvcore::FlightInput::Advance(api, drone, frame);
			Check(frame.channels[4] < 0.0f, "device input: the device flies with its arm switch OFF");
			api.fpv_input_clear_channels();
			fpvcore::FlightInput::Advance(api, drone, frame);
			Print("device input: keyboard takes over, stale AUX1={:.2f}", frame.channels[4]);
			Check(fpvcore::FlightInput::SecureKeyboard(api, drone, frame) == FPV_OK && frame.channels[4] < 0.0f && frame.channels[7] < 0.0f,
				"device input: when the keyboard takes over, its old arm toggle is OFF (no arm from an earlier flight)");
		}
		Check(api.fpv_drone_delete(drone) == FPV_OK, "device input: fpv_drone_delete");
		api.fpv_world_set_raycast_callback(nullptr, nullptr);
		api.fpv_global_terminate();
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// The flight mode reaches Betaflight (fpv_frame.flags), and acro holds the attitude
	// when the sticks centre while angle levels the drone.
	int RunFlightMode(const DropArgs& args)
	{
		namespace FM = fpvcore::FlightMode;
		fpvcore::LibFpv lib;
		std::string  error;
		if (!lib.Load(args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		std::filesystem::create_directories(args.data);
		const auto dataDir = fpvcore::Utf8(args.data);
		const auto cfg = Config(api, dataDir, true);
		if (api.fpv_global_init(&cfg) != FPV_OK) {
			Print("FAIL fpv_global_init: {}", lib.LastError());
			return 1;
		}
		api.fpv_world_set_raycast_callback(&GroundRaycast, nullptr);
		std::string auxBefore;
		fpvcore::FlightInput::Cli(api, "aux", auxBefore);
		const auto slotBefore = FM::FindSlot(auxBefore);
		Check(slotBefore.has_value(), "flight mode: libfpv's setup has a mode slot on AUX2");

		// One flight: arm, climb, roll right for a_rollSeconds, centre the sticks, wait.
		// Returns the up vector's z after the wait (1 = level).
		const auto fly = [&](FM::Mode a_mode, float a_rollSeconds, std::uint32_t& a_flags) {
			fpv_drone_desc desc;
			api.fpv_drone_desc_defaults(&desc);
			desc.position[2] = 0.2f * kUnitsPerMeter;
			fpv_drone* drone = nullptr;
			if (api.fpv_drone_create(&desc, &drone) != FPV_OK) {
				Check(false, "flight mode: fpv_drone_create");
				return 0.0f;
			}
			Check(fpvcore::FlightInput::Normalize(api, drone) == FPV_OK, "flight mode: input normalized");
			std::string detail;
			const auto  set = fpvcore::FlightInput::SetMode(api, a_mode, detail);
			Check(set == FPV_OK, std::format("flight mode: SetMode({}) -> {} ({})", FM::Name(a_mode), api.fpv_result_string(set), detail));
			fpv_frame  frame{};
			const auto run = [&](float a_seconds) {
				for (float t = 0.0f; t < a_seconds; t += 0.1f) {
					fpvcore::FlightInput::Advance(api, drone, frame);
				}
			};
			run(0.3f);
			a_flags = frame.flags;
			api.fpv_input_key(FPV_KEY_ENTER, 1);
			run(0.2f);
			api.fpv_input_key(FPV_KEY_ENTER, 0);
			run(0.3f);
			api.fpv_input_key('W', 1);
			run(0.6f);
			api.fpv_input_key('W', 0);
			run(0.3f);
			Check((frame.flags & FPV_DRONE_ARMED) != 0, std::format("flight mode {}: armed ({})", FM::Name(a_mode), frame.arming_disable_text));
			Check(FM::FromFlags(frame.flags) == a_mode, std::format("flight mode {}: the mode stays while armed (flags {:#x})", FM::Name(a_mode), frame.flags));
			api.fpv_input_key(FPV_KEY_RIGHT, 1);
			for (float t = 0.0f; t < a_rollSeconds; t += 0.01f) {
				api.fpv_step(0.01f);
				api.fpv_drone_tick(drone, 0.01f, &frame);
			}
			api.fpv_input_key(FPV_KEY_RIGHT, 0);
			const auto upAt = [&] {
				return C::LocalUp({ frame.rotation[0], frame.rotation[1], frame.rotation[2], frame.rotation[3] }).z;
			};
			const float tilted = upAt();
			run(0.5f);
			const float after = upAt();
			Print("flight mode {}: up.z after roll {:.3f}, 0.5 s after centring {:.3f}, pos z {:.2f} m", FM::Name(a_mode), tilted, after,
				frame.position[2] / kUnitsPerMeter);
			if (a_mode == FM::Mode::kAcro) {
				// The mode key in flight: ANGLE while armed and tilted levels the drone.
				std::string inFlight;
				Check(fpvcore::FlightInput::SetMode(api, FM::Mode::kAngle, inFlight) == FPV_OK, "flight mode: ACRO -> ANGLE while armed");
				run(0.8f);
				Check(FM::FromFlags(frame.flags) == FM::Mode::kAngle && (frame.flags & FPV_DRONE_ARMED) != 0 && upAt() > 0.98f,
					std::format("flight mode: a change in flight reaches Betaflight, keeps the drone armed and levels it (flags {:#x}, up.z {:.3f})",
						frame.flags, upAt()));
			}
			api.fpv_drone_delete(drone);
			return after;
		};

		std::uint32_t flags = 0;
		fly(FM::Mode::kHorizon, 0.0f, flags);
		Check(FM::FromFlags(flags) == FM::Mode::kHorizon, std::format("HORIZON reaches Betaflight (flags {:#x})", flags));
		const float angleUp = fly(FM::Mode::kAngle, 0.15f, flags);
		Check(FM::FromFlags(flags) == FM::Mode::kAngle, std::format("ANGLE reaches Betaflight (flags {:#x})", flags));
		Check(angleUp > 0.98f, std::format("ANGLE levels the drone when the sticks centre (up.z {:.3f})", angleUp));
		const float acroUp = fly(FM::Mode::kAcro, 0.15f, flags);
		Check(FM::FromFlags(flags) == FM::Mode::kAcro, std::format("ACRO reaches Betaflight (flags {:#x})", flags));
		Check(acroUp < 0.95f, std::format("ACRO holds the tilt when the sticks centre (up.z {:.3f})", acroUp));

		// A CLI error is a failure, not FPV_OK: index 99 does not exist (Betaflight: 0..19).
		{
			std::string detail;
			const auto  bad = fpvcore::FlightInput::WriteSlot(api, { 99, 1, 1, 1700, 2100, 0, 0 }, detail);
			Check(bad == FPV_ERROR_PARSE, std::format("flight mode: a CLI error fails the change ({}: {})", api.fpv_result_string(bad), detail));
		}

		// Persistence. The `aux` command does not mark Betaflight's config dirty, so
		// fpv_global_terminate (SimServer::stop writes the EEPROM only when dirty) does not
		// save ACRO to disk. Betaflight's RAM stays across terminate in one process.
		const auto eepromBytes = [&] {
			std::string all;
			for (const auto& e : std::filesystem::directory_iterator(args.data / "eeprom")) {
				std::ifstream in(e.path(), std::ios::binary);
				all += std::string(std::istreambuf_iterator<char>(in), {});
			}
			return all;
		};
		{
			std::string        detail;
			FM::AuxSlot        before;
			const auto         eeprom = eepromBytes();
			Check(fpvcore::FlightInput::SetMode(api, FM::Mode::kAcro, detail, &before) == FPV_OK, "persistence: ACRO set");
			api.fpv_world_set_raycast_callback(nullptr, nullptr);
			api.fpv_global_terminate();
			Check(!eeprom.empty() && eepromBytes() == eeprom, "persistence: terminate with ACRO set writes no EEPROM change");
			const auto cfg2 = Config(api, dataDir, true);
			Check(api.fpv_global_init(&cfg2) == FPV_OK, "persistence: re-init");
			// The flight end: the slot as it was before the flight, then terminate and re-init.
			const auto restored = fpvcore::FlightInput::WriteSlot(api, *slotBefore, detail);
			Check(restored == FPV_OK, std::format("persistence: slot restored ({})", detail));
			api.fpv_global_terminate();
			Check(api.fpv_global_init(&cfg2) == FPV_OK, "persistence: second re-init");
			std::string aux;
			fpvcore::FlightInput::Cli(api, "aux", aux);
			Check(FM::FindSlot(aux) == slotBefore,
				std::format("persistence: after terminate and re-init the AUX2 slot is the original '{}'", FM::Line(*slotBefore)));
			api.fpv_global_terminate();
		}

		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	int RunDrop(const DropArgs& a_args)
	{
		if (!std::filesystem::exists(a_args.dll)) {
			Print("{} not found. Set FPVCORE_LIBFPV_BIN to the folder with libfpv.dll", fpvcore::Utf8(a_args.dll));
			return a_args.optional ? kSkip : 1;
		}
		fpvcore::LibFpv lib;
		std::string  error;
		if (!lib.Load(a_args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		Print("libfpv {} (ABI {}) from {}", api.fpv_version_string(), api.fpv_abi_version(), fpvcore::Utf8(lib.Path()));

		const float U = kUnitsPerMeter;
		std::filesystem::create_directories(a_args.data);
		const std::string dataDir = fpvcore::Utf8(a_args.data);

		const auto  cfg = Config(api, dataDir, a_args.manual);
		const DWORD mainThread = ::GetCurrentThreadId();
		Print("main (tick) thread {}, timing {}", mainThread, a_args.manual ? "manual" : "thread");

		const auto initResult = api.fpv_global_init(&cfg);
		if (initResult != FPV_OK) {
			Print("FAIL fpv_global_init: {} {}", api.fpv_result_string(initResult), lib.LastError());
			return 1;
		}
		api.fpv_world_set_raycast_callback(&GroundRaycast, nullptr);

		const float          heading = 30.0f * std::numbers::pi_v<float> / 180.0f;
		const float          startZ = 2.0f * U;
		const auto           q0 = C::FromHeading(heading);
		fpv_drone_desc desc;
		api.fpv_drone_desc_defaults(&desc);
		desc.position[2] = startZ;
		desc.rotation[0] = q0.x;
		desc.rotation[1] = q0.y;
		desc.rotation[2] = q0.z;
		desc.rotation[3] = q0.w;
		fpv_drone* drone = nullptr;
		const auto createResult = api.fpv_drone_create(&desc, &drone);
		if (createResult != FPV_OK) {
			Print("FAIL fpv_drone_create: {} {}", api.fpv_result_string(createResult), lib.LastError());
			api.fpv_global_terminate();
			return 1;
		}

		constexpr float  kDt = 0.01f;     // 100 Hz host frames
		constexpr double kDuration = 5.0;  // seconds after the first valid frame
		double           firstSim = -1.0;
		double           validFrom = -1.0;
		bool             firstValidLogged = false;
		float            firstValidZ = 0.0f;
		float            firstValidVz = 0.0f;
		float            minZ = startZ;
		double           nextPrint = 0.0;
		bool             everArmed = false;
		std::uint64_t    ticks = 0;
		auto             last = std::chrono::steady_clock::now();
		const auto       wallStart = last;

		while (true) {
			float dt = kDt;
			if (a_args.manual) {
				api.fpv_step(kDt);
			} else {
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
				const auto now = std::chrono::steady_clock::now();
				dt = std::chrono::duration<float>(now - last).count();
				last = now;
			}
			g_frame.struct_size = sizeof(g_frame);
			const auto tickResult = api.fpv_drone_tick(drone, dt, &g_frame);
			++ticks;
			if (tickResult != FPV_OK) {
				Print("FAIL fpv_drone_tick: {} {}", api.fpv_result_string(tickResult), lib.LastError());
				break;
			}
			const auto& f = g_frame;
			if (firstSim < 0.0) {
				firstSim = f.sim_time;
				validFrom = firstSim + 0.05;  // INTEGRATION.md: ignore the first 50 ms after create
			}
			const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wallStart).count();
			if (wall > 60.0) {
				Print("FAIL the simulation did not advance: sim_time {:.3f} after {:.0f} s", f.sim_time, wall);
				break;
			}
			if (f.sim_time < validFrom) {
				continue;
			}
			if (!firstValidLogged) {
				firstValidLogged = true;
				firstValidZ = f.position[2];
				firstValidVz = f.velocity[2];
				nextPrint = f.sim_time;
			}
			minZ = std::min(minZ, f.position[2]);
			everArmed = everArmed || (f.flags & FPV_DRONE_ARMED) != 0;
			if (f.sim_time >= nextPrint) {
				nextPrint += 0.25;
				const C::Vec3 v{ f.velocity[0], f.velocity[1], f.velocity[2] };
				Print("t={:.3f} pos=({:.2f}, {:.2f}, {:.2f}) u vel=({:.1f}, {:.1f}, {:.1f}) u/s |v|={:.3f} m/s flags=0x{:X} alt={:.1f} impacts={}",
					f.sim_time - firstSim, f.position[0], f.position[1], f.position[2], v.x, v.y, v.z, C::Length(v) / U, f.flags, f.altitude,
					f.impact_count);
			}
			if (f.sim_time >= validFrom + kDuration) {
				break;
			}
		}

		const auto&   f = g_frame;
		const C::Quat q{ f.rotation[0], f.rotation[1], f.rotation[2], f.rotation[3] };
		const C::Vec3 up = C::LocalUp(q);
		const C::Vec3 fwd = C::LocalForward(q);
		const C::Vec3 vel{ f.velocity[0], f.velocity[1], f.velocity[2] };
		const C::Vec3 camF{ f.camera.forward[0], f.camera.forward[1], f.camera.forward[2] };
		const C::Vec3 camU{ f.camera.up[0], f.camera.up[1], f.camera.up[2] };
		const C::Vec3 camR{ f.camera.right[0], f.camera.right[1], f.camera.right[2] };

		Print("final: pos=({:.3f}, {:.3f}, {:.3f}) u = ({:.4f}, {:.4f}, {:.4f}) m, |v|={:.4f} m/s, up={} forward={} heading={:.2f} deg",
			f.position[0], f.position[1], f.position[2], f.position[0] / U, f.position[1] / U, f.position[2] / U, C::Length(vel) / U,
			Str(up), Str(fwd), Deg(C::HeadingOf(fwd)));
		Print("camera: forward={} up={} right={} fov_y={:.1f} near={:.2f} u", Str(camF), Str(camU), Str(camR), f.camera.fov_y_degrees,
			f.camera.near_plane);

		// Tolerances (docs/re/libfpv-feasibility.md, "5. The harness"):
		// desc.position is the bottom of the frame, but frame.position is the centre of the
		// drone, a few cm higher. The spawn shows that offset: the first valid frame has
		// fallen v^2 / 2g from the spawn. At rest on z = 0, frame.position must be the same
		// offset above the ground. 5 mm (0.35 units) covers the contact solver and air drag
		// in the first 50 ms. A wrong unit scale changes g in units and fails this check.
		constexpr float kGravity = 9.81f;
		const float     fallen = (firstValidVz / U) * (firstValidVz / U) / (2.0f * kGravity) * U;
		const float     spawnOffset = firstValidZ + fallen - startZ;
		constexpr float kOffsetTolM = 0.005f;
		Print("spawn: first valid frame z={:.3f} u, vz={:.2f} u/s, fallen {:.3f} u -> centre {:.3f} u ({:.4f} m) above the frame bottom",
			firstValidZ, firstValidVz, fallen, spawnOffset, spawnOffset / U);
		Check(firstValidLogged, "frames advanced past the 50 ms warm-up");
		Check(Near(firstValidZ, startZ, 0.1f * U), std::format("the first valid frame is near the spawn height: z={:.1f} u (spawn {:.1f} u)", firstValidZ, startZ));
		Check(f.position[2] > 0.0f && f.position[2] <= 0.10f * U,
			std::format("the drone rests just above the ground z=0: z={:.3f} u ({:.4f} m)", f.position[2], f.position[2] / U));
		Check(Near(f.position[2], spawnOffset, kOffsetTolM * U),
			std::format("rest height = spawn offset of the frame centre: {:.3f} u vs {:.3f} u (tolerance {} m)", f.position[2], spawnOffset, kOffsetTolM));
		Check((f.flags & FPV_DRONE_ON_GROUND) != 0, "FPV_DRONE_ON_GROUND is set at rest");
		Check(minZ >= -0.05f * U, std::format("no tunnelling through the ground: lowest z={:.2f} u", minZ));
		Check(C::Length(vel) / U < 0.05f, std::format("at rest: |v|={:.4f} m/s < 0.05 m/s", C::Length(vel) / U));
		Check(std::hypot(f.position[0], f.position[1]) <= 0.10f * U, "dropped straight down: horizontal drift <= 0.10 m");
		Check(C::Dot(up, { 0.0f, 0.0f, 1.0f }) >= 0.995f, std::format("level: the drone's up axis is +Z: up={}", Str(up)));
		Check(std::fabs(Deg(AngleDiff(C::HeadingOf(fwd), heading))) <= 1.0f,
			std::format("heading kept: {:.2f} deg (spawned at 30 deg, clockwise from north)", Deg(C::HeadingOf(fwd))));
		const C::Vec3 camFlat{ camF.x, camF.y, 0.0f };
		Check(std::fabs(Deg(AngleDiff(C::HeadingOf(camFlat), heading))) <= 1.0f, "the FPV camera looks along the drone heading");
		Check(Near(C::Cross(camF, camU), camR, 1e-3f), "camera forward x up = right: the mapping is right-handed like the game");
		// The plugin's NiCamera rotation from libfpv's camera: its columns are libfpv's forward, up and right.
		const auto niRot = fpvcore::FlightMath::CameraRotation(camF, camU, fpvcore::FlightMath::kGamebryoCameraColumns);
		Check(niRot && Near(niRot->Column(fpvcore::FlightMath::kGamebryoCameraColumns.forward), camF, 1e-3f) &&
				  Near(niRot->Column(fpvcore::FlightMath::kGamebryoCameraColumns.up), camU, 1e-3f) &&
				  Near(niRot->Column(fpvcore::FlightMath::kGamebryoCameraColumns.right), camR, 1e-3f),
			"NiCamera rotation from the libfpv camera: columns forward, up, right = libfpv's forward, up, right");
		Print("camera: worldFOV for fov_y {:.1f} = {:.2f}", f.camera.fov_y_degrees, fpvcore::FlightMath::WorldFovFromVertical(f.camera.fov_y_degrees, kFovAspect));
		Check(!everArmed, "the drone stayed disarmed");

		std::vector<DWORD> threads;
		std::uint64_t      calls = 0;
		std::uint64_t      hits = 0;
		{
			const std::scoped_lock guard(g_rays.lock);
			threads = g_rays.threads;
			calls = g_rays.calls;
			hits = g_rays.hits;
		}
		std::string list;
		for (const auto t : threads) {
			list += std::format("{}{}", list.empty() ? "" : ", ", t);
		}
		Print("raycast callback: {} calls, {} hits, {} ticks, threads [{}]", calls, hits, ticks, list);
		Check(calls > 0 && hits > 0, "libfpv used the raycast callback and it hit the ground");
		Check(threads.size() == 1 && threads.front() == mainThread, "every raycast callback ran on the thread that called fpv_drone_tick");

		const auto deleteResult = api.fpv_drone_delete(drone);
		Check(deleteResult == FPV_OK, "fpv_drone_delete");
		api.fpv_world_set_raycast_callback(nullptr, nullptr);
		api.fpv_global_terminate();
		Check(api.fpv_is_initialized() == 0, "fpv_global_terminate");

		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// ---- overlay-render (DLL) ------------------------------------------------------

	// B-7b: libfpv's F8 overlay gives draw data the plugin can copy and draw, F8 and Esc close
	// it, and the font texture is there. Data folder: the scratch folder of the test.
	int RunOverlayRender(const DropArgs& args)
	{
		fpvcore::LibFpv lib;
		std::string  error;
		if (!lib.Load(args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		std::filesystem::create_directories(args.data);
		const auto dataDir = fpvcore::Utf8(args.data);
		const auto cfg = Config(api, dataDir, true);
		if (api.fpv_global_init(&cfg) != FPV_OK) {
			Print("FAIL fpv_global_init: {}", lib.LastError());
			return 1;
		}
		namespace O = fpvcore::Overlay;
		api.fpv_overlay_set_display(1280.0f, 720.0f, 1.0f);
		api.fpv_overlay_set_open(0);
		O::DrawSnapshot snap;
		O::CopyDrawData(api.fpv_overlay_render(1.0f / 60.0f), snap);
		Check(snap.Empty(), "overlay-render: closed (no collision view) -> nothing to draw");

		api.fpv_overlay_set_open(1);
		Check(api.fpv_overlay_is_open() == 1 && api.fpv_overlay_wants_input() == 1, "overlay-render: open -> wants input");
		api.fpv_overlay_mouse_move(640.0f, 360.0f);
		const fpv_draw_data* data = nullptr;
		for (int i = 0; i < 3; ++i) {
			data = api.fpv_overlay_render(1.0f / 60.0f);  // ImGui lays a new window out over two frames
		}
		O::CopyDrawData(data, snap);
		Print("overlay-render: {} lists, {} commands, {} vertices, {} indices, {} dropped, display {}x{}", snap.lists.size(), snap.commandCount,
			snap.vertexCount, snap.indexCount, snap.droppedCommands, snap.displayWidth, snap.displayHeight);
		Check(data && !snap.Empty() && snap.vertexCount > 0 && snap.indexCount > 0, "overlay-render: open -> non-empty draw data");
		Check(snap.droppedCommands == 0, "overlay-render: libfpv's commands are all inside their buffers");
		Check(snap.displayWidth == 1280.0f && snap.displayHeight == 720.0f, "overlay-render: the display size is the one the host set");
		const auto ids = O::TextureIds(snap);
		Check(std::find(ids.begin(), ids.end(), FPV_TEXTURE_OVERLAY_FONT) != ids.end(), "overlay-render: the commands use the overlay font texture");
		O::TextureCache cache;
		cache.Attach(snap, [&](std::uint64_t a_id, fpv_texture* a_out) { return api.fpv_texture_get(a_id, a_out); });
		const auto font = snap.Texture(FPV_TEXTURE_OVERLAY_FONT);
		Check(font && font->width > 0 && font->height > 0 && font->rgba.size() == static_cast<std::size_t>(font->width) * font->height * 4,
			std::format("overlay-render: fpv_texture_get gives the font ({}x{} revision {})", font ? font->width : 0, font ? font->height : 0,
				font ? font->revision : 0));
		cache.Attach(snap, [&](std::uint64_t a_id, fpv_texture* a_out) { return api.fpv_texture_get(a_id, a_out); });
		Check(cache.Copies() == 1, "overlay-render: the font is not copied again while its revision stays");

		api.fpv_input_key(FPV_KEY_F8, 1);
		api.fpv_input_key(FPV_KEY_F8, 0);
		Check(api.fpv_overlay_is_open() == 0 && api.fpv_overlay_wants_input() == 0, "overlay-render: F8 (forwarded key) closes the overlay");
		api.fpv_input_key(FPV_KEY_F8, 1);
		api.fpv_input_key(FPV_KEY_F8, 0);
		Check(api.fpv_overlay_is_open() == 1, "overlay-render: F8 opens it again");
		std::ignore = api.fpv_overlay_render(1.0f / 60.0f);
		api.fpv_input_key(FPV_KEY_ESCAPE, 1);
		api.fpv_input_key(FPV_KEY_ESCAPE, 0);
		Check(api.fpv_overlay_is_open() == 0, "overlay-render: Esc closes the overlay");
		O::CopyDrawData(api.fpv_overlay_render(1.0f / 60.0f), snap);
		Check(snap.Empty(), "overlay-render: closed again -> nothing to draw");

		api.fpv_global_terminate();
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// B-3: libfpv's Betaflight OSD gives draw data after ticks (and after the arm switch),
	// textured with the OSD font, and the plugin hides it while the pilot's OSD disable switch
	// (AUX6) is on.
	int RunOsdRender(const DropArgs& args)
	{
		fpvcore::LibFpv lib;
		std::string  error;
		if (!lib.Load(args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		std::filesystem::create_directories(args.data);
		const auto dataDir = fpvcore::Utf8(args.data);
		const auto cfg = Config(api, dataDir, true);
		if (api.fpv_global_init(&cfg) != FPV_OK) {
			Print("FAIL fpv_global_init: {}", lib.LastError());
			return 1;
		}
		api.fpv_world_set_raycast_callback(&GroundRaycast, nullptr);
		fpv_drone_desc desc;
		api.fpv_drone_desc_defaults(&desc);
		desc.position[2] = 0.2f * kUnitsPerMeter;
		fpv_drone* drone = nullptr;
		if (api.fpv_drone_create(&desc, &drone) != FPV_OK) {
			Print("FAIL fpv_drone_create: {}", lib.LastError());
			api.fpv_global_terminate();
			return 1;
		}
		namespace O = fpvcore::Overlay;
		const auto draw = [&](const fpv_frame& a_frame, fpv_osd_style a_style) {
			O::DrawSnapshot snap;
			O::CopyDrawData(api.fpv_osd_draw_data(&a_frame, 1280.0f, 720.0f, a_style), snap);
			return snap;
		};
		const auto osdChars = [](const fpv_frame& a_frame) {
			int n = 0;
			for (const auto c : a_frame.osd) {
				n += c != 0 && c != ' ' ? 1 : 0;
			}
			return n;
		};
		// A fake radio (host channels): throttle low, AUX1 arm and AUX6 OSD disable as given.
		const auto radio = [&](bool a_arm, bool a_osdOff, fpv_frame& a_frame, int a_rounds) {
			const float ch[10]{ 0.0f, 0.0f, -1.0f, 0.0f, a_arm ? 1.0f : -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, a_osdOff ? 1.0f : -1.0f };
			fpv_result r = FPV_OK;
			for (int i = 0; i < a_rounds && r == FPV_OK; ++i) {
				api.fpv_input_set_channels(ch, 10);
				r = fpvcore::FlightInput::Advance(api, drone, a_frame);
			}
			return r;
		};

		fpv_frame frame{};
		Check(radio(false, false, frame, 30) == FPV_OK, "osd-render: 3 s of ticks, disarmed");
		auto snap = draw(frame, FPV_OSD_STYLE_ANALOG);
		Print("osd-render: disarmed: {} OSD characters, {} commands, {} vertices, display {}x{}, flags 0x{:X}", osdChars(frame), snap.commandCount,
			snap.vertexCount, snap.displayWidth, snap.displayHeight, frame.flags);
		Check(!snap.Empty() && snap.droppedCommands == 0, "osd-render: disarmed -> non-empty analog draw data, all commands inside their buffers");
		const auto ids = O::TextureIds(snap);
		Check(ids.size() == 1 && ids[0] == FPV_TEXTURE_OSD_FONT, "osd-render: the commands use the OSD font texture only");
		O::TextureCache cache;
		cache.Attach(snap, [&](std::uint64_t a_id, fpv_texture* a_out) { return api.fpv_texture_get(a_id, a_out); });
		const auto font = snap.Texture(FPV_TEXTURE_OSD_FONT);
		Check(font && font->width > 0 && font->height > 0,
			std::format("osd-render: fpv_texture_get gives the OSD font ({}x{})", font ? font->width : 0, font ? font->height : 0));

		Check(radio(true, false, frame, 30) == FPV_OK, "osd-render: AUX1 on, 3 s of ticks");
		const bool armed = (frame.flags & FPV_DRONE_ARMED) != 0;
		Print("osd-render: AUX1 on: armed={} ('{}'), {} OSD characters", armed, frame.arming_disable_text, osdChars(frame));
		snap = draw(frame, FPV_OSD_STYLE_ANALOG);
		Check(!snap.Empty(), std::format("osd-render: after the arm switch (armed={}) -> non-empty analog draw data", armed));
		const auto hd = draw(frame, FPV_OSD_STYLE_HD);
		Check(!hd.Empty() && hd.displayWidth == 1280.0f && hd.displayHeight == 720.0f, "osd-render: the HD style also gives draw data for the display");

		Check(radio(false, true, frame, 30) == FPV_OK, "osd-render: AUX6 (OSD disable) on, 3 s of ticks");
		const bool disabled = (frame.flags & FPV_DRONE_OSD_DISABLED) != 0;
		Check(disabled, "osd-render: AUX6 on -> frame.flags has FPV_DRONE_OSD_DISABLED");
		fpvcore::Osd::Publisher publisher;
		std::ignore = publisher.Update({ .enabled = true, .flying = true, .frameValid = true });
		publisher.Publish(std::make_shared<O::DrawSnapshot>(snap));
		const auto d = publisher.Update({ .enabled = true, .flying = true, .frameValid = true, .osdDisabled = disabled });
		Check(!d.draw && d.hostUiHidden && !publisher.Latest(), "osd-render: with the disable flag the plugin hides the OSD and its host UI");
		Print("osd-render: AUX6 on: {} OSD characters, libfpv draw data {} commands", osdChars(frame), draw(frame, FPV_OSD_STYLE_ANALOG).commandCount);

		Check(radio(false, false, frame, 30) == FPV_OK, "osd-render: AUX6 off, 3 s of ticks");
		Check((frame.flags & FPV_DRONE_OSD_DISABLED) == 0 && !draw(frame, FPV_OSD_STYLE_ANALOG).Empty(),
			"osd-render: AUX6 off -> the flag clears and the OSD has draw data again");

		api.fpv_input_clear_channels();
		Check(api.fpv_drone_delete(drone) == FPV_OK, "osd-render: fpv_drone_delete");
		api.fpv_world_set_raycast_callback(nullptr, nullptr);
		api.fpv_global_terminate();
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// B-5: a host that passes FPV_INIT_VIDEO_FEED gets frame.video_feed filled (the effects
	// are on by default in F8 > Camera) and, for analog, per-line data in lines[].
	int RunVideoRender(const DropArgs& args)
	{
		fpvcore::LibFpv lib;
		std::string  error;
		if (!lib.Load(args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		std::filesystem::create_directories(args.data);
		const auto dataDir = fpvcore::Utf8(args.data);
		auto       cfg = Config(api, dataDir, true);
		cfg.flags = fpvcore::Video::InitFlags(cfg.flags, true, true);
		Check((cfg.flags & FPV_INIT_VIDEO_FEED) && !(cfg.flags & FPV_INIT_NO_LENS_DISTORTION), "video-render: init flags ask for the lens and the feed");
		if (api.fpv_global_init(&cfg) != FPV_OK) {
			Print("FAIL fpv_global_init: {}", lib.LastError());
			return 1;
		}
		api.fpv_world_set_raycast_callback(&GroundRaycast, nullptr);
		fpv_drone_desc desc;
		api.fpv_drone_desc_defaults(&desc);
		desc.position[2] = 0.2f * kUnitsPerMeter;
		fpv_drone* drone = nullptr;
		if (api.fpv_drone_create(&desc, &drone) != FPV_OK) {
			Print("FAIL fpv_drone_create: {}", lib.LastError());
			api.fpv_global_terminate();
			return 1;
		}
		auto          frame = std::make_unique<fpv_frame>();
		fpv_result    r = FPV_OK;
		std::uint32_t firstField = 0;
		for (int i = 0; i < 60 && r == FPV_OK; ++i) {
			r = fpvcore::FlightInput::Advance(api, drone, *frame);
			if (i == 0) {
				firstField = frame->video_feed.field;
			}
		}
		Check(r == FPV_OK, "video-render: 60 ticks");
		auto snap = std::make_unique<fpvcore::Video::Snapshot>();
		fpvcore::Video::Copy(*frame, *snap);
		int nonZero = 0;
		for (std::uint32_t i = 0; i < snap->feed.line_count * 8; ++i) {
			nonZero += snap->feed.lines[i] != 0 ? 1 : 0;
		}
		Print("video-render: flags 0x{:X} system {} raster {}x{} aspect {:.3f} lines {} ({} non-zero bytes) field {} -> {} lens k1 {:.3f} k2 {:.3f} "
			  "zoom {:.3f} fov {:.1f}",
			snap->feed.flags, snap->feed.system, snap->feed.raster_width, snap->feed.raster_height, snap->feed.picture_aspect, snap->feed.line_count,
			nonZero, firstField, snap->feed.field, snap->k1, snap->k2, snap->zoom, frame->camera.fov_y_degrees);
		Check(snap->Flags() != 0, "video-render: frame.video_feed.flags is set (the effects are on by default)");
		Check(snap->feed.raster_width > 0 && snap->feed.raster_height > 0 && snap->feed.picture_aspect > 0.0f, "video-render: raster and picture aspect");
		Check(snap->feed.field != firstField, "video-render: the field counter runs");
		if (snap->feed.system != FPV_VIDEO_DIGITAL) {
			Check(snap->feed.line_count > 0 && nonZero > 0, "video-render: analog feed -> lines[] is not empty");
		}
		Check(snap->k1 != 0.0f || snap->k2 != 0.0f, "video-render: the fisheye is on by default (k1 or k2 not 0)");
		Check(!snap->Identity(), "video-render: the plugin draws the pass");

		Check(api.fpv_drone_delete(drone) == FPV_OK, "video-render: fpv_drone_delete");
		api.fpv_world_set_raycast_callback(nullptr, nullptr);
		api.fpv_global_terminate();
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// ---- game-controls (no DLL) ----------------------------------------------------

	int RunGameControls()
	{
		namespace G = fpvcore::GameControls;
		const auto descs = G::Descriptors(kControlNames);
		Check(descs.size() == 2, "game controls: two controls are declared (Exit FPV, Reset drone)");
		Check(descs[0].id != 0 && descs[1].id != 0 && descs[0].id != descs[1].id, "game controls: ids are non-zero and unique");
		Check(std::string(descs[0].name) != descs[1].name && std::string(descs[0].name).starts_with("skyrimfpv."),
			"game controls: names are unique and prefixed with the game");
		Check(std::string(descs[0].name) == kControlNames.exit && std::string(descs[1].name) == kControlNames.reset,
			"game controls: the names are the ones the consumer gives");
		Check(std::string(descs[0].label) == "Exit FPV" && std::string(descs[1].label) == "Reset drone", "game controls: labels");
		for (const auto& d : descs) {
			Check(d.struct_size == sizeof(fpv_control_desc) && d.kind == FPV_CONTROL_INSTANT && d.key == 0 && d.gamepad_button == FPV_GAMEPAD_NONE,
				"game controls: instant action, no default key or button (Home and R stay the keys)");
		}
		Check(G::Decide(0, 0) == G::Request{}, "game controls: no press -> nothing");
		Check(G::Decide(1, 0) == G::Request{ true, false }, "game controls: Exit press -> exit");
		Check(G::Decide(0, 3) == G::Request{ false, true }, "game controls: Reset presses -> one reset");
		Check(G::Decide(1, 1) == G::Request{ true, false }, "game controls: exit and reset on one frame -> exit only");
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// ---- libfpv version check --------------------------------------------------------

	int RunVersion()
	{
		namespace V = fpvcore::VersionCore;
		const V::Version built{ 1, 1, 3 };
		const auto       p = V::Parse("1.2.30");
		Check(p && *p == V::Version{ 1, 2, 30 }, "version: a plain version parses");
		const auto suffix = V::Parse("2.0.1-rc1");
		Check(suffix && *suffix == V::Version{ 2, 0, 1 }, "version: a suffix after the patch number is allowed");
		Check(!V::Parse(""), "version: empty text does not parse");
		Check(!V::Parse("1.2"), "version: two numbers do not parse");
		Check(!V::Parse("a.b.c"), "version: letters do not parse");
		Check(!V::Parse("1.2.3.4"), "version: a fourth number does not parse");
		Check(!V::Parse("1..3"), "version: an empty part does not parse");
		Check(!V::Parse("1.2.3x"), "version: junk after the patch number does not parse");
		Check(V::Compare(built, built) == V::Verdict::kSame, "version: the same version is the same");
		Check(V::Compare(V::Version{ 1, 1, 4 }, built) == V::Verdict::kDiffers, "version: a patch difference is a difference");
		Check(V::Compare(V::Version{ 1, 3, 0 }, built) == V::Verdict::kDiffers, "version: a minor difference is a difference");
		Check(V::Compare(V::Version{ 2, 1, 3 }, built) == V::Verdict::kDiffers, "version: another major version differs (a warning only)");
		Check(V::Compare(std::nullopt, built) == V::Verdict::kUnreadable, "version: no version is unreadable");
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// ---- game-controls-dll ---------------------------------------------------------

	// libfpv accepts the declaration after init. A host cannot inject a radio switch into
	// libfpv, but a key that the player gave a control counts as a press, so the test gives
	// each control a key (the production controls have none) and sends it like the plugin does.
	void PressKey(const fpvcore::LibFpvApi& a_api, int a_key)
	{
		a_api.fpv_input_key(a_key, 1);
		a_api.fpv_step(0.01f);
		a_api.fpv_input_key(a_key, 0);
		a_api.fpv_step(0.01f);
	}

	int RunGameControlsDll(const DropArgs& args)
	{
		namespace G = fpvcore::GameControls;
		fpvcore::LibFpv lib;
		std::string  error;
		if (!lib.Load(args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		std::filesystem::create_directories(args.data);
		const auto dataDir = fpvcore::Utf8(args.data);
		const auto cfg = Config(api, dataDir, true);
		if (api.fpv_global_init(&cfg) != FPV_OK) {
			Print("FAIL fpv_global_init: {}", lib.LastError());
			return 1;
		}
		api.fpv_overlay_set_open(0);
		Check(api.fpv_controls_set != nullptr && api.fpv_control_poll != nullptr, "game controls: the DLL exports the controls API");
		Check(G::Declare(api, kControlNames) == FPV_OK, "game controls: fpv_controls_set accepts the plugin controls");
		Check(G::Poll(api) == G::Request{}, "game controls: nothing pressed -> no request");

		auto descs = G::Descriptors(kControlNames);
		descs[0].key = 'X';
		descs[1].key = 'Y';
		Check(api.fpv_controls_set(descs.data(), 2) == FPV_OK, "game controls: set with test keys");
		api.fpv_step(0.01f);
		PressKey(api, 'Y');
		Check(G::Poll(api) == G::Request{ false, true }, "game controls: the Reset key press -> reset request");
		Check(G::Poll(api) == G::Request{}, "game controls: a press is read once");
		PressKey(api, 'X');
		Check(G::Poll(api) == G::Request{ true, false }, "game controls: the Exit key press -> exit request");
		PressKey(api, 'X');
		PressKey(api, 'Y');
		Check(G::Poll(api) == G::Request{ true, false }, "game controls: Exit and Reset together -> exit only");
		Check(api.fpv_controls_set(nullptr, 0) == FPV_OK, "game controls: count 0 removes them");

		api.fpv_global_terminate();
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	// ---- environment (B-10) -------------------------------------------------------
	int RunEnvironment()
	{
		namespace E = fpvcore::Environment;
		const float U = kUnitsPerMeter;
		const float pi = std::numbers::pi_v<float>;

		// Water height: the game can give -FLT_MAX for no water (Skyrim: TES::GetWaterHeight).
		Check(!E::ValidWaterHeight(-3.4028235e38f) && !E::ValidWaterHeight(NAN) && !E::ValidWaterHeight(INFINITY), "no water: -FLT_MAX, NaN, inf");
		Check(E::ValidWaterHeight(-14000.0f) == -14000.0f && E::ValidWaterHeight(0.0f) == 0.0f, "a real water height is kept (also negative)");
		Check(E::UnderWater(-1.0f, 0.0f) && !E::UnderWater(1.0f, 0.0f) && !E::UnderWater(-1.0e6f, std::nullopt), "under water: below the surface only");

		// Hub to world: identity, heading 90 (east) and a roll.
		const C::Vec3 pos{ 100.0f, 200.0f, 50.0f };
		const C::Vec3 frontRight{ 5.0f, 5.0f, 0.0f };  // drone-local: right +X, forward +Y
		Check(Near(E::HubToWorld(pos, {}, frontRight), { 105.0f, 205.0f, 50.0f }, 1e-4f), "hub: identity rotation adds the local offset");
		const auto east = E::HubToWorld(pos, C::FromHeading(pi / 2.0f), frontRight);
		Check(Near(east, { 105.0f, 195.0f, 50.0f }, 1e-3f), std::format("hub: facing east, front-right is south-east of the centre {}", Str(east)));
		// Roll right by 90 deg (about the forward axis +Y): the right side goes down.
		const float   h = std::sin(pi / 4.0f);
		const C::Quat rollRight{ 0.0f, h, 0.0f, h };
		const auto    rolled = E::HubToWorld(pos, rollRight, frontRight);
		Check(Near(rolled, { 100.0f, 205.0f, 45.0f }, 1e-3f), std::format("hub: rolled right 90 deg, the right hubs are below the centre {}", Str(rolled)));
		Check(E::UnderWater(rolled.z, 47.0f) && !E::UnderWater(E::HubToWorld(pos, rollRight, { -5.0f, 5.0f, 0.0f }).z, 47.0f),
			"hub: a drone rolled into the water wets only the low side");

		// Drag: dv = -v (1 - exp(-k dt)), k = 6.
		const auto dv = E::WaterDrag({ 0.0f, 0.0f, -10.0f * U }, 0.1f);
		Check(Near(dv.z, 10.0f * U * (1.0f - std::exp(-0.6f)), 1e-3f) && dv.x == 0.0f, std::format("drag: a dive at 10 m/s loses {:.2f} m/s in 0.1 s", dv.z / U));
		const auto none = E::WaterDrag({ 1.0f, 2.0f, 3.0f }, 0.0f);
		Check(none.x == 0.0f && none.y == 0.0f && none.z == 0.0f, "drag: dt 0 gives no push");
		Check(E::kWaterDragK == 6.0f && E::kWaterDamageRate == 1.0f, "water: k = 6 / s and damage 1 / s per prop (INTEGRATION.md)");

		// Wind: the angle is where the wind comes from (heading convention), the vector is
		// where the air moves.
		const auto north = E::WeatherWind(1.0f, 0.0f, U);
		Check(Near(north, { 0.0f, -E::kWindMpsAtFull * U, 0.0f }, 1e-2f), std::format("wind: full speed from the north moves the air south {}", Str(north)));
		const auto fromEast = E::WeatherWind(0.5f, pi / 2.0f, U);
		Check(Near(fromEast, { -0.5f * E::kWindMpsAtFull * U, 0.0f, 0.0f }, 1e-2f), std::format("wind: half speed from the east moves the air west {}", Str(fromEast)));
		Check(Near(E::FromDegrees(fromEast), 90.0f, 1e-3f) && Near(E::FromDegrees(E::WeatherWind(0.3f, 3.0f * pi / 2.0f, U)), 270.0f, 1e-3f),
			"wind: FromDegrees gives the angle back");
		const auto calm = E::WeatherWind(0.0f, 1.0f, U);
		Check(C::Length(calm) == 0.0f && C::Length(E::WeatherWind(NAN, 0.0f, U)) == 0.0f, "wind: speed 0 or NaN is still air");
		Check(Near(C::Length(E::WeatherWind(2.0f, 1.0f, U)), E::kWindMpsAtFull * U, 1e-2f), "wind: the speed is clamped to 0..1");
		Check(E::WeatherWind(1.0f, 0.7f, U).z == 0.0f, "wind: horizontal only");
		Check(Near(E::WeatherWind(1.0f, 0.0f, 100.0f).y, -E::kWindMpsAtFull * 100.0f, 1e-3f), "wind: the speed uses the game's units per metre");

		// Low-pass: the first value is taken, a step reaches 63 % after one time constant.
		E::WindFilter filter;
		Check(Near(filter.Update(north, 0.016f), north, 1e-4f), "wind filter: the first sample is taken as it is");
		C::Vec3 v{};
		for (int i = 0; i < 400; ++i) {
			v = filter.Update(fromEast, 0.01f);
		}
		const float frac = 1.0f - std::exp(-1.0f);
		Check(Near(v, { fromEast.x * frac, north.y * (1.0f - frac), 0.0f }, 0.5f), std::format("wind filter: 63 % of a step after 4 s {}", Str(v)));
		filter.Reset();
		Check(Near(filter.Update(calm, 0.01f), calm, 1e-4f), "wind filter: Reset takes the next sample as it is");

		// Debounced water log: a drone at the surface flips every frame, one line per second.
		E::StateLog log{ .logged = 0 };
		Check(!log.Update(0, 10.0), "state log: the initial state 0 is not logged");
		Check(log.Update(1, 10.01) && log.Suppressed() == 0, "state log: the first change is logged at once");
		int lines = 0;
		for (int i = 1; i <= 100; ++i) {  // 1 s of 100 frames, flipping each frame
			lines += log.Update(i % 2 == 0 ? 1 : 0, 10.01 + i * 0.01) ? 1 : 0;
		}
		Check(lines <= 1, std::format("state log: 100 flips in 1 s give at most 1 line (got {})", lines));
		Check(log.Update(0, 12.0) && log.logged == 0, "state log: after the interval the current state is logged");
		Check(!log.Update(0, 20.0), "state log: an unchanged state is not logged again");

		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	int RunEnvironmentDll(const DropArgs& args)
	{
		fpvcore::LibFpv lib;
		std::string  error;
		if (!lib.Load(args.dll, error)) {
			Print("FAIL load: {}", error);
			return 1;
		}
		const auto& api = lib.Api();
		std::filesystem::create_directories(args.data);
		const auto dataDir = fpvcore::Utf8(args.data);
		const auto cfg = Config(api, dataDir, true);
		if (api.fpv_global_init(&cfg) != FPV_OK) {
			Print("FAIL fpv_global_init: {}", lib.LastError());
			return 1;
		}
		api.fpv_world_set_raycast_callback(&GroundRaycast, nullptr);
		const float    U = kUnitsPerMeter;
		fpv_drone_desc desc;
		api.fpv_drone_desc_defaults(&desc);
		desc.position[2] = 0.05f * U;  // on the ground plane
		fpv_drone* drone = nullptr;
		if (api.fpv_drone_create(&desc, &drone) != FPV_OK) {
			Print("FAIL fpv_drone_create: {}", lib.LastError());
			return 1;
		}
		fpv_frame  frame{};
		const auto tick = [&](int a_n) {
			for (int i = 0; i < a_n; ++i) {
				frame.struct_size = sizeof(frame);
				api.fpv_step(0.01f);
				api.fpv_drone_tick(drone, 0.01f, &frame);
			}
		};
		tick(60);  // past the 0.25 s damage grace of a new drone

		// Wind: the weather wind is accepted; still air again with NULL.
		fpv_wind w{};
		api.fpv_wind_defaults(&w);
		Check(w.velocity[0] == 0.0f && w.velocity[1] == 0.0f, "wind: fpv_wind_defaults gives still air");
		w.velocity[0] = 5.0f * U;
		w.turbulence = 0.0f;
		Check(api.fpv_wind_set(&w) == FPV_OK, "wind: fpv_wind_set accepts a 5 m/s east wind");
		tick(20);
		Print("wind: frame.wind = ({:.1f}, {:.1f}, {:.1f}) units/s", frame.wind[0], frame.wind[1], frame.wind[2]);
		Check(frame.wind[0] > 0.0f, "wind: frame.wind blows east (wind on in a fresh libfpv data folder)");
		w.flags = FPV_WIND_ENCLOSED;
		Check(api.fpv_wind_set(&w) == FPV_OK, "wind: FPV_WIND_ENCLOSED is accepted");
		Check(api.fpv_wind_set(nullptr) == FPV_OK, "wind: NULL (still air) is accepted");

		// Water damage on one prop: accepted, and it damages that prop (damage on in a fresh
		// libfpv data folder; the plugin never checks the setting).
		const float before = frame.motors[2].prop_damage;
		Check(api.fpv_drone_damage_props(drone, 2, 0.5f) == FPV_OK, "damage: fpv_drone_damage_props(prop 2, 0.5) is accepted");
		tick(2);
		Print("damage: prop damage {:.2f} {:.2f} {:.2f} {:.2f}", frame.motors[0].prop_damage, frame.motors[1].prop_damage, frame.motors[2].prop_damage,
			frame.motors[3].prop_damage);
		Check(frame.motors[2].prop_damage >= before + 0.49f && frame.motors[0].prop_damage < 0.01f, "damage: only prop 2 takes the damage");

		// Drag: fpv_drone_push adds a velocity change.
		const float dv[3]{ 3.0f * U, 0.0f, 0.0f };
		Check(api.fpv_drone_push(drone, dv, 0) == FPV_OK, "push: fpv_drone_push(+3 m/s east, add) is accepted");
		tick(1);
		Check(frame.velocity[0] > 2.0f * U, std::format("push: the drone moves east ({:.2f} m/s)", frame.velocity[0] / U));

		api.fpv_drone_delete(drone);
		api.fpv_global_terminate();
		Print("{} ({} failures)", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
		return g_failures == 0 ? 0 : 1;
	}

	int Usage()
	{
		Print("usage: fpvcore-harness coords | flight | overlay | osd | video | game-controls | version | environment | settings --scratch <dir> | skip <reason> | drop|cycle|... --dll <libfpv.dll> --timing manual|thread --data <dir> [--optional]");
		return 2;
	}
}

int main(int argc, char** argv)
{
	const std::vector<std::string_view> args(argv + 1, argv + argc);
	if (args.empty()) {
		return Usage();
	}
	const auto value = [&](std::string_view a_name) -> std::string {
		for (std::size_t i = 1; i + 1 < args.size(); ++i) {
			if (args[i] == a_name) {
				return std::string(args[i + 1]);
			}
		}
		return {};
	};
	const auto flag = [&](std::string_view a_name) { return std::find(args.begin(), args.end(), a_name) != args.end(); };

	if (args[0] == "coords") {
		return RunCoords();
	}
	if (args[0] == "flight") {
		return RunFlight();
	}
	if (args[0] == "overlay") {
		return RunOverlay();
	}
	if (args[0] == "osd") {
		return RunOsd();
	}
	if (args[0] == "video") {
		return RunVideo();
	}
	if (args[0] == "environment") {
		return RunEnvironment();
	}
	if (args[0] == "game-controls") {
		return RunGameControls();
	}
	if (args[0] == "version") {
		return RunVersion();
	}
	if (args[0] == "skip") {
		Print("SKIPPED: {}", args.size() > 1 ? args[1] : std::string_view{ "no reason given" });
		return kSkip;
	}
	if (args[0] == "settings") {
		const auto scratch = value("--scratch");
		return scratch.empty() ? Usage() : RunSettings(scratch);
	}
	if (args[0] == "drop" || args[0] == "cycle" || args[0] == "input-cycle" || args[0] == "flight-mode" || args[0] == "device-input" ||
		args[0] == "game-controls-dll" || args[0] == "overlay-render" || args[0] == "osd-render" || args[0] == "video-render" || args[0] == "environment-dll") {
		DropArgs drop;
		drop.dll = value("--dll");
		drop.data = value("--data");
		const auto timing = value("--timing");
		drop.optional = flag("--optional");
		if (drop.dll.empty() || drop.data.empty() || (timing != "manual" && timing != "thread")) {
			return Usage();
		}
		drop.manual = timing == "manual";
		if (args[0] == "device-input") {
			return RunDeviceInput(drop);
		}
		if (args[0] == "game-controls-dll") {
			return RunGameControlsDll(drop);
		}
		if (args[0] == "overlay-render") {
			return RunOverlayRender(drop);
		}
		if (args[0] == "environment-dll") {
			return RunEnvironmentDll(drop);
		}
		if (args[0] == "video-render") {
			return RunVideoRender(drop);
		}
		if (args[0] == "osd-render") {
			return RunOsdRender(drop);
		}
		return args[0] == "flight-mode" ? RunFlightMode(drop) : args[0] == "input-cycle" ? RunInputCycle(drop) : args[0] == "drop" ? RunDrop(drop) : RunCycle(drop);
	}
	return Usage();
}
