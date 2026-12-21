#pragma once

#include "Coords.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

// Water and wind for libfpv (docs/fpv-flight.md, "Water and wind"; libfpv
// docs/INTEGRATION.md, "Damage" and "Wind"). Game-free: the plugin and the harness use it.
namespace fpvcore::Environment
{
	// INTEGRATION.md, "Water and other liquids": drag k about 6 per second, prop damage
	// about 1 per second for each hub under the surface.
	inline constexpr float kWaterDragK = 6.0f;
	inline constexpr float kWaterDamageRate = 1.0f;

	// The weather's wind speed is 0..1 (Skyrim: Sky::windSpeed = TESWeather windSpeed / 255).
	// 1.0 is a storm: INTEGRATION.md gives 10-12 m/s for a storm, 5-8 m/s for a breezy
	// cloudy day.
	inline constexpr float kWindMpsAtFull = 10.0f;
	// Time constant of the low-pass on the wind vector, seconds. The wind angle of the game
	// can change in one step when the weather changes (Skyrim: Sky::windAngle;
	// INTEGRATION.md: low-pass over a few seconds).
	inline constexpr float kWindSmoothing = 4.0f;

	// The game can give a very large or not finite water height when there is no water
	// (Skyrim: TES::GetWaterHeight gives -FLT_MAX).
	[[nodiscard]] inline std::optional<float> ValidWaterHeight(float a_height) noexcept
	{
		if (!std::isfinite(a_height) || a_height < -1.0e30f || a_height > 1.0e30f) {
			return std::nullopt;
		}
		return a_height;
	}

	[[nodiscard]] inline bool UnderWater(float a_z, std::optional<float> a_waterZ) noexcept
	{
		return a_waterZ && a_z < *a_waterZ;
	}

	// A motor hub in the world: frame.position + rotate(frame.rotation, motors[i].position).
	[[nodiscard]] inline Coords::Vec3 HubToWorld(const Coords::Vec3& a_position, const Coords::Quat& a_rotation, const Coords::Vec3& a_local) noexcept
	{
		const auto r = Coords::Rotate(a_rotation, a_local);
		return { a_position.x + r.x, a_position.y + r.y, a_position.z + r.z };
	}

	// fpv_drone_push(drone, dv, 0): dv = -velocity * (1 - exp(-k * dt)).
	[[nodiscard]] inline Coords::Vec3 WaterDrag(const Coords::Vec3& a_velocity, float a_dt, float a_k = kWaterDragK) noexcept
	{
		if (!(a_dt > 0.0f)) {
			return {};
		}
		const float f = 1.0f - std::exp(-a_k * a_dt);
		return { -a_velocity.x * f, -a_velocity.y * f, -a_velocity.z * f };
	}

	// The weather's mean wind in world coordinates, game units per second: the way the air
	// moves. a_speed01 is the wind speed (0..1). a_angle is the wind angle (radians, 0..2 pi),
	// read as the compass direction the wind comes FROM, with the heading convention of
	// Coords.h (0 = north, clockwise towards east). A north wind (0) moves the air south (-Y).
	// a_unitsPerMeter: the game's scale (Coords::System).
	[[nodiscard]] inline Coords::Vec3 WeatherWind(float a_speed01, float a_angle, float a_unitsPerMeter) noexcept
	{
		if (!std::isfinite(a_speed01) || !std::isfinite(a_angle)) {
			return {};
		}
		const float speed = std::clamp(a_speed01, 0.0f, 1.0f) * kWindMpsAtFull * a_unitsPerMeter;
		const auto  from = Coords::HeadingForward(a_angle);
		return { -from.x * speed, -from.y * speed, 0.0f };
	}

	// Exponential low-pass of the wind vector. The first sample (or a Reset) is taken as it is.
	struct WindFilter
	{
		std::optional<Coords::Vec3> value;

		void Reset() noexcept { value.reset(); }

		Coords::Vec3 Update(const Coords::Vec3& a_target, float a_dt, float a_tau = kWindSmoothing) noexcept
		{
			if (!value || !(a_tau > 0.0f)) {
				value = a_target;
				return *value;
			}
			const float a = a_dt > 0.0f ? 1.0f - std::exp(-a_dt / a_tau) : 0.0f;
			value->x += (a_target.x - value->x) * a;
			value->y += (a_target.y - value->y) * a;
			value->z += (a_target.z - value->z) * a;
			return *value;
		}
	};

	// Rate-limits a log line for a state that can flip every frame (a drone on the water
	// surface or at the shore). The state is logged when it differs from the last logged state
	// and a_interval seconds have passed since that log. Flips in between are counted.
	struct StateLog
	{
		int    logged{ -1 };  // -1 = nothing logged yet; set 0 to not log an initial state 0
		double lastTime{ 0.0 };
		int    flips{ 0 };    // changes since the last log line

		// a_state: the current state. a_now: seconds. True: write the line now; then
		// Suppressed() tells how many changes were not logged.
		bool Update(int a_state, double a_now, double a_interval = 1.0) noexcept
		{
			if (current < 0) {
				current = a_state;  // the first state is not a change
			}
			if (a_state == current) {
				if (a_state == logged || (logged >= 0 && a_now - lastTime < a_interval)) {
					return false;
				}
			} else {
				current = a_state;
				++flips;
				if (logged >= 0 && a_now - lastTime < a_interval) {
					return false;
				}
			}
			if (a_state == logged) {
				return false;
			}
			suppressed = flips > 0 ? flips - 1 : 0;
			flips = 0;
			logged = a_state;
			lastTime = a_now;
			return true;
		}

		[[nodiscard]] int Suppressed() const noexcept { return suppressed; }

		int current{ -1 };
		int suppressed{ 0 };
	};

	// The compass direction the wind comes from, degrees 0..360 (for the log).
	[[nodiscard]] inline float FromDegrees(const Coords::Vec3& a_wind) noexcept
	{
		float deg = Coords::HeadingOf({ -a_wind.x, -a_wind.y, 0.0f }) * 180.0f / std::numbers::pi_v<float>;
		if (deg < 0.0f) {
			deg += 360.0f;
		}
		return deg;
	}
}
