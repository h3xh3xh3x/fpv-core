#pragma once

#include "Coords.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

// Game-free math of the FPV view (docs/fpv-flight.md). The plugin and the harness use it.
namespace fpvcore::FlightMath
{
	using Coords::Vec3;

	// The largest frame time that goes to fpv_drone_tick, seconds. A hitch, a load or the
	// first frame after a pause gives a longer real time; libfpv then catches up 0.1 s only.
	inline constexpr float kMaxFrameDt = 0.1f;

	[[nodiscard]] inline float Radians(float a_deg) noexcept { return a_deg * std::numbers::pi_v<float> / 180.0f; }
	[[nodiscard]] inline float Degrees(float a_rad) noexcept { return a_rad * 180.0f / std::numbers::pi_v<float>; }

	// A game FOV that is the horizontal FOV of a picture with a fixed aspect ratio (Hor+),
	// in degrees, from libfpv's vertical FOV. a_aspect: width / height of that reference
	// picture. Skyrim's worldFOV uses 16:9 (docs/re/libfpv-feasibility.md, section 10).
	// horizontal = 2 atan(tan(fov_y / 2) * a_aspect).
	[[nodiscard]] inline float WorldFovFromVertical(float a_fovYDeg, float a_aspect) noexcept
	{
		return Degrees(2.0f * std::atan(std::tan(0.5f * Radians(a_fovYDeg)) * a_aspect));
	}

	// The inverse: fov_y = 2 atan(tan(horizontal / 2) / a_aspect).
	[[nodiscard]] inline float VerticalFromWorldFov(float a_worldFovDeg, float a_aspect) noexcept
	{
		return Degrees(2.0f * std::atan(std::tan(0.5f * Radians(a_worldFovDeg)) / a_aspect));
	}

	// Real (host) seconds since the last tick -> frame_dt for fpv_drone_tick. Not finite or
	// negative gives 0; more than a_max gives a_max.
	[[nodiscard]] inline float ClampFrameDt(float a_seconds, float a_max = kMaxFrameDt) noexcept
	{
		if (!std::isfinite(a_seconds) || a_seconds < 0.0f) {
			return 0.0f;
		}
		return std::min(a_seconds, a_max);
	}

	// Row-major, m[row][column] (the layout of Gamebryo's NiMatrix3). A vector v in the local frame is
	// M * v in the parent frame, so column c is the local axis c in parent coordinates.
	struct Mat3
	{
		float m[3][3]{ { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } };

		[[nodiscard]] Vec3 Column(int a_c) const noexcept { return { m[0][a_c], m[1][a_c], m[2][a_c] }; }
		void               SetColumn(int a_c, const Vec3& a_v) noexcept
		{
			m[0][a_c] = a_v.x;
			m[1][a_c] = a_v.y;
			m[2][a_c] = a_v.z;
		}
	};

	[[nodiscard]] inline Mat3 Mul(const Mat3& a, const Mat3& b) noexcept
	{
		Mat3 out;
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				out.m[r][c] = a.m[r][0] * b.m[0][c] + a.m[r][1] * b.m[1][c] + a.m[r][2] * b.m[2][c];
			}
		}
		return out;
	}

	[[nodiscard]] inline Vec3 Mul(const Mat3& a, const Vec3& v) noexcept
	{
		return { a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z, a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
			a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z };
	}

	[[nodiscard]] inline Mat3 Transpose(const Mat3& a) noexcept
	{
		Mat3 out;
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				out.m[r][c] = a.m[c][r];
			}
		}
		return out;
	}

	// The column of the game camera's world rotation that is each camera axis. The game
	// supplies it.
	struct CameraColumns
	{
		int forward{ 0 };
		int up{ 1 };
		int right{ 2 };
	};

	// Gamebryo's NiCamera: column 0 is the view direction, column 1 is screen up, column 2
	// is screen right. Verified in SkyrimSE.exe 1.7.104 (NiCamera::UpdateWorldData, the
	// worldToCam build). Another game must verify it before it uses this value.
	inline constexpr CameraColumns kGamebryoCameraColumns{ 0, 1, 2 };

	// The camera world rotation for a camera basis in world axes (libfpv's fpv_camera
	// forward and up). The result is orthonormal and right-handed: forward is normalised,
	// right = forward x up, up = right x forward. Nothing for a degenerate basis.
	[[nodiscard]] inline std::optional<Mat3> CameraRotation(const Vec3& a_forward, const Vec3& a_up, const CameraColumns& a_columns) noexcept
	{
		const auto f = Coords::Normalize(a_forward);
		if (!f) {
			return std::nullopt;
		}
		const auto r = Coords::Normalize(Coords::Cross(*f, a_up));
		if (!r) {
			return std::nullopt;
		}
		const Vec3 u = Coords::Cross(*r, *f);
		Mat3       out;
		out.SetColumn(a_columns.forward, *f);
		out.SetColumn(a_columns.up, u);
		out.SetColumn(a_columns.right, *r);
		return out;
	}

	// The camera roll in degrees: 0 = level, positive = the right side down (a right bank).
	[[nodiscard]] inline float RollDegrees(const Vec3& a_up, const Vec3& a_right) noexcept
	{
		return Degrees(std::atan2(-a_right.z, a_up.z));
	}

	// The camera node is a child (at any depth) of the camera root node. a_rootToCamera is the
	// camera's rotation relative to the root (Rroot^T * Rcamera, from the game's own world
	// transforms). To give the camera the world rotation a_camera, the root needs
	// a_camera * a_rootToCamera^T.
	[[nodiscard]] inline Mat3 RootRotationFor(const Mat3& a_camera, const Mat3& a_rootToCamera) noexcept
	{
		return Mul(a_camera, Transpose(a_rootToCamera));
	}

	[[nodiscard]] inline bool Finite(const Vec3& a_v) noexcept { return std::isfinite(a_v.x) && std::isfinite(a_v.y) && std::isfinite(a_v.z); }

	[[nodiscard]] inline bool Finite(const Mat3& a_m) noexcept
	{
		for (const auto& row : a_m.m) {
			for (const float v : row) {
				if (!std::isfinite(v)) {
					return false;
				}
			}
		}
		return true;
	}

	// Finite, and a_m^T * a_m is the identity within a_tolerance (a rotation, maybe a reflection).
	[[nodiscard]] inline bool IsRotation(const Mat3& a_m, float a_tolerance = 1e-3f) noexcept
	{
		if (!Finite(a_m)) {
			return false;
		}
		const auto p = Mul(Transpose(a_m), a_m);
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				if (std::fabs(p.m[r][c] - (r == c ? 1.0f : 0.0f)) > a_tolerance) {
					return false;
				}
			}
		}
		return true;
	}

	// The NiCamera's rotation and offset relative to the camera root (root frame, unscaled).
	struct CameraRelation
	{
		Mat3 rotate{};
		Vec3 offset{};
	};

	// The plugin reads the relation from the game's world transforms each frame, and these
	// transforms are the result of its own last write. One non-finite value (a NaN pose, a
	// NaN node) would then stay in the relation and in each later write: the camera would
	// stay NaN (a black world) also when the pose is good again. This keeps the last good
	// relation and gives it when the live one is not finite or not a rotation.
	class RelationGuard
	{
	public:
		void Reset() noexcept { m_last.reset(); }

		// The relation to use, or nothing (no good relation was seen yet).
		[[nodiscard]] std::optional<CameraRelation> Use(const CameraRelation& a_live) noexcept
		{
			if (IsRotation(a_live.rotate) && Finite(a_live.offset)) {
				m_last = a_live;
				return a_live;
			}
			return m_last;
		}

	private:
		std::optional<CameraRelation> m_last;
	};

	// The camera root's world transform that gives the NiCamera the world pose (a_camera,
	// a_position). a_rootScale: the root's world scale. Nothing when a value is not finite.
	struct RootPlacement
	{
		Mat3 rotate{};
		Vec3 translate{};
	};

	[[nodiscard]] inline std::optional<RootPlacement> PlaceRoot(const Mat3& a_camera, const Vec3& a_position, const CameraRelation& a_relation,
		float a_rootScale) noexcept
	{
		if (!std::isfinite(a_rootScale) || a_rootScale == 0.0f || !Finite(a_camera) || !Finite(a_position)) {
			return std::nullopt;
		}
		RootPlacement out;
		out.rotate = RootRotationFor(a_camera, a_relation.rotate);
		const Vec3 off = Mul(out.rotate, a_relation.offset);
		out.translate = { a_position.x - off.x * a_rootScale, a_position.y - off.y * a_rootScale, a_position.z - off.z * a_rootScale };
		if (!Finite(out.rotate) || !Finite(out.translate)) {
			return std::nullopt;
		}
		return out;
	}

	// The angle in degrees of the rotation from a to b (0 = the same rotation).
	[[nodiscard]] inline float RotationAngleDegrees(const Mat3& a, const Mat3& b) noexcept
	{
		// atan2 of the sine (skew part) and cosine (trace) parts: acos loses precision near 0.
		const auto  d = Mul(Transpose(a), b);
		const float c = 0.5f * (d.m[0][0] + d.m[1][1] + d.m[2][2] - 1.0f);
		const Vec3  k{ d.m[2][1] - d.m[1][2], d.m[0][2] - d.m[2][0], d.m[1][0] - d.m[0][1] };
		const float s = 0.5f * std::sqrt(k.x * k.x + k.y * k.y + k.z * k.z);
		return Degrees(std::atan2(s, c));
	}

	// The frustum planes at distance 1 (NiFrustum left, right, top, bottom) for a vertical
	// FOV and an aspect ratio (width / height). Hor+: the vertical FOV stays.
	struct Frustum
	{
		float left{ 0.0f };
		float right{ 0.0f };
		float top{ 0.0f };
		float bottom{ 0.0f };
	};

	[[nodiscard]] inline Frustum FrustumFor(float a_fovYDeg, float a_aspect) noexcept
	{
		const float t = std::tan(0.5f * Radians(a_fovYDeg));
		return { -t * a_aspect, t * a_aspect, t, -t };
	}
}
