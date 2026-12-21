#pragma once

#include <libfpv.h>

#include <cmath>
#include <optional>

// World conventions of the host game and their mapping to libfpv. Game-free: the
// plugin and the harness use the same values.
//
// The core uses this axis convention: +X east, +Y north, +Z up (right-handed, east x
// north = up), and a heading of 0 = north that turns clockwise seen from above. Skyrim
// uses this convention. A consumer for a different game must make sure that its game
// uses it too. The scale (game units per metre) is a value of the game: the consumer
// supplies it (see System).
namespace fpvcore::Coords
{
	// The libfpv coordinate system for the axis convention above, with the game's scale.
	// An observer who faces north has east on the right and up above the head:
	// right = +X, up = +Z, forward = +Y. With forward = +Y, the identity rotation
	// faces north, which is heading 0.
	// a_unitsPerMeter: game units per metre. Skyrim: 1 / 0.0142875 (the Havok scale,
	// bhkWorld::GetWorldScale), about 70.
	[[nodiscard]] constexpr fpv_coord_system System(float a_unitsPerMeter) noexcept
	{
		return { FPV_AXIS_POS_X, FPV_AXIS_POS_Z, FPV_AXIS_POS_Y, a_unitsPerMeter };
	}

	struct Vec3
	{
		float x{ 0.0f };
		float y{ 0.0f };
		float z{ 0.0f };
	};

	// libfpv order: x, y, z, w.
	struct Quat
	{
		float x{ 0.0f };
		float y{ 0.0f };
		float z{ 0.0f };
		float w{ 1.0f };
	};

	[[nodiscard]] inline Vec3 Cross(const Vec3& a, const Vec3& b) noexcept
	{
		return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
	}

	[[nodiscard]] inline float Dot(const Vec3& a, const Vec3& b) noexcept
	{
		return a.x * b.x + a.y * b.y + a.z * b.z;
	}

	[[nodiscard]] inline float Length(const Vec3& a) noexcept
	{
		return std::sqrt(Dot(a, a));
	}

	// The unit vector of a_v, or nothing when a_v has no usable length.
	[[nodiscard]] inline std::optional<Vec3> Normalize(const Vec3& a_v) noexcept
	{
		const float len = Length(a_v);
		if (!(len > 1e-6f) || !std::isfinite(len)) {
			return std::nullopt;
		}
		return Vec3{ a_v.x / len, a_v.y / len, a_v.z / len };
	}

	// A hit normal for libfpv: unit length and facing the ray origin (libfpv.h,
	// fpv_raycast_hit). A normal that points along the ray is turned round. Nothing
	// when the normal has no usable length.
	[[nodiscard]] inline std::optional<Vec3> FaceRayOrigin(const Vec3& a_normal, const Vec3& a_dir) noexcept
	{
		auto n = Normalize(a_normal);
		if (n && Dot(*n, a_dir) > 0.0f) {
			*n = { -n->x, -n->y, -n->z };
		}
		return n;
	}

	// v' = q v q*, for a unit quaternion.
	[[nodiscard]] inline Vec3 Rotate(const Quat& q, const Vec3& v) noexcept
	{
		const Vec3 u{ q.x, q.y, q.z };
		const Vec3 t = Cross(u, v);
		const Vec3 t2{ 2.0f * t.x, 2.0f * t.y, 2.0f * t.z };
		const Vec3 c = Cross(u, t2);
		return { v.x + q.w * t2.x + c.x, v.y + q.w * t2.y + c.y, v.z + q.w * t2.z + c.z };
	}

	// Heading (radians, for example the angle z of a Bethesda TESObjectREFR): 0 = north, a positive angle turns
	// clockwise seen from above (towards east). A rotation about +Z by a positive angle is
	// counter-clockwise seen from above (right-handed), so heading h is a rotation by -h.
	[[nodiscard]] inline Quat FromHeading(float a_heading) noexcept
	{
		const float half = -0.5f * a_heading;
		return { 0.0f, 0.0f, std::sin(half), std::cos(half) };
	}

	// The horizontal unit vector of a heading.
	[[nodiscard]] inline Vec3 HeadingForward(float a_heading) noexcept
	{
		return { std::sin(a_heading), std::cos(a_heading), 0.0f };
	}

	// The heading of a horizontal direction (the inverse of HeadingForward).
	[[nodiscard]] inline float HeadingOf(const Vec3& a_dir) noexcept
	{
		return std::atan2(a_dir.x, a_dir.y);
	}

	// The local axes of a drone or camera rotation, in world coordinates.
	[[nodiscard]] inline Vec3 LocalUp(const Quat& q) noexcept { return Rotate(q, { 0.0f, 0.0f, 1.0f }); }
	[[nodiscard]] inline Vec3 LocalForward(const Quat& q) noexcept { return Rotate(q, { 0.0f, 1.0f, 0.0f }); }
	[[nodiscard]] inline Vec3 LocalRight(const Quat& q) noexcept { return Rotate(q, { 1.0f, 0.0f, 0.0f }); }
}
