#pragma once

#include "OverlayCore.h"

#include <libfpv.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>

// Game-free parts of libfpv's lens and video feed (skyrim-fpv docs/fpv-flight.md, "Lens and
// video feed"). libfpv gives the parameters in fpv_frame (camera.distortion_*, video_feed);
// the plugin draws them with a D3D11 port of libfpv's reference renderer
// (libfpv docs/renderers/fpv_video_d3d9.h; skyrim-fpv src/shaders/VideoFeed.hlsl).
namespace fpvcore::Video
{
	// fpv_global_config.flags for the lens and the video feed. libfpv reads them only at the
	// first init. With a renderer that can draw them, the plugin asks for both
	// (INTEGRATION.md: pass FPV_INIT_VIDEO_FEED once the port works). Without one, it keeps
	// FPV_INIT_NO_LENS_DISTORTION, so libfpv does not widen the FOV for a lens nobody draws
	// and F8 > Camera shows the video feed as unavailable.
	[[nodiscard]] constexpr std::uint32_t InitFlags(std::uint32_t a_base, bool a_rendererAvailable, bool a_iniEnabled) noexcept
	{
		const std::uint32_t lensVideo = FPV_INIT_NO_LENS_DISTORTION | FPV_INIT_VIDEO_FEED;
		a_base &= ~lensVideo;
		return a_rendererAvailable && a_iniEnabled ? a_base | FPV_INIT_VIDEO_FEED : a_base | FPV_INIT_NO_LENS_DISTORTION;
	}

	// The copy of one frame's lens and video feed for the render thread.
	struct Snapshot
	{
		float          k1{ 0.0f };
		float          k2{ 0.0f };
		float          zoom{ 1.0f };
		fpv_video_feed feed{};               // the fields the frame's struct_size covers; 0 after them
		bool           hasUpset{ false };    // chroma_boost .. hue_sweep are in the frame
		bool           hasShown{ false };    // display_aspect is in the frame
		bool           hasOsdRows{ false };  // osd_rows is in the frame
		std::uint8_t   osd[FPV_OSD_ROWS * FPV_OSD_COLS]{};
		// The OSD goes into the analog signal (FPV_VIDEO_FEED_OSD_IN_SIGNAL) instead of over the
		// picture, with this font (FPV_TEXTURE_OSD_FONT).
		bool                                        osdInSignal{ false };
		std::shared_ptr<const Overlay::TextureCopy> font;

		// fpv_video_d3d9_flags: 0 from a libfpv that fills no video_feed.
		[[nodiscard]] std::uint32_t Flags() const noexcept { return feed.flags; }
		// The lens has nothing to do and the feed is off: the frame stays as the game drew it.
		[[nodiscard]] bool Identity() const noexcept { return feed.flags == 0 && k1 == 0.0f && k2 == 0.0f && zoom == 1.0f; }
	};

	// Copies the lens and video feed fields of a frame. A frame from an older libfpv (a smaller
	// struct_size) leaves the fields it does not have at 0, as fpv_video_d3d9.h checks.
	inline void Copy(const fpv_frame& a_frame, Snapshot& a_out)
	{
		a_out.k1 = a_frame.camera.distortion_k1;
		a_out.k2 = a_frame.camera.distortion_k2;
		a_out.zoom = a_frame.camera.distortion_zoom > 0.0f ? a_frame.camera.distortion_zoom : 1.0f;
		std::memcpy(a_out.osd, a_frame.osd, sizeof(a_out.osd));
		a_out.feed = {};
		constexpr std::size_t base = offsetof(fpv_frame, video_feed);
		const std::size_t     size = a_frame.struct_size;
		// fpv_video_d3d9_flags: a frame without chroma_boost fills no video_feed.
		if (size < base + offsetof(fpv_video_feed, chroma_boost)) {
			a_out.hasUpset = a_out.hasShown = a_out.hasOsdRows = false;
			return;
		}
		const std::size_t have = std::min(size - base, sizeof(fpv_video_feed));
		std::memcpy(&a_out.feed, &a_frame.video_feed, have);
		a_out.hasUpset = size >= base + offsetof(fpv_video_feed, hue_sweep) + sizeof(float);
		a_out.hasShown = size >= base + offsetof(fpv_video_feed, display_aspect) + sizeof(float);
		a_out.hasOsdRows = size >= base + offsetof(fpv_video_feed, osd_rows) + sizeof(std::uint32_t);
		a_out.feed.line_count = std::min<std::uint32_t>(a_out.feed.line_count, FPV_VIDEO_MAX_LINES);
	}

	// fpv_video_d3d9__osd_rows: the OSD rows an analog picture shows.
	[[nodiscard]] inline int OsdRows(const Snapshot& a_snap) noexcept
	{
		if (a_snap.hasOsdRows && a_snap.feed.osd_rows) {
			return a_snap.feed.osd_rows < FPV_OSD_ROWS ? 13 : FPV_OSD_ROWS;
		}
		return a_snap.feed.system == FPV_VIDEO_PAL ? FPV_OSD_ROWS : 13;
	}

	// fpv_video_d3d9_draw: the OSD goes into the signal only for an analog feed whose flags ask
	// for it, and only when the OSD shows at all (bOsd, no OSD disable switch, no game menu).
	// Otherwise the OSD draw data goes over the picture.
	[[nodiscard]] constexpr bool OsdInSignal(std::uint32_t a_flags, std::uint32_t a_system, bool a_osdShown) noexcept
	{
		return a_osdShown && a_flags != 0 && a_system != FPV_VIDEO_DIGITAL && (a_flags & FPV_VIDEO_FEED_OSD_IN_SIGNAL) != 0;
	}

	struct Uv
	{
		float x;
		float y;
	};

	// The lens: the scene texture coordinate for picture coordinate a_p (0..1, y up), as
	// sceneUv() in src/shaders/VideoFeed.hlsl and fpv_video_d3d9.h. r = 1 at the corners.
	// Outside 0..1 the shader draws black. The result keeps y up.
	[[nodiscard]] inline Uv LensSceneUv(Uv a_p, float a_picAspect, float a_sceneAspect, float a_k1, float a_k2, float a_zoom) noexcept
	{
		const float n = 0.5f * std::sqrt(a_picAspect * a_picAspect + 1.0f);
		const float sx = a_picAspect / n;
		const float sy = 1.0f / n;
		const float cx = (a_p.x - 0.5f) * sx;
		const float cy = (a_p.y - 0.5f) * sy;
		const float r2 = cx * cx + cy * cy;
		const float f = (1.0f + a_k1 * r2 + a_k2 * r2 * r2) / a_zoom;
		float       dx = cx * f / sx;
		float       dy = cy * f / sy;
		const float s = a_picAspect / a_sceneAspect;
		if (s <= 1.0f) {
			dx *= s;
		} else {
			dy /= s;
		}
		return { dx + 0.5f, dy + 0.5f };
	}

	// What the render thread does with a snapshot this frame.
	struct Conditions
	{
		bool enabled{ false };     // bVideoEffects, libfpv asked for VIDEO_FEED, the renderer exists
		bool flying{ false };      // a drone exists, the view is FPV, no exit is pending
		bool frameValid{ false };  // fpv_drone_tick gave a frame in this Main frame
		bool gameMenu{ false };    // a pausing menu or the console is open
	};

	// Publish while flying in FPV with no game menu. A paused frame (no new tick) keeps the
	// last snapshot, as the goggles hold their picture; a menu or the flight end clears it.
	[[nodiscard]] constexpr bool Keep(const Conditions& a_now) noexcept { return a_now.enabled && a_now.flying && !a_now.gameMenu; }

	// The latest snapshot for the render thread (same pattern as Overlay::SnapshotBuffer).
	class SnapshotBuffer
	{
	public:
		void Publish(std::shared_ptr<const Snapshot> a_snapshot)
		{
			const std::scoped_lock guard(_lock);
			_latest = std::move(a_snapshot);
		}

		bool Clear()
		{
			const std::scoped_lock guard(_lock);
			const bool             had = _latest != nullptr;
			_latest.reset();
			return had;
		}

		[[nodiscard]] std::shared_ptr<const Snapshot> Latest() const
		{
			const std::scoped_lock guard(_lock);
			return _latest;
		}

	private:
		mutable std::mutex              _lock;
		std::shared_ptr<const Snapshot> _latest;
	};
}
