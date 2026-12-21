#pragma once

#include "OverlayCore.h"

#include <libfpv.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <tuple>

// Game-free parts of libfpv's Betaflight OSD (skyrim-fpv docs/fpv-flight.md, "The OSD"):
// - when the OSD shows (flight, FPV view, a valid frame, no game menu, no OSD disable switch);
// - which style libfpv draws it in (the player's libfpv choice or the INI override).
// libfpv draws the OSD itself (fpv_osd_draw_data); the plugin copies the draw data with
// Overlay::CopyDrawData and draws it with the overlay renderer, under the F8 overlay.
namespace fpvcore::Osd
{
	// iOsdStyle in the plugin's INI (Settings.h).
	inline constexpr int kStylePlayer = -1;  // the player's choice in libfpv (F8 > OSD)
	inline constexpr int kStyleAnalog = 0;
	inline constexpr int kStyleHd = 1;

	// The style for fpv_osd_draw_data. An INI override (0 or 1) wins. Else the player's choice
	// in libfpv (frame.video_feed.osd_style), when the frame has that field and the value is
	// known. Else analog, as libfpv's reference integration draws it.
	[[nodiscard]] inline fpv_osd_style SelectStyle(int a_iniStyle, const fpv_frame& a_frame) noexcept
	{
		if (a_iniStyle == kStyleAnalog) {
			return FPV_OSD_STYLE_ANALOG;
		}
		if (a_iniStyle == kStyleHd) {
			return FPV_OSD_STYLE_HD;
		}
		constexpr std::size_t kNeeded = offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, osd_style) + sizeof(std::uint32_t);
		if (a_frame.struct_size >= kNeeded && a_frame.video_feed.osd_style == FPV_OSD_STYLE_HD) {
			return FPV_OSD_STYLE_HD;
		}
		return FPV_OSD_STYLE_ANALOG;
	}

	[[nodiscard]] constexpr const char* StyleName(fpv_osd_style a_style) noexcept
	{
		return a_style == FPV_OSD_STYLE_HD ? "HD" : "analog";
	}

	struct Conditions
	{
		bool enabled{ false };      // bOsd and libfpv is ready
		bool flying{ false };       // a drone exists, the view is FPV, no exit is pending
		bool frameValid{ false };   // fpv_drone_tick gave a frame in this Main frame (after warm-up)
		bool gameMenu{ false };     // a pausing menu or the console is open
		bool osdDisabled{ false };  // frame.flags has FPV_DRONE_OSD_DISABLED
	};

	struct Decision
	{
		bool draw{ false };             // call fpv_osd_draw_data and publish its copy
		bool disabledChanged{ false };  // the OSD disable switch changed (edge, while flying)
		bool hostUiHidden{ false };     // the OSD disable switch is on: hide every host UI over the view
	};

	// The OSD shows only on a valid frame of a flight in the FPV view, never over a game menu,
	// and never while the pilot's OSD disable switch is on (INTEGRATION.md, "OSD disable
	// switch"). The switch also hides the plugin's other UI over the view.
	class StateMachine
	{
	public:
		[[nodiscard]] Decision Update(const Conditions& a_now)
		{
			Decision d;
			// The switch is known only from a frame; outside a flight it is off.
			const bool disabled = a_now.flying && (a_now.frameValid ? a_now.osdDisabled : _disabled);
			d.disabledChanged = disabled != _disabled;
			_disabled = disabled;
			d.hostUiHidden = disabled;
			d.draw = a_now.enabled && a_now.flying && a_now.frameValid && !a_now.gameMenu && !disabled;
			return d;
		}

		[[nodiscard]] bool Disabled() const noexcept { return _disabled; }

	private:
		bool _disabled{ false };
	};

	// The Main thread's side of the OSD: the state machine and the snapshot for the render
	// thread. A frame that must not show the OSD clears the snapshot at once, so the render
	// thread never draws an old OSD after a flight end, a game menu or the disable switch.
	class Publisher
	{
	public:
		[[nodiscard]] Decision Update(const Conditions& a_now)
		{
			const auto d = _state.Update(a_now);
			if (!d.draw) {
				ClearIfSet();
			}
			return d;
		}

		// A copy of this frame's fpv_osd_draw_data. Empty draw data clears the snapshot.
		void Publish(std::shared_ptr<const Overlay::DrawSnapshot> a_snapshot)
		{
			if (!a_snapshot || a_snapshot->Empty()) {
				ClearIfSet();
				return;
			}
			_snapshots.Publish(std::move(a_snapshot));
		}

		// A game menu opens (a_flightEnd false) or the flight ends (true). Returns true when a
		// snapshot was cleared. A game menu keeps the OSD disable switch state: the switch did
		// not move, so the host UI stays hidden and no switch edge is reported after the menu.
		bool Hide(bool a_flightEnd)
		{
			if (a_flightEnd) {
				std::ignore = _state.Update({});
			}
			return ClearIfSet();
		}

		[[nodiscard]] bool Disabled() const noexcept { return _state.Disabled(); }

		[[nodiscard]] std::shared_ptr<const Overlay::DrawSnapshot> Latest() const { return _snapshots.Latest(); }

	private:
		bool ClearIfSet()
		{
			if (!_snapshots.Latest()) {
				return false;
			}
			_snapshots.Clear();
			return true;
		}

		StateMachine            _state;
		Overlay::SnapshotBuffer _snapshots;
	};
}
