#pragma once

#include "KeyMap.h"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

// Game-free keyboard logic of the FPV flight (docs/fpv-flight.md, "Input"):
// - which keys of the game go to libfpv, and as which libfpv key (the consumer's KeyMap);
// - a key goes down in libfpv only on a fresh press during the flight. A key that is
//   already held (when the flight starts, or after a pause) is a baseline, not a press;
// - a key that went down in libfpv always goes up in libfpv;
// - which keyboard keys are physically held, for the release rule: the game gets its
//   controls back only when no key is held.
namespace fpvcore
{
	class KeyGate
	{
	public:
		// A held key sends an event each frame. A key with no event for this time counts as
		// released (the window lost the focus, or the up event was lost).
		static constexpr double kStaleSeconds = 0.5;

		struct Edge
		{
			int  fpvKey{ 0 };  // fpv_key or an uppercase ASCII letter
			bool down{ false };

			friend bool operator==(const Edge&, const Edge&) = default;
		};

		// a_keys: the game's key codes (KeyMap.h). The gate keeps a copy of the flight table.
		explicit KeyGate(const KeyMap& a_keys) noexcept;

		// The libfpv key of a key code, or 0 when the key does not fly the drone.
		[[nodiscard]] int FpvKeyOf(std::uint32_t a_code) const noexcept;

		// One keyboard event. a_down: the key is down (value != 0). a_fresh: the key went down
		// in this event (held time 0). a_forward: the flight takes keys now (in FPV, game not
		// paused). Returns the edge to send to fpv_input_key, if any.
		[[nodiscard]] std::optional<Edge> OnEvent(std::uint32_t a_code, bool a_down, bool a_fresh, double a_now, bool a_forward);

		// Up edges for every key that is down in libfpv (a pause, the console, the end of the flight).
		[[nodiscard]] std::vector<Edge> ReleaseAll();

		// Up edges for the keys that are down in libfpv but sent no event for kStaleSeconds
		// (the up event was lost, for example when the game window lost the focus).
		[[nodiscard]] std::vector<Edge> ReleaseStale(double a_now);

		// A keyboard key is held now (any key, not only flight keys).
		[[nodiscard]] bool AnyHeld(double a_now) const noexcept;

		// The key is down in libfpv.
		[[nodiscard]] bool IsForwarded(std::uint32_t a_code) const noexcept;

	private:
		std::array<int, KeyMap::kCodes> _keys{};
		std::array<double, 256> _lastDown{};  // time of the last down event; < 0 = up
		std::array<bool, 256>   _forwarded{};
		bool                    _init{ false };

		void Init() noexcept;
	};
}
