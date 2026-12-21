#pragma once

#include <cstdint>
#include <utility>

// Game-free logic of GamepadControls: moves a mapping array out of the game and back.
// Array: any movable container with empty() and clear() (RE::BSTArray in the game,
// std::vector in the harness). Only move assignment is used.
namespace fpvcore
{
	template <class Array>
	class GamepadGate
	{
	public:
		enum class Result : std::uint8_t
		{
			kNothing,     // already in that state
			kNoContext,   // no live array: nothing changed (Restore drops the saved array)
			kDone,        // suppressed, or restored
			kGameRebuilt  // Restore: the game filled the live array again; its new one stays
		};

		Result Suppress(Array* a_live)
		{
			if (_suppressed) {
				return Result::kNothing;
			}
			if (!a_live) {
				return Result::kNoContext;
			}
			_saved = std::move(*a_live);
			a_live->clear();
			_suppressed = true;
			return Result::kDone;
		}

		Result Restore(Array* a_live)
		{
			if (!_suppressed) {
				return Result::kNothing;
			}
			_suppressed = false;
			if (!a_live || !a_live->empty()) {
				// Move-assign, not move-construct: RE::BSTArray's move constructor is a
				// shallow copy that does not empty the source.
				Array drop;
				drop = std::move(_saved);
				_saved.clear();
				return a_live ? Result::kGameRebuilt : Result::kNoContext;
			}
			*a_live = std::move(_saved);
			_saved.clear();
			return Result::kDone;
		}

		[[nodiscard]] bool         IsSuppressed() const noexcept { return _suppressed; }
		[[nodiscard]] const Array& Saved() const noexcept { return _saved; }

	private:
		Array _saved{};
		bool  _suppressed{ false };
	};
}
