#include "fpvcore/KeyGate.h"

namespace fpvcore
{
	KeyGate::KeyGate(const KeyMap& a_keys) noexcept :
		_keys(a_keys.flight)
	{}

	int KeyGate::FpvKeyOf(std::uint32_t a_code) const noexcept
	{
		return a_code < _keys.size() ? _keys[a_code] : 0;
	}

	void KeyGate::Init() noexcept
	{
		if (!_init) {
			_lastDown.fill(-1.0);
			_init = true;
		}
	}

	std::optional<KeyGate::Edge> KeyGate::OnEvent(std::uint32_t a_code, bool a_down, bool a_fresh, double a_now, bool a_forward)
	{
		Init();
		if (a_code >= _lastDown.size()) {
			return std::nullopt;
		}
		_lastDown[a_code] = a_down ? a_now : -1.0;

		const int key = FpvKeyOf(a_code);
		if (key == 0) {
			return std::nullopt;
		}
		if (!a_down) {
			if (_forwarded[a_code]) {
				_forwarded[a_code] = false;
				return Edge{ key, false };
			}
			return std::nullopt;
		}
		// Down: only a fresh press during the flight. A held key is the baseline.
		if (a_forward && a_fresh && !_forwarded[a_code]) {
			_forwarded[a_code] = true;
			return Edge{ key, true };
		}
		return std::nullopt;
	}

	std::vector<KeyGate::Edge> KeyGate::ReleaseAll()
	{
		std::vector<Edge> out;
		for (std::uint32_t code = 0; code < _forwarded.size(); ++code) {
			if (_forwarded[code]) {
				_forwarded[code] = false;
				out.push_back({ FpvKeyOf(code), false });
			}
		}
		return out;
	}

	std::vector<KeyGate::Edge> KeyGate::ReleaseStale(double a_now)
	{
		std::vector<Edge> out;
		for (std::uint32_t code = 0; code < _forwarded.size(); ++code) {
			if (_forwarded[code] && (_lastDown[code] < 0.0 || a_now - _lastDown[code] > kStaleSeconds)) {
				_forwarded[code] = false;
				out.push_back({ FpvKeyOf(code), false });
			}
		}
		return out;
	}

	bool KeyGate::AnyHeld(double a_now) const noexcept
	{
		if (!_init) {
			return false;
		}
		for (const double t : _lastDown) {
			if (t >= 0.0 && a_now - t <= kStaleSeconds) {
				return true;
			}
		}
		return false;
	}

	bool KeyGate::IsForwarded(std::uint32_t a_code) const noexcept
	{
		return a_code < _forwarded.size() && _forwarded[a_code];
	}
}
