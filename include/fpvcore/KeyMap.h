#pragma once

#include <libfpv.h>

#include <array>
#include <cstdint>

// The keyboard key codes of the host game, and the libfpv key of each code.
//
// The core does not know the key codes of a game. The consumer gives a KeyMap: one table for
// the flight keys (KeyGate, Settings) and one table for the F8 overlay keys. A key code is an
// index 0..255. Codes outside the tables are not keys for libfpv.
//
// libfpv wants physical key positions (libfpv.h, fpv_key): letters and digits name a key
// position on a US QWERTY keyboard, not the label on the key. DirectInputScanCodes() gives
// the tables for DirectInput scan codes (DIK_*), which are physical positions. A game that
// gives Windows virtual-key codes (layout dependent) can convert them to scan codes first
// (MapVirtualKeyW with MAPVK_VK_TO_VSC_EX; an extended key 0xE0xx is DIK 0x80 | xx) and
// then use DirectInputScanCodes().
namespace fpvcore
{
	struct KeyMap
	{
		static constexpr std::uint32_t kCodes = 256;

		std::array<int, kCodes> flight{};   // flight keys: fpv_key or an uppercase ASCII letter, 0 = none
		std::array<int, kCodes> overlay{};  // F8 overlay keys: fpv_key or an ASCII letter or digit, 0 = none

		// The libfpv key of a code for the flight, or 0 when the key does not fly the drone.
		[[nodiscard]] constexpr int Flight(std::uint32_t a_code) const noexcept { return a_code < kCodes ? flight[a_code] : 0; }

		// The libfpv key of a code for the overlay (navigation, text editing, shortcuts and the
		// toggle key), or 0. Typed characters go separately as text.
		[[nodiscard]] constexpr int Overlay(std::uint32_t a_code) const noexcept { return a_code < kCodes ? overlay[a_code] : 0; }
	};

	namespace KeyMaps
	{
		// DirectInput scan codes (DIK_*). Skyrim's keyboard events give these codes.
		[[nodiscard]] constexpr KeyMap DirectInputScanCodes() noexcept
		{
			KeyMap m;

			// libfpv's keyboard flight mapping (extern/libfpv/README.md, src/client/input/input.cpp):
			// W/S throttle, A/D yaw, arrows pitch and roll, Enter arm, T turtle, B beeper.
			// F1..F12: libfpv's overlay toggle key (F8 by default; the player can choose another
			// key in the overlay, libfpv decides). Not a flight key: Esc (the game's pause menu
			// while the overlay is closed; the overlay gets Esc through the overlay table).
			for (std::uint32_t code = 0x3B; code <= 0x44; ++code) {
				m.flight[code] = FPV_KEY_F1 + static_cast<int>(code - 0x3B);
			}
			m.flight[0x57] = FPV_KEY_F11;
			m.flight[0x58] = FPV_KEY_F12;
			m.flight[0x11] = 'W';
			m.flight[0x1F] = 'S';
			m.flight[0x1E] = 'A';
			m.flight[0x20] = 'D';
			m.flight[0x14] = 'T';
			m.flight[0x30] = 'B';
			m.flight[0x1C] = FPV_KEY_ENTER;
			m.flight[0xC8] = FPV_KEY_UP;
			m.flight[0xD0] = FPV_KEY_DOWN;
			m.flight[0xCB] = FPV_KEY_LEFT;
			m.flight[0xCD] = FPV_KEY_RIGHT;

			// The overlay: letters and digits by physical position (US QWERTY), as libfpv wants.
			constexpr std::uint32_t kLetterCodes[26]{ 0x1E, 0x30, 0x2E, 0x20, 0x12, 0x21, 0x22, 0x23, 0x17, 0x24, 0x25, 0x26, 0x32,
				0x31, 0x18, 0x19, 0x10, 0x13, 0x1F, 0x14, 0x16, 0x2F, 0x11, 0x2D, 0x15, 0x2C };  // A..Z
			for (int i = 0; i < 26; ++i) {
				m.overlay[kLetterCodes[i]] = 'A' + i;
			}
			for (std::uint32_t code = 0x02; code <= 0x0A; ++code) {
				m.overlay[code] = '1' + static_cast<int>(code - 0x02);
			}
			m.overlay[0x0B] = '0';
			for (std::uint32_t code = 0x3B; code <= 0x44; ++code) {
				m.overlay[code] = FPV_KEY_F1 + static_cast<int>(code - 0x3B);
			}
			m.overlay[0x01] = FPV_KEY_ESCAPE;
			m.overlay[0x0F] = FPV_KEY_TAB;
			m.overlay[0x1C] = FPV_KEY_ENTER;
			m.overlay[0x9C] = FPV_KEY_ENTER;  // keypad Enter
			m.overlay[0x39] = FPV_KEY_SPACE;
			m.overlay[0x0E] = FPV_KEY_BACKSPACE;
			m.overlay[0xC8] = FPV_KEY_UP;
			m.overlay[0xD0] = FPV_KEY_DOWN;
			m.overlay[0xCB] = FPV_KEY_LEFT;
			m.overlay[0xCD] = FPV_KEY_RIGHT;
			m.overlay[0xC9] = FPV_KEY_PAGE_UP;
			m.overlay[0xD1] = FPV_KEY_PAGE_DOWN;
			m.overlay[0xC7] = FPV_KEY_HOME;
			m.overlay[0xCF] = FPV_KEY_END;
			m.overlay[0xD2] = FPV_KEY_INSERT;
			m.overlay[0xD3] = FPV_KEY_DELETE;
			m.overlay[0x2A] = FPV_KEY_LSHIFT;
			m.overlay[0x36] = FPV_KEY_RSHIFT;
			m.overlay[0x1D] = FPV_KEY_LCTRL;
			m.overlay[0x9D] = FPV_KEY_RCTRL;
			m.overlay[0x38] = FPV_KEY_LALT;
			m.overlay[0xB8] = FPV_KEY_RALT;
			m.overlay[0x57] = FPV_KEY_F11;
			m.overlay[0x58] = FPV_KEY_F12;
			return m;
		}
	}
}
