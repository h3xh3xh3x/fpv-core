#pragma once

#include <libfpv.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

// Game-free parts of libfpv's F8 overlay (skyrim-fpv docs/fpv-flight.md, "The F8 overlay"):
// - a copy of any fpv_draw_data (the overlay now, the Betaflight OSD later) that the render
//   thread can draw after libfpv reuses its own buffers;
// - the latest-wins snapshot exchange between the Main thread and the render thread;
// - when the overlay may show and take input (flight, game menus);
// - which input goes to the overlay and which goes to the game;
// - typed text (UTF-16 to UTF-8), the cursor. The overlay keys are in KeyMap.h.
namespace fpvcore::Overlay
{
	// ---------------------------------------------------------------------------------------
	// Draw data

	struct DrawList
	{
		std::vector<fpv_draw_vertex> vertices;
		std::vector<std::uint32_t>   indices;
		std::vector<fpv_draw_cmd>    commands;
	};

	// A copy of fpv_texture. rgba: width * height * 4 bytes, straight alpha.
	struct TextureCopy
	{
		std::uint64_t             id{ 0 };
		std::uint32_t             width{ 0 };
		std::uint32_t             height{ 0 };
		std::uint32_t             revision{ 0 };
		std::vector<std::uint8_t> rgba;
	};

	struct DrawSnapshot
	{
		float                                           displayWidth{ 0.0f };
		float                                           displayHeight{ 0.0f };
		std::vector<DrawList>                           lists;
		// The textures that the commands use. Shared between snapshots until the revision changes.
		std::vector<std::shared_ptr<const TextureCopy>> textures;
		std::uint32_t                                   vertexCount{ 0 };
		std::uint32_t                                   indexCount{ 0 };
		std::uint32_t                                   commandCount{ 0 };
		std::uint32_t                                   droppedCommands{ 0 };  // malformed commands, not copied

		[[nodiscard]] bool Empty() const noexcept { return commandCount == 0; }

		[[nodiscard]] const TextureCopy* Texture(std::uint64_t a_id) const noexcept
		{
			for (const auto& t : textures) {
				if (t && t->id == a_id) {
					return t.get();
				}
			}
			return nullptr;
		}
	};

	// Copies a_data into a_out (a_out is replaced). nullptr gives an empty snapshot. A command
	// whose indices are outside its list, or whose clip rectangle is empty, is dropped: the
	// renderer then never reads outside the buffers.
	inline void CopyDrawData(const fpv_draw_data* a_data, DrawSnapshot& a_out)
	{
		a_out = DrawSnapshot{};
		if (!a_data || !a_data->lists || a_data->list_count == 0) {
			return;
		}
		a_out.displayWidth = a_data->display_size[0];
		a_out.displayHeight = a_data->display_size[1];
		if (!(a_out.displayWidth > 0.0f) || !(a_out.displayHeight > 0.0f)) {
			return;
		}
		a_out.lists.reserve(a_data->list_count);
		for (std::uint32_t l = 0; l < a_data->list_count; ++l) {
			const auto& src = a_data->lists[l];
			if (!src.vertices || !src.indices || !src.commands || src.vertex_count == 0 || src.index_count == 0) {
				a_out.droppedCommands += src.command_count;
				continue;
			}
			DrawList dst;
			for (std::uint32_t c = 0; c < src.command_count; ++c) {
				const auto& cmd = src.commands[c];
				const bool  indicesInside = cmd.index_count > 0 && cmd.index_offset <= src.index_count &&
				                           cmd.index_count <= src.index_count - cmd.index_offset;
				const bool clipOk = cmd.clip_rect[2] > cmd.clip_rect[0] && cmd.clip_rect[3] > cmd.clip_rect[1];
				if (!indicesInside || !clipOk || cmd.vertex_offset >= src.vertex_count) {
					++a_out.droppedCommands;
					continue;
				}
				dst.commands.push_back(cmd);
			}
			if (dst.commands.empty()) {
				continue;
			}
			dst.vertices.assign(src.vertices, src.vertices + src.vertex_count);
			dst.indices.assign(src.indices, src.indices + src.index_count);
			a_out.vertexCount += src.vertex_count;
			a_out.indexCount += src.index_count;
			a_out.commandCount += static_cast<std::uint32_t>(dst.commands.size());
			a_out.lists.push_back(std::move(dst));
		}
	}

	// The texture ids that the commands of a snapshot use, without repeats.
	[[nodiscard]] inline std::vector<std::uint64_t> TextureIds(const DrawSnapshot& a_snapshot)
	{
		std::vector<std::uint64_t> ids;
		for (const auto& list : a_snapshot.lists) {
			for (const auto& cmd : list.commands) {
				if (std::find(ids.begin(), ids.end(), cmd.texture_id) == ids.end()) {
					ids.push_back(cmd.texture_id);
				}
			}
		}
		return ids;
	}

	// Producer side (the thread that calls fpv_overlay_render): copies a libfpv texture only
	// when its revision changes, and attaches the copies to each snapshot.
	// a_get: fpv_result(std::uint64_t id, fpv_texture* out), normally fpv_texture_get.
	class TextureCache
	{
	public:
		template <class Get>
		void Attach(DrawSnapshot& a_snapshot, Get&& a_get)
		{
			a_snapshot.textures.clear();
			for (const auto id : TextureIds(a_snapshot)) {
				fpv_texture tex{};
				if (a_get(id, &tex) != FPV_OK || !tex.rgba || tex.width == 0 || tex.height == 0) {
					continue;  // the renderer draws these commands untextured (white)
				}
				auto& slot = Slot(id);
				if (!slot || slot->revision != tex.revision || slot->width != tex.width || slot->height != tex.height) {
					auto copy = std::make_shared<TextureCopy>();
					copy->id = id;
					copy->width = tex.width;
					copy->height = tex.height;
					copy->revision = tex.revision;
					copy->rgba.assign(tex.rgba, tex.rgba + static_cast<std::size_t>(tex.width) * tex.height * 4);
					slot = std::move(copy);
					++_uploads;
				}
				a_snapshot.textures.push_back(slot);
			}
		}

		// How many texture copies were made (for tests and the log).
		[[nodiscard]] std::uint32_t Copies() const noexcept { return _uploads; }

	private:
		std::shared_ptr<const TextureCopy>& Slot(std::uint64_t a_id)
		{
			for (auto& [id, ptr] : _slots) {
				if (id == a_id) {
					return ptr;
				}
			}
			return _slots.emplace_back(a_id, nullptr).second;
		}

		std::vector<std::pair<std::uint64_t, std::shared_ptr<const TextureCopy>>> _slots;
		std::uint32_t                                                              _uploads{ 0 };
	};

	// Latest-wins exchange: the producer publishes a complete snapshot, the render thread takes
	// a reference to the newest one and draws it while the producer builds the next.
	class SnapshotBuffer
	{
	public:
		void Publish(std::shared_ptr<const DrawSnapshot> a_snapshot)
		{
			const std::scoped_lock guard(_lock);
			_latest = std::move(a_snapshot);
			++_serial;
		}

		void Clear() { Publish(nullptr); }

		[[nodiscard]] std::shared_ptr<const DrawSnapshot> Latest() const
		{
			const std::scoped_lock guard(_lock);
			return _latest;
		}

		[[nodiscard]] std::uint64_t Serial() const
		{
			const std::scoped_lock guard(_lock);
			return _serial;
		}

	private:
		mutable std::mutex                  _lock;
		std::shared_ptr<const DrawSnapshot> _latest;
		std::uint64_t                       _serial{ 0 };
	};

	// ---------------------------------------------------------------------------------------
	// When the overlay shows

	struct Conditions
	{
		bool libReady{ false };  // libfpv is loaded and initialised
		bool flying{ false };    // a drone exists and the view is FPV (no exit pending)
		bool gameMenu{ false };  // a pausing menu or the console is open
		bool libOpen{ false };   // fpv_overlay_is_open()
	};

	struct Decision
	{
		bool close{ false };    // call fpv_overlay_set_open(0)
		bool render{ false };   // call fpv_overlay_render and draw what it returns
		bool capture{ false };  // the overlay takes the mouse and the keyboard from the game
		bool opened{ false };   // the overlay opened since the last update (edge)
		bool closed{ false };   // the overlay closed since the last update (edge)
	};

	// The overlay is available only while flying, and never over a game menu: a game menu
	// closes it (libfpv keeps no half-open state). libfpv opens it itself for F8 and for a
	// new radio that is not mapped, so the open state is read from libfpv each frame.
	class StateMachine
	{
	public:
		[[nodiscard]] Decision Update(const Conditions& a_now)
		{
			Decision d;
			const bool allowed = a_now.libReady && a_now.flying && !a_now.gameMenu;
			d.close = a_now.libReady && a_now.libOpen && !allowed;
			const bool open = allowed && a_now.libOpen;
			d.render = allowed;
			d.capture = open;
			d.opened = open && !_open;
			d.closed = !open && _open;
			_open = open;
			return d;
		}

		[[nodiscard]] bool Open() const noexcept { return _open; }

	private:
		bool _open{ false };
	};

	// ---------------------------------------------------------------------------------------
	// Input routing

	enum class Route
	{
		kGame,
		kOverlay
	};

	struct ButtonRoute
	{
		Route route{ Route::kGame };
		bool  edge{ false };  // send this event to the overlay as a down or up edge
	};

	// Who gets a button. The owner is chosen when the button goes down and keeps the button
	// until it goes up: the Esc or F8 that closes the overlay does not reach the game on its
	// release, and a key held before the overlay opened goes up in the game.
	// Slots: keyboard key codes 0..255, mouse buttons 256 + id, gamepad buttons 512 + bit.
	class InputRouter
	{
	public:
		static constexpr std::uint32_t kMouseBase = 256;
		static constexpr std::uint32_t kGamepadBase = 512;
		static constexpr std::uint32_t kSlots = 768;

		// a_fresh: the button went down in this event. A button that is already held when the
		// router first sees it is a baseline, not a press (no down edge).
		[[nodiscard]] ButtonRoute Button(std::uint32_t a_slot, bool a_down, bool a_fresh, bool a_capture)
		{
			if (a_slot >= kSlots) {
				return { a_capture ? Route::kOverlay : Route::kGame, false };
			}
			auto& owner = _owner[a_slot];
			if (a_down) {
				if (owner == Owner::kNone) {
					owner = a_capture ? Owner::kOverlay : Owner::kGame;
					return { RouteOf(owner), owner == Owner::kOverlay && a_fresh };
				}
				return { RouteOf(owner), false };  // held: the owner keeps it, no new edge
			}
			const auto was = owner;
			owner = Owner::kNone;
			if (was == Owner::kOverlay) {
				return { Route::kOverlay, true };
			}
			if (was == Owner::kDropped) {
				return { Route::kOverlay, false };  // libfpv got its up edge at Reset
			}
			return { Route::kGame, false };  // the game always sees a release it may need
		}

		// Moves, text and sticks have no owner: they go where the capture says.
		[[nodiscard]] static Route Other(bool a_capture) noexcept { return a_capture ? Route::kOverlay : Route::kGame; }

		[[nodiscard]] bool OverlayHolds(std::uint32_t a_slot) const noexcept
		{
			return a_slot < kSlots && _owner[a_slot] == Owner::kOverlay;
		}

		// A button is still held by the overlay (also after a forced close): the input hook
		// must keep routing even when the overlay is not allowed.
		[[nodiscard]] bool AnyOverlayOwned() const noexcept
		{
			return std::any_of(_owner.begin(), _owner.end(), [](Owner a_o) { return a_o == Owner::kOverlay || a_o == Owner::kDropped; });
		}

		// A forced close (a game menu, the end of a flight). Returns the slots the overlay held,
		// so the caller can send their up edges to libfpv. These buttons stay away from the game
		// until they go up: their held repeats are dropped, never an ownerless press in the game.
		[[nodiscard]] std::vector<std::uint32_t> Reset()
		{
			std::vector<std::uint32_t> held;
			for (std::uint32_t i = 0; i < kSlots; ++i) {
				if (_owner[i] == Owner::kOverlay || _owner[i] == Owner::kDropped) {
					if (_owner[i] == Owner::kOverlay) {
						held.push_back(i);
					}
					_owner[i] = Owner::kDropped;
				} else {
					_owner[i] = Owner::kNone;
				}
			}
			return held;
		}

	private:
		enum class Owner : std::uint8_t
		{
			kNone,
			kGame,
			kOverlay,
			kDropped  // held by the overlay at a forced close: dropped until it goes up
		};
		static constexpr Route RouteOf(Owner a_owner) noexcept
		{
			return a_owner == Owner::kOverlay || a_owner == Owner::kDropped ? Route::kOverlay : Route::kGame;
		}

		std::array<Owner, kSlots> _owner{};
	};

	// The game's character events give one UTF-16 code unit at a time (Skyrim: CharEvent). This joins surrogate pairs and
	// returns UTF-8 text for libfpv, or nothing (half a pair, a control character).
	class TextDecoder
	{
	public:
		[[nodiscard]] std::optional<std::string> Push(std::uint32_t a_unit)
		{
			std::uint32_t cp = a_unit;
			if (a_unit >= 0xD800 && a_unit <= 0xDBFF) {
				_high = a_unit;
				return std::nullopt;
			}
			if (a_unit >= 0xDC00 && a_unit <= 0xDFFF) {
				if (_high == 0) {
					return std::nullopt;
				}
				cp = 0x10000 + ((_high - 0xD800) << 10) + (a_unit - 0xDC00);
			}
			_high = 0;
			if (cp < 0x20 || cp == 0x7F || cp > 0x10FFFF) {
				return std::nullopt;  // Backspace, Enter, Tab and Esc go as keys
			}
			std::string out;
			if (cp < 0x80) {
				out += static_cast<char>(cp);
			} else if (cp < 0x800) {
				out += static_cast<char>(0xC0 | (cp >> 6));
				out += static_cast<char>(0x80 | (cp & 0x3F));
			} else if (cp < 0x10000) {
				out += static_cast<char>(0xE0 | (cp >> 12));
				out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
				out += static_cast<char>(0x80 | (cp & 0x3F));
			} else {
				out += static_cast<char>(0xF0 | (cp >> 18));
				out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
				out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
				out += static_cast<char>(0x80 | (cp & 0x3F));
			}
			return out;
		}

	private:
		std::uint32_t _high{ 0 };
	};

	// For a game that reads the mouse as relative motion (DirectInput) and hides the Windows
	// cursor (Skyrim). The overlay cursor is virtual: relative moves, clamped to the display, in
	// back buffer pixels. libfpv draws the cursor itself while the overlay is open.
	class Cursor
	{
	public:
		void SetDisplay(float a_width, float a_height) noexcept
		{
			_w = std::max(a_width, 1.0f);
			_h = std::max(a_height, 1.0f);
			Clamp();
		}

		void Center() noexcept
		{
			_x = _w * 0.5f;
			_y = _h * 0.5f;
		}

		void Move(float a_dx, float a_dy) noexcept
		{
			_x += a_dx;
			_y += a_dy;
			Clamp();
		}

		[[nodiscard]] float X() const noexcept { return _x; }
		[[nodiscard]] float Y() const noexcept { return _y; }

	private:
		void Clamp() noexcept
		{
			_x = std::clamp(_x, 0.0f, _w - 1.0f);
			_y = std::clamp(_y, 0.0f, _h - 1.0f);
		}

		float _w{ 1920.0f };
		float _h{ 1080.0f };
		float _x{ 960.0f };
		float _y{ 540.0f };
	};

	// libfpv's ui_scale: the Windows content scale (DPI / 96). A game that does not declare DPI
	// awareness (Skyrim), so Windows reports 96 DPI and the back buffer can be 4K: the scale is then
	// at least the back buffer height over 1080 rows, in 0.25 steps, and never below 1.
	[[nodiscard]] inline float UiScale(std::uint32_t a_dpi, float a_backBufferHeight) noexcept
	{
		const float fromDpi = a_dpi > 0 ? static_cast<float>(a_dpi) / 96.0f : 1.0f;
		const float fromHeight = a_backBufferHeight > 0.0f ? std::floor(a_backBufferHeight / 1080.0f * 4.0f) / 4.0f : 1.0f;
		return std::max({ 1.0f, fromDpi, fromHeight });
	}
}
