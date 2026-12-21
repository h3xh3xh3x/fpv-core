#pragma once

#include <cstdint>
#include <optional>
#include <utility>

namespace fpvcore
{
	// Game-free policy for producer-driven fly-key (Home) recovery. The owner MUST hold the
	// same lock across input requests, Run (including its callbacks), and Invalidate.
	// Run never enqueues: a task queue that drains additions in the same pass (SKSE) would
	// then spin forever. At most one current-session ticket may be pending.
	class ExitTaskDispatch
	{
	public:
		struct Ticket
		{
			std::uint64_t generation;
			std::uint64_t serial;
			friend bool operator==(const Ticket&, const Ticket&) = default;
		};
		enum class HomeAction { kNone, kStart, kExit };
		enum class Result { kServiced, kWrongThread, kStale, kSessionChanged };

		[[nodiscard]] HomeAction Home(bool a_flying, bool a_controlsHeld)
		{
			if (a_flying || m_exitRequested) {
				m_exitRequested = true;  // Sticky exit, never toggle parity.
				return HomeAction::kExit;
			}
			return a_controlsHeld ? HomeAction::kNone : HomeAction::kStart;
		}

		[[nodiscard]] std::optional<Ticket> Request(bool a_meaningfulInput, bool a_releaseMaintenance)
		{
			if (!a_meaningfulInput || (!m_exitRequested && !a_releaseMaintenance) || m_pending) {
				return std::nullopt;
			}
			m_pending = Ticket{ m_generation, ++m_serial };
			return m_pending;
		}

		template <class Exit, class Release>
		Result Run(Ticket a_ticket, bool a_verifiedMain, Exit&& a_exit, Release&& a_release)
		{
			const auto current = [&] { return m_pending && *m_pending == a_ticket && a_ticket.generation == m_generation; };
			if (!current()) {
				return Result::kStale;  // Cannot retire a newer session's pending ticket.
			}
			if (!a_verifiedMain) {
				m_pending.reset();  // Keep intent; only another producer may retry.
				return Result::kWrongThread;
			}
			if (m_exitRequested) {
				m_exitRequested = false;
				std::forward<Exit>(a_exit)();
				if (!current()) {
					return Result::kSessionChanged;  // Synchronous lifecycle reentry.
				}
			}
			std::forward<Release>(a_release)();
			if (!current()) {
				return Result::kSessionChanged;
			}
			// Still under the owner's lock: a final key-up either precedes the release
			// check, or follows this completion and can request its own task.
			m_pending.reset();
			return Result::kServiced;
		}

		void EndFlight() noexcept { m_exitRequested = false; }  // Release phase survives.
		void Invalidate() noexcept
		{
			++m_generation;
			m_exitRequested = false;
			m_pending.reset();
			// An old callback may remain physically queued after a session transition.
			// It holds values only, and cannot service or clear a new ticket.
		}
		[[nodiscard]] bool ExitRequested() const noexcept { return m_exitRequested; }
		[[nodiscard]] std::optional<Ticket> Pending() const noexcept { return m_pending; }
		[[nodiscard]] std::uint64_t Generation() const noexcept { return m_generation; }

	private:
		std::uint64_t m_generation{ 1 };
		std::uint64_t m_serial{ 0 };
		bool m_exitRequested{ false };
		std::optional<Ticket> m_pending;
	};
}
