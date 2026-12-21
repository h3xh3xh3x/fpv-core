#pragma once

#include <cstdint>
#include <utility>

namespace fpvcore
{
	// Guard the whole original Main frame plus service: a recursive engine frame must
	// still run its original, but only the outermost verified return can service flight.
	class FrameDriver
	{
	public:
		enum class Source { kMainReturn, kCamera0, kCamera1, kCamera2 };
		enum class Result { kRan, kWrongSite, kWrongThread, kNested };

		template <class Original, class Service, class Publish>
		Result Run(Source a_source, std::uint32_t a_thread, std::uint32_t a_mainThread,
			Original&& a_original, Service&& a_service, Publish&& a_publish)
		{
			if (a_source != Source::kMainReturn) {
				std::forward<Original>(a_original)();
				return Result::kWrongSite;
			}
			// Never access the main-only recursion flag from an unverified thread.
			if (!a_mainThread || a_thread != a_mainThread) {
				std::forward<Original>(a_original)();
				return Result::kWrongThread;
			}
			if (m_running) {
				std::forward<Original>(a_original)();
				return Result::kNested;
			}
			m_running = true;
			struct Reset
			{
				bool& running;
				~Reset() { running = false; }
			} reset{ m_running };
			std::forward<Original>(a_original)();  // Once, even for rejected/nested calls.
			// Normal return only: no service/publication during original-call unwinding.
			// Service always maintains lifecycle; only a fresh successful pose publishes.
			if (std::forward<Service>(a_service)()) {
				std::forward<Publish>(a_publish)();
			}
			return Result::kRan;
		}

	private:
		bool m_running{ false };  // accessed only on the verified main thread
	};
}
