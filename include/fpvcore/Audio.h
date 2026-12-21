#pragma once

#include <libfpv.h>
#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <span>
#include <thread>

namespace fpvcore::Audio
{
	inline constexpr std::uint32_t kRate = 44100, kChannels = 2, kFrames = 512, kBuffers = 4;
	using Samples = std::array<std::int16_t, kFrames * kChannels>;
	// Non-finite samples are silent; short reads are zero-filled, preserving stereo order.
	void Convert(std::span<const float> a_input, std::uint32_t a_frames, Samples& a_output) noexcept;

	// Device operations run only on the worker, except Wake (must be thread safe).
	// Close returns zero only after queued playback is reset and driver ownership is released.
	// A nonzero result retains the entire device and disables further starts.
	class Device
	{
	public:
		virtual ~Device() = default;
		virtual std::uint32_t Open() = 0;
		virtual bool Ready(std::uint32_t a_index) = 0;
		virtual std::uint32_t Queue(std::uint32_t a_index, const Samples& a_samples) = 0;
		virtual bool Wait() = 0;
		virtual void Wake() noexcept = 0;
		virtual std::uint32_t Close() noexcept = 0;
	};
	[[nodiscard]] std::unique_ptr<Device> MakeWaveDevice();

	// Callers serialize Start/Stop. Neither worker nor device may call back into flight state.
	class Playback
	{
	public:
		~Playback() { Stop(); }  // Local harness instances only; plugin instance is process lifetime.
		bool Start(decltype(&fpv_audio_read) a_read, std::unique_ptr<Device> a_device) noexcept;
		void Stop() noexcept;
		[[nodiscard]] bool Faulted() const noexcept { return _faulted; }
		[[nodiscard]] std::uint32_t Error() const noexcept { return _error.load(); }
		[[nodiscard]] std::uint64_t SubmittedFrames() const noexcept { return _submitted.load(); }
		[[nodiscard]] std::uint32_t Peak() const noexcept { return _peak.load(); }
	private:
		void Run(decltype(&fpv_audio_read) a_read) noexcept;
		std::unique_ptr<Device> _device;
		std::thread _thread;
		std::atomic<bool> _stop{ false };
		std::atomic<std::uint32_t> _error{ 0 };
		std::atomic<std::uint64_t> _submitted{ 0 };
		std::atomic<std::uint32_t> _peak{ 0 };
		bool _faulted{ false };  // Cleanup uncertainty permits at most one retained device.
		bool _retainDevice{ false };  // Written by worker, read only after join.
	};
	// Pins the module containing the backend. No destructor/join is run under loader lock.
	[[nodiscard]] bool PinModule() noexcept;
}
