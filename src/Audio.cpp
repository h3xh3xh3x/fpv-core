#include "fpvcore/Audio.h"
#include <Windows.h>
#include <mmsystem.h>
#include <algorithm>
#include <cmath>

namespace fpvcore::Audio
{
	void Convert(std::span<const float> a_input, std::uint32_t a_frames, Samples& a_output) noexcept
	{
		a_output.fill(0);
		const auto count = std::min({ a_input.size(), a_output.size(), static_cast<std::size_t>(std::min(a_frames, kFrames)) * kChannels });
		for (std::size_t i = 0; i < count; ++i) {
			const auto x = a_input[i];
			if (std::isfinite(x)) {
				a_output[i] = static_cast<std::int16_t>(std::clamp(x, -1.0f, 1.0f) * (x < 0 ? 32768.0f : 32767.0f));
			}
		}
	}

	namespace
	{
		class WaveDevice final : public Device
		{
		public:
			WaveDevice() : _event(::CreateEventW(nullptr, FALSE, FALSE, nullptr)) {}
			~WaveDevice() override { if (_event) ::CloseHandle(_event); }
			std::uint32_t Open() override
			{
				if (!_event) return MMSYSERR_NOMEM;
				WAVEFORMATEX format{};
				format.wFormatTag = WAVE_FORMAT_PCM;
				format.nChannels = kChannels;
				format.nSamplesPerSec = kRate;
				format.wBitsPerSample = 16;
				format.nBlockAlign = kChannels * sizeof(std::int16_t);
				format.nAvgBytesPerSec = kRate * format.nBlockAlign;
				auto result = ::waveOutOpen(&_wave, WAVE_MAPPER, &format, reinterpret_cast<DWORD_PTR>(_event), 0, CALLBACK_EVENT);
				if (result != MMSYSERR_NOERROR) return result;
				for (std::uint32_t i = 0; i < kBuffers; ++i) {
					auto& h = _headers[i];
					h.lpData = reinterpret_cast<LPSTR>(_samples[i].data());
					h.dwBufferLength = sizeof(Samples);
					result = ::waveOutPrepareHeader(_wave, &h, sizeof(h));
					if (result != MMSYSERR_NOERROR) return result;
					++_prepared;
				}
				return 0;
			}
			bool Ready(std::uint32_t i) override { return !(_headers[i].dwFlags & WHDR_INQUEUE); }
			std::uint32_t Queue(std::uint32_t i, const Samples& samples) override
			{
				_samples[i] = samples;
				return ::waveOutWrite(_wave, &_headers[i], sizeof(WAVEHDR));
			}
			bool Wait() override { return ::WaitForSingleObject(_event, INFINITE) == WAIT_OBJECT_0; }
			void Wake() noexcept override { if (_event) ::SetEvent(_event); }
			std::uint32_t Close() noexcept override
			{
				if (!_wave) return 0;
				// reset synchronously returns all pending buffers before unprepare/release.
				auto result = ::waveOutReset(_wave);
				if (result != MMSYSERR_NOERROR) return result;
				for (std::uint32_t i = 0; i < _prepared; ++i) {
					result = ::waveOutUnprepareHeader(_wave, &_headers[i], sizeof(WAVEHDR));
					if (result != MMSYSERR_NOERROR) return result;
				}
				result = ::waveOutClose(_wave);
				if (result != MMSYSERR_NOERROR) return result;
				_wave = nullptr;
				_prepared = 0;
				return 0;
			}
		private:
			HANDLE _event{};
			HWAVEOUT _wave{};
			std::uint32_t _prepared{};
			std::array<WAVEHDR, kBuffers> _headers{};
			std::array<Samples, kBuffers> _samples{};
		};
	}

	std::unique_ptr<Device> MakeWaveDevice() { return std::make_unique<WaveDevice>(); }
	bool PinModule() noexcept
	{
		HMODULE module{};
		static const char anchor{};
		return ::GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN,
			reinterpret_cast<LPCWSTR>(&anchor), &module) != FALSE;
	}
	bool Playback::Start(decltype(&fpv_audio_read) read, std::unique_ptr<Device> device) noexcept
	{
		Stop();
		if (_faulted) return false;
		_error = 0;
		_submitted = 0;
		_peak = 0;
		_retainDevice = false;
		if (!read || !device) { _error = MMSYSERR_INVALPARAM; return false; }
		_device = std::move(device);
		_stop = false;
		try { _thread = std::thread([this, read] { Run(read); }); }
		catch (...) { _device.reset(); _error = MMSYSERR_NOMEM; return false; }
		return true;
	}
	void Playback::Stop() noexcept
	{
		_stop = true;
		if (_thread.joinable()) {
			_device->Wake();
			_thread.join();
		}
		// A broken driver that refuses reset/unprepare/close may still own the
		// buffers and callback event. Retain that device until process exit rather
		// than free memory (or recycle the event handle) beneath the driver.
		if (_retainDevice) { (void)_device.release(); _retainDevice = false; _faulted = true; }
		else _device.reset();
	}
	void Playback::Run(decltype(&fpv_audio_read) read) noexcept
	{
		try {
			_error = _device->Open();
			std::array<float, kFrames * kChannels> input{};
			Samples output{};
			while (!_stop.load() && !_error.load()) {
				for (std::uint32_t i = 0; i < kBuffers && !_stop.load(); ++i) {
					if (_device->Ready(i)) {
						const auto frames = read(input.data(), kFrames);
						Convert(input, frames, output);
						if (_stop.load()) break;
						_error = _device->Queue(i, output);
						if (_error.load()) break;
						_submitted.fetch_add(kFrames);
						std::uint32_t peak = _peak.load();
						for (auto sample : output) peak = std::max(peak, static_cast<std::uint32_t>(std::abs(static_cast<int>(sample))));
						_peak = peak;
					}
				}
				if (!_stop.load() && !_error.load() && !_device->Wait()) _error = MMSYSERR_ERROR;
			}
		} catch (...) { _error = MMSYSERR_ERROR; }
		if (const auto error = _device->Close()) {
			_error = error;
			_retainDevice = true;
		}
	}
}
