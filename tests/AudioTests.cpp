#include <fpvcore/Audio.h>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>
namespace
{
void Check(bool x, const char* msg) { if (!x) throw std::runtime_error(msg); }
struct State {
    std::mutex lock;
    std::condition_variable cv;
    bool wake{}, closed{}, workerClose{}, destroyed{}, enteredRead{}, releaseRead{}, waitError{};
    std::array<bool, fpvcore::Audio::kBuffers> complete{};
    std::uint32_t openError{}, queueError{}, closeError{}, opens{};
    std::vector<fpvcore::Audio::Samples> blocks;
    std::thread::id caller = std::this_thread::get_id();
};
class Fake final : public fpvcore::Audio::Device {
public:
    explicit Fake(State& state) : s(state) {}
    ~Fake() override { s.destroyed = true; }
    std::uint32_t Open() override { ++s.opens; return s.openError; }
    bool Ready(std::uint32_t i) override { std::lock_guard guard(s.lock); return !queued[i] || s.complete[i]; }
    std::uint32_t Queue(std::uint32_t i, const fpvcore::Audio::Samples& samples) override {
        std::lock_guard guard(s.lock); queued[i] = true; s.complete[i] = false; s.blocks.push_back(samples); s.cv.notify_all(); return s.queueError;
    }
    bool Wait() override { if (s.waitError) return false; std::unique_lock guard(s.lock); s.cv.wait(guard, [&] { return s.wake; }); s.wake = false; return true; }
    void Wake() noexcept override { std::lock_guard guard(s.lock); s.wake = true; s.cv.notify_all(); }
    std::uint32_t Close() noexcept override { std::lock_guard guard(s.lock); s.closed = true; s.workerClose = s.caller != std::this_thread::get_id(); s.cv.notify_all(); return s.closeError; }
private:
    State& s;
    std::array<bool, fpvcore::Audio::kBuffers> queued{};
};
std::atomic<std::uint32_t> reads{};
std::uint32_t Read(float* out, std::uint32_t) { ++reads; out[0] = -1; out[1] = 1; return 1; }
State* barrier{};
std::uint32_t BlockingRead(float* out, std::uint32_t frames)
{
    std::unique_lock guard(barrier->lock);
    barrier->enteredRead = true;
    barrier->cv.notify_all();
    barrier->cv.wait(guard, [] { return barrier->releaseRead; });
    return Read(out, frames);
}
bool Until(State& s, auto test) { std::unique_lock guard(s.lock); return s.cv.wait_for(guard, std::chrono::seconds(2), test); }
}
int main()
{
    try {
        using namespace fpvcore::Audio;
        Samples pcm{};
        std::array<float, 8> input{ -2, 2, -0.5f, 0.5f, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN(), 1, 1 };
        Convert(input, 3, pcm);
        Check(pcm[0] == -32768 && pcm[1] == 32767 && pcm[2] == -16384 && pcm[3] == 16383, "PCM clamp and stereo order");
        Check(pcm[4] == 0 && pcm[5] == 0 && pcm[6] == 0 && pcm.back() == 0, "finite guard and short-read padding");
        Convert(input, 0, pcm);
        Check(std::ranges::all_of(pcm, [](auto x) { return x == 0; }), "zero read is silent");
        State s;
        Playback player;
        for (int cycle = 0; cycle < 3; ++cycle) {
            { std::lock_guard guard(s.lock); s.blocks.clear(); s.closed = false; s.destroyed = false; s.wake = false; }
            Check(player.Start(&Read, std::make_unique<Fake>(s)), "start");
            Check(Until(s, [&] { return s.blocks.size() == kBuffers; }), "bounded buffer priming");
            { std::lock_guard guard(s.lock); s.complete[2] = true; s.wake = true; s.cv.notify_all(); }
            Check(Until(s, [&] { return s.blocks.size() == kBuffers + 1; }), "completed buffer reused");
            player.Stop();
            Check(s.closed && s.workerClose && player.Error() == 0, "stop closes and joins on worker");
            Check(s.blocks.size() == kBuffers + 1 && player.SubmittedFrames() == (kBuffers + 1) * kFrames && player.Peak() == 32768, "fixed queue bound and stats");
            for (const auto& block : s.blocks) Check(block[0] == -32768 && block[1] == 32767 && block[2] == 0 && block.back() == 0, "short-read conversion");
            auto before = reads.load(); player.Stop(); Check(reads.load() == before, "idempotent stop/no late reads");
        }
        for (bool failOpen : { true, false }) {
            s.blocks.clear(); s.closed = false; s.destroyed = false; s.wake = false;
            s.openError = failOpen ? 6 : 0; s.queueError = failOpen ? 0 : 5;
            auto before = reads.load();
            Check(player.Start(&Read, std::make_unique<Fake>(s)), "async failure start");
            Check(Until(s, [&] { return s.closed; }), "failure closes without spinning");
            player.Stop();
            Check(player.Error() == (failOpen ? 6u : 5u), "error retained");
            Check(reads.load() == before + (failOpen ? 0u : 1u), "error stops further reads");
        }
        s.openError = 0; s.queueError = 0; s.waitError = true; s.closed = false; s.blocks.clear();
        Check(player.Start(&Read, std::make_unique<Fake>(s)), "wait-failure start");
        Check(Until(s, [&] { return s.closed; }), "failed completion wait closes device");
        player.Stop();
        Check(player.Error() != 0 && s.blocks.size() == kBuffers, "wait failure is bounded and reported");
        s.waitError = false;
        // Stop must wait for an in-flight pull, then suppress its pending submission.
        s.openError = 0; s.queueError = 0; s.blocks.clear(); s.wake = false; s.closed = false;
        barrier = &s;
        Check(player.Start(&BlockingRead, std::make_unique<Fake>(s)), "blocked reader start");
        const bool entered = Until(s, [&] { return s.enteredRead; });
        if (!entered) { std::lock_guard guard(s.lock); s.releaseRead = true; s.cv.notify_all(); }
        Check(entered, "reader entered");
        std::thread stopper([&] { player.Stop(); });
        const bool stopRequested = Until(s, [&] { return s.wake; });
        bool closedEarly;
        { std::lock_guard guard(s.lock); closedEarly = s.closed; s.releaseRead = true; s.cv.notify_all(); }
        stopper.join();
        barrier = nullptr;
        Check(stopRequested && !closedEarly && s.closed && s.blocks.empty(), "stop joins in-flight read before teardown, no late queued block");
        s.openError = 0; s.queueError = 0; s.closeError = 7; s.blocks.clear(); s.closed = false; s.destroyed = false;
        Check(player.Start(&Read, std::make_unique<Fake>(s)), "close-failure start");
        Check(Until(s, [&] { return !s.blocks.empty(); }), "close-failure priming");
        player.Stop();
        Check(s.closed && !s.destroyed && player.Error() == 7, "failed close retains driver-owned device memory");
        Check(player.Faulted(), "cleanup uncertainty latches a process fault");
        const auto opens = s.opens;
        for (int i = 0; i < 3; ++i) Check(!player.Start(&Read, std::make_unique<Fake>(s)), "quarantine prevents another device open");
        Check(s.opens == opens && player.Error() == 7, "at most one retained device");
        Playback invalid;
        Check(!invalid.Start(nullptr, std::make_unique<Fake>(s)), "null reader rejected");
        std::cout << "audio tests passed\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
