# SPDX-License-Identifier: MPL-2.0
"""Run the production exit loop with a virtual clock and the real file lock with another process."""
import fcntl
import json
from pathlib import Path
import re
import subprocess
import tempfile

source = Path(__file__).resolve().parents[1] / "runtime/src"
hang = (source / "EncoderHang.cpp").read_text()
video = (source / "VideoEncoder.h").read_text()
server = (source / "StreamingServer.cpp").read_text()
link = (source / "LinkServer.cpp").read_text()


def section(text, start, end):
    left = text.index(start)
    return text[left:text.index(end, left)]


# Use both real connect error assignments and the Link failure branch.
errors = re.findall(r'connectError = [^;]*failed to initialize for every compatible codec[^;]*;', server)
status = "RuntimeStatus::SetLastError(!encoderReady && EncoderMustRest() ? oxrsys::encoder_hang::Refusal() : connectError);"
if len(errors) != 2 or server.count(status) != 2:
    raise SystemExit("Check both streaming handlers")
mac = (source / "RuntimeStatus.cpp").read_text().replace('#include "Config.h"', "")
mac = mac.replace('#include "RuntimePlatform.h"', "")
program = r'''
#include "EncoderHang.h"
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fcntl.h>
#include <pthread.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
struct Config {
    std::string appSupportDir, runtimeStatusPath;
    static Config& Get() { static Config value; return value; }
};
namespace oxrsys::runtime_platform { int ProcessId() { return getpid(); } }
''' + mac + r'''
namespace spdlog { void warn(auto...) {} void error(auto...) {} }
namespace oxrsys::encoder_hang {
int64_t tick = 0;
int64_t NowNs() { return tick; }
bool MayOpenSession() { return true; }
bool pinned = false;
void KeepLibraryLoaded() { pinned = true; }
constexpr int64_t second = 1'000'000'000;
void warnOnce(const char* line, FILE* stream)
{
    if (tick != 2 * second || stream != stderr) std::exit(18);
    std::fputs(line, stream);
}
Watch watch;
Watch& ProcessWatch() { return watch; }
uint64_t ticket;
std::string mode, directory;
void advance(std::chrono::milliseconds delay)
{
    tick += delay.count() * 1'000'000;
    if (tick > 482 * second) std::exit(19); // no real waits even if the limit disappears
    if (mode == "back" && tick == second) watch.Answered(ticket, tick, true);
    if (mode == "driver" && tick == 239 * second) watch.Timing(ticket, tick, true, true);
}
Place& ProcessPlace()
{
    static Place place(watch, [] { return true; }, [] {}, std::chrono::hours(1), directory);
    return place;
}
std::atomic<void (*)(Worker)>& LaunchHookForTesting()
{
    static std::atomic<void (*)(Worker)> hook{nullptr};
    return hook;
}
std::atomic<bool>& LastTry() { static std::atomic<bool> last{false}; return last; }
''' + section(hang, 'void PauseBeforeRetry(', 'void StopWatching()').replace(
    'std::this_thread::sleep_for(', 'advance('
).replace('std::fputs(', 'warnOnce(') + r'''
}
using namespace oxrsys;
using namespace oxrsys::encoder_hang;
struct Encoder {
    Reservation place_;
''' + section(video, "    const char* StartErrorOr", "    // The settings of this encoder") + r'''
};
struct LinkStatus {
    static inline std::string message;
    static void SetLastError(const char* error) { message = error; }
};
int main(int, char** argv)
{
    mode = argv[1];
    directory = argv[2];
    if (mode == "idle" || mode == "local" || mode == "back" || mode == "driver")
    {
        if (mode != "idle") ticket = watch.Admit(0);
        Config::Get() = {directory, directory + "/" + mode + ".json"};
        RuntimeStatus::SetApplicationName("Test");
        RuntimeStatus::ClearApplicationName();
        // Failure in TryToEnd runs the first hold. Unload calls it again unconditionally.
        if (TryToEnd([] { return false; }, watch)) return 21;
        HoldBeforeEnd(watch);
        if (watch.Admit(tick)) return 10;
        if (mode == "driver") return !(pinned && watch.Hung(tick) && tick == 481 * second);
        if (watch.OpensNoMore() || watch.TakeChange() != Watch::Change::None) return 11;
        if (mode == "local") return !(pinned && tick == 240 * second);
        return pinned || tick != (mode == "idle" ? 0 : second);
    }
    Encoder encoder;
    auto* encoder_ = &encoder;
    if (mode == "free") return !encoder.place_.Take() || std::string(encoder.StartErrorOr("ok")) != "ok";
    if (encoder.place_.Take()) return 12;
    const std::string expected = mode == "busy"
        ? "Another app is using the headset. Quit that application normally, do not force it."
        : "The application could not check whether the headset's encoder is free. Check access to the OXRSys folder.";
    std::string connectError;
''' + ''.join(expr + '\nif (connectError != expected) return 13;\nconnectError.clear();\n' for expr in errors) + '''
    const bool tooSmall = false;
''' + section(link, '                const char* error = "Quest Link encoder', '                encoderFailed_.store').replace("RuntimeStatus::", "LinkStatus::") + '''
    return LinkStatus::message != expected;
}
'''
with tempfile.TemporaryDirectory() as temp:
    exe = Path(temp) / "end"
    subprocess.run(["clang++", "-std=c++20", "-I", source, "-x", "c++", "-", "-o", exe],
                   input=program, text=True, check=True)

    def test(mode):
        run = subprocess.run([exe, mode, temp], capture_output=True, text=True)
        if run.returncode or run.stderr.count("Still waiting") != int(mode in ("local", "driver")):
            raise SystemExit(f"{mode} failed ({run.returncode}) {run.stderr}")
        if mode in ("local", "driver", "idle", "back"):
            error = json.loads((Path(temp) / (mode + ".json")).read_text())["last_error"]
            expected = "Still waiting for video work to finish. Please leave the application open."
            if error != (expected if mode in ("local", "driver") else ""):
                raise SystemExit(f"{mode} wrong Mac status {error!r}")
        print(mode, "passed")

    for scenario in ("idle", "back", "local", "driver"):
        test(scenario)
    lock = Path(temp) / "encoder.lock"
    with lock.open("w") as owner:
        fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        test("busy")
    test("free")
    lock.unlink()
    lock.mkdir()
    test("inaccessible")
