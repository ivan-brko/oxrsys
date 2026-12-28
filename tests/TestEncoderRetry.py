# SPDX-License-Identifier: MPL-2.0
"""Exercise the actual Shutdown gate and destructor retries with virtual lock contention."""
from pathlib import Path
source = Path(__file__).resolve().parents[1]
v = source / "runtime/src/VideoEncoder.mm"
vh = v.with_suffix(".h")
m = source / "tests/TestEncoderHangSession.mm"
hang = (v.parent / "EncoderHang.cpp").read_text()
pause = hang[hang.index("void PauseBeforeRetry("):hang.index("void HoldBeforeEnd(")]
import tempfile,subprocess
import re
body=v.read_text()
body=body[body.index('bool VideoEncoder::Shutdown('):body.index('bool VideoEncoder::ShutdownLocked(')]
assert 'second = owner.load()->Shutdown();' in m.read_text()
assert 'if (now >= deadline ||' in v.read_text()
assert 'shutdownCondition_.wait_until(lock, deadline' in v.read_text()
default=re.search(r'bool Shutdown\(std::chrono::nanoseconds timeout = (.*)\);',vh.read_text())[1]
base=r'''
#include "EncoderHang.h"
#include <chrono>
#include <iostream>
using namespace std::chrono;
nanoseconds elapsed{};
namespace oxrsys::encoder_hang {
void advance(nanoseconds delay) { elapsed += delay; }
''' + pause.replace("std::this_thread::sleep_for(", "advance(") + r'''
std::atomic<bool>& LastTry() { static std::atomic<bool> last{false}; return last; }
void HoldBeforeEnd(Watch&) {}
}
using namespace oxrsys::encoder_hang;
struct Gate {
    nanoseconds busyUntil{};
    bool held = false;
    bool try_lock() {
        if (held || elapsed < busyUntil) return false;
        held = true;
        return true;
    }
    void unlock() { held = false; }
};
struct VideoEncoder {
    Gate lifecycleMutex_;
    bool Shutdown(nanoseconds timeout = DEFAULT);
    bool inner = true;
    bool ShutdownLocked(nanoseconds budget) {
        const auto deadline = elapsed + budget;
        // The worker starts after outer acquisition, then calls the test hook before signalling completion.
        // No scheduling cost charged. A nested wait cannot acquire the held lock before the deadline.
        inner = Shutdown();
        return elapsed < deadline; // real ShutdownLocked rejects now >= deadline
    }
};
int main(){
    VideoEncoder owner;
    const bool outer = owner.Shutdown();
    if (!outer || owner.inner || elapsed != 0ns) return 1; // worker never waits
    Watch watch;
    int attempts = 0;
    owner.lifecycleMutex_.busyUntil = 500ms;
    if (!TryToEnd([&] { ++attempts; return owner.Shutdown(); }, watch)) return 2;
    if (elapsed != 500ms || attempts != 6 || owner.inner) return 3;
    elapsed = 0ns;
    attempts = 0;
    owner.lifecycleMutex_.busyUntil = 10s;
    if (TryToEnd([&] { ++attempts; return owner.Shutdown(); }, watch)) return 4;
    if (elapsed != 800ms || attempts != 9 || LastTry()) return 5;
    if (TryToEnd([] { return false; }, watch) || elapsed != 800ms) return 6;
}
'''.replace('DEFAULT',default)
with tempfile.TemporaryDirectory() as temp:
    exe = Path(temp) / "retry"
    routine = body.replace("std::mutex", "Gate")
    subprocess.run(["clang++", "-std=c++20", "-I", v.parent, "-x", "c++", "-", "-o", exe],
                   input=base + routine, text=True, check=True)
    subprocess.run([exe], check=True)
print("Reentrant worker, delayed success, bounded retries and unrelated failures passed")
