# SPDX-License-Identifier: MPL-2.0
"""Exercise the actual colour call site, shared body, watch and marker writer without Metal or VT."""
from pathlib import Path
import subprocess
import tempfile

runtime = Path(__file__).resolve().parents[1] / "runtime"
video = (runtime / "src/VideoEncoder.mm").read_text()
colour = (runtime / "encoder_helper/EncoderSessionColor.h").read_text()
watch = (runtime / "src/EncoderHang.cpp").read_text()


def section(text, start, end):
    left = text.index(start)
    return text[left:text.index(end, left)]


program = r'''
#include "EncoderHang.h"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unistd.h>
namespace spdlog {
void warn(auto...) {}
void error(auto...) {}
}
namespace oxrsys::encoder_hang {
int64_t tick = 0;
int64_t NowNs() { return tick; }
std::string BootId() { return "test-boot"; }
''' + section(watch, "struct Marker", "SleepLog& ProcessSleepLog") + section(
    watch, "std::string MarkerPath(", "bool MayOpenSession("
) + r'''
}
using namespace oxrsys::encoder_hang;
using VTCompressionSessionRef = int;
using OSStatus = int;
enum { noErr, kVTCompressionPropertyKey_ColorPrimaries, kVTCompressionPropertyKey_TransferFunction,
       kVTCompressionPropertyKey_YCbCrMatrix, kPrimaries, kTransferFunction, kYCbCrMatrix };
Watch test;
std::string folder;
int blocked, calls;
bool marked;
OSStatus VTSessionSetProperty(int, int key, int)
{
    ++calls;
    if (key == blocked)
    {
        for (int i = 0; i < 19; ++i)
        {
            tick += 100'000'000;
            if (Hung(test, folder, tick)) return -1;
        }
        tick += 100'000'000;
        Hung(test, folder, tick);
        marked = MarkerCounts(folder, BootId()) && test.HoldLeftNs(tick) == 240'000'000'000;
    }
    return noErr;
}
namespace oxrsys::encoder_color {
''' + section(colour, "struct ApplyResult", "// The source format") + r'''
}
int main(int, char** argv)
{
    folder = argv[1];
    blocked = std::stoi(argv[2]);
    int compressionSession = 1;
    test.TakePlace();
    Call call(test);
    const auto deviceCall = call.Device();
''' + section(video, "    const oxrsys::encoder_color::ApplyResult colorStatus", "    if (!colorStatus.ok())") + r'''
    call.Finish();
    if (blocked && !marked) {
        std::cerr << "missing marker or full hold during colour setter " << blocked << '\n';
        return 1;
    }
    return !colorStatus.ok() || calls != 3 || test.OpensNoMore() != (blocked != 0) ||
           MarkerCounts(folder, BootId()) != (blocked != 0);
}
'''
with tempfile.TemporaryDirectory() as temp:
    exe = Path(temp) / "colour"
    subprocess.run(["clang++", "-std=c++20", "-I", runtime / "src", "-x", "c++", "-", "-o", exe],
                   input=program, text=True, check=True)
    for key in range(4):
        subprocess.run([exe, Path(temp) / str(key), str(key)], check=True)
print("Healthy colour setup and all three blocked setters passed")
