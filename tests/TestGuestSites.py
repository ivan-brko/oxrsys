# SPDX-License-Identifier: MPL-2.0
"""Run with python3. Compile the production guards and unload body against inert collaborators."""
from pathlib import Path
import subprocess
import tempfile

source = Path(__file__).resolve().parents[1] / "runtime/src"
server = (source / "StreamingServer.cpp").read_text()
entry = (source / "EntryPoint.cpp").read_text()


def section(text, start, end):
    left = text.index(start)
    return text[left:text.index(end, left)]


# Take the actual branches, including their returns. Feed a connected, capable client
# and all options on. No server, network, encoder, or runtime library is linked.
startup = section(server, "if (config.encoderRenewal)", "foveatedEncodingSupported_ =")
alpha = section(server, "if (!packedAlphaActive_.load() &&", "packedAlphaRetry.Failed()")
resize = section(server, "if (sessionConfig.abrMode !=", "const int64_t nowNs =")
renew = section(server, "void StreamingServer::RenewEncoder(", "// The watchdog").split("{", 1)[1]
request = section(server, "if (encoder->ObserveStallWatchdog", "if (!metrics.frameDropped")
unload = section(entry, "static void CleanupRuntimeOnUnload()", '__attribute__((visibility')
assert "__attribute__((destructor))" in entry[:entry.index(unload)].rstrip().splitlines()[-1]
program = r"""
#include <exception>
#include <string>
std::string calls;
namespace oxrsys::one_encoder {
enum class Wish { Renewal, ResizeInStream, AlphaInStream };
bool Allowed(Wish wish) { calls += "RZA"[int(wish)]; return false; }
}
namespace oxrsys::runtime { bool ShouldEnablePackedAlpha(bool,bool,bool,bool){return true;} }
namespace oxrsys::streaming_abr { enum class Mode { Full }; }
namespace oxrsys::streaming_reconfigure { bool AllowsLiveReconfigure(bool,bool){return true;} }
struct Flag { bool value = true; bool load(){return value;} };
Flag packedAlphaActive_{false}, clientSupportsMixedRealityAlpha_, clientSupportsStreamReconfigure_;
enum class State { Connected };
struct { State load(){return State::Connected;} } state_;
struct { bool encoderRenewal=true, passthroughEnabled=true, appAlphaBlendPassthrough=true; } config;
struct { oxrsys::streaming_abr::Mode abrMode{}; } sessionConfig;
bool reliableControlTransport=true;
int graphicsContext_, metrics;
bool IsGraphicsContextValid(int){return true;}
struct { bool May(){calls += 'X';return true;} } packedAlphaRetry;
struct Fake {
    bool ObserveStallWatchdog(int){return true;}
    int Generation(){return 1;}
    struct { void Request(int){calls += 'X';} } encoderRenewRequest_;
} fake, *server=&fake, *encoder=&fake;
constexpr int XR_SUCCESS=0;
int CleanupRuntimeState(){calls += 'C';return XR_SUCCESS;}
namespace oxrsys::encoder_hang {
int ProcessWatch(){return 0;}
bool TryToEnd(auto stop){calls += 'T';return stop();}
void HoldBeforeEnd(int){calls += 'H';}
void Hangs(){calls += 'N';}
void StopWatching(){calls += 'S';}
}
""" + unload + """
int main(){
""" + startup + request + alpha + """
calls += 'X'; }
if (calls!="RRA") return 1;
[&](){""" + resize + """ calls += 'X'; }();
if (calls!="RRAZ") return 1;
[&](){""" + renew + """ calls += 'X'; }();
if (calls!="RRAZR") return 1;
CleanupRuntimeOnUnload();
if (calls!="RRAZRTCHNS") return 1;
}
"""
with tempfile.TemporaryDirectory() as folder:
    exe = Path(folder) / "sites"
    subprocess.run(["clang++", "-std=c++20", "-x", "c++", "-", "-o", exe],
                   input=program, text=True, check=True)
    subprocess.run([exe], check=True)
