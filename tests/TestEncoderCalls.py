# SPDX-License-Identifier: MPL-2.0
"""Run with python3. Review any change to the inventory of untimed driver calls."""
from collections import Counter
from pathlib import Path
import re
import sys

root = Path(__file__).resolve().parents[1]
video = "runtime/src/VideoEncoder.mm"
colour = "runtime/encoder_helper/EncoderSessionColor.h"
helper = "runtime/encoder_helper/main.mm"

# Count sites, not just names. Never exempt a whole header or the helper.
expected = {
    video: Counter(VTPixelTransferSessionInvalidate=2, VTPixelTransferSessionTransferImage=1),
    colour: Counter(VTSessionSetProperty=7, VTPixelTransferSessionCreate=1,
                    VTPixelTransferSessionInvalidate=1, ApplySessionColorProperties=1),  # definition
    helper: Counter(VTSessionSetProperty=10, VTCompressionSessionCreate=1,
                    ApplySessionColorProperties=1, VTCompressionSessionPrepareToEncodeFrames=1,
                    VTSessionCopyProperty=1, VTCompressionSessionEncodeFrame=1,
                    VTCompressionSessionCompleteFrames=1, VTCompressionSessionInvalidate=1),
}
# Release of a compression session goes through Driver too. Retain merely pins it for flush.
releases = {
    video: Counter("""encoderList hardwareRef cvMetalTexture bitrateRef minQpRef intervalRef
        durationRef fpsRef delayRef transfer videoToolbox_.pixelBufferPool videoToolbox_.videoRangeTransfer
        videoToolbox_.videoRangePool videoToolbox_.textureCache frameProps slot.metalTexture
        slot.chromaTexture bitrateRef""".split()),
    colour: Counter(transfer=1),
    helper: Counter("surf n minQpRef durRef hwRef frameProps g.session g.pixelBuffers[i] g.surfaces[i]".split()),
}
# Strip comments and literals without treating C++ digit separators as quotes.
ignore = re.compile(r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\])*"', re.S)
symbol = re.compile(r'\b(?:VT[A-Z]\w*|ApplySessionColorProperties)\b')
wrapped = re.compile(r'(?:\bdeviceCall|\b(?:change|flush|submit)\.Device\(\))\(\s*(?:oxrsys::encoder_color::)?$')
failed = False
seen = set()
for folder in ("runtime", "common"):
    for path in (root / folder).rglob("*"):
        if path.suffix not in {".h", ".hpp", ".hh", ".inl", ".inc", ".c", ".cc", ".cpp", ".mm", ".m"}:
            continue
        name = path.relative_to(root).as_posix()
        if name == "runtime/encoder_helper/smoke_test.mm":  # independent executable
            continue
        seen.add(name)
        code = ignore.sub(" ", path.read_text())
        bare = Counter()
        for match in symbol.finditer(code):
            token = match.group()
            if token in {"VTSessionRef", "VTCompressionSessionRef", "VTPixelTransferSessionRef", "VTEncodeInfoFlags"}:
                continue
            if name == video and wrapped.search(code[:match.start()]) and code[match.end():].lstrip().startswith(","):
                continue
            bare[token] += 1
        if bare != expected.get(name, Counter()):
            print(name, "unexpected bare symbols", bare - expected.get(name, Counter()),
                  "missing", expected.get(name, Counter()) - bare)
            failed = True
        if name in releases or path.suffix in {".h", ".hpp", ".hh", ".inl", ".inc"}:
            calls = Counter(re.sub(r'\s+', '', arg) for arg in re.findall(r'\bCFRelease\s*\(([^)]*)\)', code))
            if calls != releases.get(name, Counter()):
                print(name, "review CFRelease", calls)
                failed = True
if failed or not expected.keys() <= seen:
    sys.exit(1)
print("Driver call inventory matches")
