#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Shows that the tests can fail: puts one fault at a time into a copy of the client and expects a red test.

Usage: OPENXR_SRC=<checkout of OpenXR-SDK release-1.1.57> lab/tests/mutations.py [text in the fault's name]
"""
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

TESTS = Path(__file__).resolve().parent
CPP = TESTS.parents[1] / "app/src/main/cpp"

# (name, test, file, right, wrong). Test: "parts" or the names of unittest cases in test_<file>.py.
FAULTS = [
    ("order not deleted", "parts", "LabOrder.cpp", "unlink(file) != 0", "false"),
    ("order may be old", "parts", "LabOrder.cpp", "kMaxAgeS = 120", "kMaxAgeS = 1200"),
    ("runs may be long", "parts", "LabOrder.cpp", "kMaxLengthS = 1500", "kMaxLengthS = 15000"),
    ("lost records not numbered", "parts", "LabRecorder.h", "record.seq = nextSeq_++;", "record.seq = end_.load();"),
    ("no wait for the decoder", "parts", "LabRecorder.cpp", "kWaitForDecoderNs = 1000000000", "kWaitForDecoderNs = 0"),
    ("older files overwritten", "parts", "LabRecorder.cpp", "O_CREAT | O_EXCL", "O_CREAT | O_TRUNC"),
    ("8 s count as steady", "parts", "LabRun.cpp", "kSteadyNs = 10000000000", "kSteadyNs = 8000000000"),
    ("movement in metres not seen", "parts", "LabRun.cpp", "<= kMovedMetres", "<= 2 * kMovedMetres"),
    ("id cut to 32 bits", "records.Records.test_one_run", "NetworkReceiver.cpp",
     "lab::JoinId(pose.reserved, pose.reserved2)", "(int64_t)(uint32_t)lab::JoinId(pose.reserved, pose.reserved2)"),
    ("id of the picture before", "records.Records.test_unknown_ids_and_fallback_poses", "LabRecorder.cpp",
     "sample.presentationTimeUs == presentationTimeUs", "sample.presentationTimeUs >= presentationTimeUs - 12000"),
    ("decoder output after release", "records.Records.test_one_run", "VideoDecoder.cpp",
     "DecoderOutput(info.presentationTimeUs, SteadyClockNowNs())",
     "DecoderOutput(info.presentationTimeUs, SteadyClockNowNs() + 20000000)"),
    ("fallback not recorded", "records.Records.test_unknown_ids_and_fallback_poses", "XrApp.cpp",
     "labRenderPoseFallback_ ? lab::PoseSource::Fallback", "false ? lab::PoseSource::Fallback"),
    ("repeated picture counts as new", "records.Records.test_repeated_picture", "XrApp.cpp",
     "labInterval.presentation_time_us != labShownPresentationTimeUs_", "true"),
    ("sample time after sending", "records.Records.test_one_run", "XrApp.cpp",
     "labSample_.id = packet.timestampNs;", "labSample_.id = packet.timestampNs; labSample_.sample_ns = SteadyClockNowNs();"),
    ("sample time after xrLocateViews", "records.Records.test_stamps_are_on_the_right_side_of_the_calls", "XrApp.cpp",
     "        labSample_.view_state_flags =\n",
     "        labSample_.sample_ns = SteadyClockNowNs();\n        labSample_.view_state_flags =\n"),
    ("sent time after Send", "records.Records.test_stamps_are_on_the_right_side_of_the_calls", "XrApp.cpp",
     "labSample_.sent_ns = labSent ? labSample_.sent_ns : 0;", "labSample_.sent_ns = labSent ? SteadyClockNowNs() : 0;"),
    ("decoder output after the real release", "records.Records.test_stamps_are_on_the_right_side_of_the_calls",
     "VideoDecoder.cpp", "        lab::Records().DecoderOutput(info.presentationTimeUs, SteadyClockNowNs());\n#endif\n"
     "        // Release to surface (render = true) so AImageReader receives the frame\n"
     "        AMediaCodec_releaseOutputBuffer(codec_, bufferIndex, true);",
     "#endif\n        AMediaCodec_releaseOutputBuffer(codec_, bufferIndex, true);\n"
     "        lab::Records().DecoderOutput(info.presentationTimeUs, SteadyClockNowNs());"),
    ("end of frame before xrEndFrame", "records.Records.test_stamps_are_on_the_right_side_of_the_calls", "XrApp.cpp",
     "    XrResult endResult = xrEndFrame(session_, &endInfo);\n#if OXRSYS_LAB\n"
     "    labInterval.end_ns = SteadyClockNowNs();\n",
     "    labInterval.end_ns = SteadyClockNowNs();\n    XrResult endResult = xrEndFrame(session_, &endInfo);\n"
     "#if OXRSYS_LAB\n"),
    ("a worn headset never starts measuring", "records.Records.test_measuring_starts_while_the_headset_is_worn",
     "LabRun.cpp", "(mustLieStill_ && HasMoved", "(HasMoved"),
    ("full tracking needed without the path", "records.Records.test_measuring_starts_while_the_headset_is_worn",
     "LabRun.cpp", "mustLieStill_ ? kFullyTracked : kValid", "kFullyTracked"),
    ("missing input buffer not recorded", "records.Records.test_lost_pieces", "VideoDecoder.cpp",
     "lab::Records().PieceFailed(lab::SubmitFailure::NoInputBuffer);", ""),
    ("pieces thrown away before a keyframe not recorded", "records.Records.test_lost_pieces", "XrApp.cpp",
     "lab::Records().PieceFailed(lab::SubmitFailure::AwaitingKeyframe);", ""),
    ("pause does not end the run", "records.Records.test_ends", "main.cpp",
     "lab::TheRun().RequestEnd(lab::ExitReason::SessionStopped);", ""),
    ("main loop sleeps before the end time", "records.Records.test_end_time_without_any_picture", "main.cpp",
     "(lab::TheRun().IsActive() ? 100 : -1)", "-1"),
    ("end time with a clock that sleeps", "records.Records.test_ends", "LabRun.cpp",
     "ClockNs(static_cast<clockid_t>(kEndClockId)) >=", "ClockNs(CLOCK_MONOTONIC) >="),
    ("clocks compared only at start and end", "records.Records.test_a_jump_of_the_clocks_can_be_seen", "XrApp.cpp",
     "labMeasuringStarts || labInterval.display_ns >= labClockOffsetDueNs_", "false"),
    ("no clock comparison at the end", "records.Records.test_ends", "XrApp.cpp",
     "if (!RecordClockOffset() || !labClockOffsetRecorded_)", "if (!labClockOffsetRecorded_)"),
]


def run(fault):
    name, test, file, right, wrong = fault
    with tempfile.TemporaryDirectory() as folder:
        folder = Path(folder)
        sources = folder / "cpp"
        shutil.copytree(CPP, sources)
        text = (sources / file).read_text()
        if text.count(right) != 1:
            return f"BAD  {name}: the text to change is there {text.count(right)} times"
        (sources / file).write_text(text.replace(right, wrong))
        environment = dict(os.environ, SOURCES=str(sources), PYTHONDONTWRITEBYTECODE="1")
        if test == "parts":
            build = [str(TESTS / "build-parts.sh"), str(folder / "lab_test")]
            check = [str(folder / "lab_test")]
        else:
            suite, case = test.split(".", 1)
            options = {"records": ["-DOXRSYS_LAB=1"], "motion": ["-DOXRSYS_LAB=1", "-DOXRSYS_LAB_MOTION=1"]}[suite]
            build = [str(TESTS / "build-host.sh"), str(folder / "host")] + options
            environment["FAKE_HEADSET"] = str(folder / "host/fake_headset")
            check = [sys.executable, str(TESTS / f"test_{suite}.py")] + case.split()
        built = subprocess.run(build, env=environment, capture_output=True, text=True)
        if built.returncode != 0:
            return f"BAD  {name}: does not compile\n{built.stderr[-2000:]}"
        done = subprocess.run(check, env=environment, capture_output=True, text=True)
        return f"{'BAD  not found: ' if done.returncode == 0 else 'ok   found: '}{name}"


def main():
    wanted = sys.argv[1] if len(sys.argv) > 1 else ""
    with ThreadPoolExecutor(4) as pool:
        results = list(pool.map(run, [f for f in FAULTS if wanted in f[0]]))
    print("\n".join(results))
    return 1 if any(r.startswith("BAD") for r in results) else 0


if __name__ == "__main__":
    sys.exit(main())
