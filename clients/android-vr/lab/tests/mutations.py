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
    ("movement in metres not seen", "parts", "LabRun.cpp", "IsMoreThan(kMovedMetres", "IsMoreThan(2 * kMovedMetres"),
    ("id cut to 32 bits", "records.Records.test_one_run", "NetworkReceiver.cpp",
     "lab::JoinId(pose.reserved, pose.reserved2)", "(int64_t)(uint32_t)lab::JoinId(pose.reserved, pose.reserved2)"),
    ("id of the picture before", "records.Records.test_unknown_ids_and_fallback_poses", "LabRecorder.cpp",
     "sample.presentationTimeUs == presentationTimeUs", "sample.presentationTimeUs >= presentationTimeUs - 12000"),
    ("decoder output after release", "records.Records.test_one_run", "VideoDecoder.cpp",
     "lab::Records().DecoderOutput(info.presentationTimeUs, outputTimeNs)",
     "lab::Records().DecoderOutput(info.presentationTimeUs, outputTimeNs + 20000000)"),
    ("fallback not recorded", "records.Records.test_unknown_ids_and_fallback_poses", "XrApp.cpp",
     "labRenderPoseFallback_ ? lab::PoseSource::Fallback", "false ? lab::PoseSource::Fallback"),
    ("repeated picture counts as new", "records.Records.test_repeated_picture", "XrApp.cpp",
     "labInterval.presentation_time_us != labShownPresentationTimeUs_", "true"),
    ("sample time after sending", "records.Records.test_one_run", "XrApp.cpp",
     "sample->id = packet.timestampNs;", "sample->id = packet.timestampNs; sample->sample_ns = SteadyClockNowNs();"),
    ("sample time after xrLocateViews", "records.Records.test_stamps_are_on_the_right_side_of_the_calls", "XrApp.cpp",
     "        labSample_.view_state_flags =\n",
     "        labSample_.sample_ns = SteadyClockNowNs();\n        labSample_.view_state_flags =\n"),
    ("sent time after Send", "records.Records.test_stamps_are_on_the_right_side_of_the_calls", "XrApp.cpp",
     "sample->sent_ns = labSent ? sample->sent_ns : 0;", "sample->sent_ns = labSent ? SteadyClockNowNs() : 0;"),
    ("decoder output after the real release", "records.Records.test_stamps_are_on_the_right_side_of_the_calls",
     "VideoDecoder.cpp", "        lab::Records().DecoderOutput(info.presentationTimeUs, outputTimeNs);\n#endif\n"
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
    ("failed keyframe not asked for at once", "records.Records.test_lost_pieces", "XrApp.cpp",
     "                keyframeSubmitFailed_.store(true);\n", ""),
    ("every failed piece counts as a failed keyframe", "records.Records.test_failed_p_frame_is_not_a_failed_keyframe",
     "XrApp.cpp",
     "            if (keyframe)\n            {\n                keyframeSubmitFailed_", "            {\n                keyframeSubmitFailed_"),
    ("parameter sets in input buffers of their own", "records.Records.test_lost_pieces", "VideoDecoder.cpp",
     "if (!IsPictureNal(data, size, activeCodec_))", "if (false)"),
    ("pieces thrown away before a keyframe not recorded", "records.Records.test_lost_pieces", "XrApp.cpp",
     "lab::Records().PieceFailed(lab::SubmitFailure::AwaitingKeyframe);", ""),
    ("reconnect reads its flag a second time", "records.Records.test_reconnect_is_recorded", "XrApp.cpp",
     "    if (labReconnect)\n", "    if (needsReconnect_.exchange(false))\n"),
    ("shell reset reads its flag a second time",
     "motion.Motion.test_real_controllers_do_not_press_the_buttons_of_the_local_shell", "XrApp.cpp",
     "    if (labShellReset)\n", "    if (shellPendingNetworkReset_.exchange(false))\n"),
    ("a rate already asked for is asked for again", "rates.Rates.test_lab_builds_start_at_90_hz",
     "QuestDisplayRefresh.h", "return !sameSession || alreadyRequestedHz != wantedHz;", "return true;"),
    ("lab builds wait only as long as the app for the rate", "rates.Rates.test_slow_switch_with_the_mac_at_once",
     "QuestDisplayRefresh.h", "constexpr int64_t SettleTimeoutMs = LabSettleTimeoutMs;",
     "constexpr int64_t SettleTimeoutMs = AppSettleTimeoutMs;"),
    ("the app waits as long as the lab builds for the rate", "rates.Rates.test_slow_switch_with_the_mac_at_once",
     "QuestDisplayRefresh.h", "constexpr int64_t SettleTimeoutMs = AppSettleTimeoutMs;",
     "constexpr int64_t SettleTimeoutMs = LabSettleTimeoutMs;"),
    ("the time the rate took is not written", "rates.Rates.test_slow_switch_with_the_mac_at_once", "XrApp.cpp",
     "    refreshReachLogged_ = false;\n", ""),
    ("pause does not end the run", "records.Records.test_ends", "main.cpp",
     "lab::TheRun().RequestEnd(lab::ExitReason::SessionStopped);", ""),
    ("main loop sleeps before the end time", "records.Records.test_end_time_without_any_picture", "main.cpp",
     "(lab::TheRun().IsActive() ? 100 : -1)", "-1"),
    ("end time with a clock that sleeps", "records.Records.test_ends", "LabRun.cpp",
     "        const int64_t bootNowNs = ClockNs(static_cast<clockid_t>(kEndClockId));",
     "        const int64_t bootNowNs = ClockNs(CLOCK_MONOTONIC);"),
    ("clocks compared only at start and end", "records.Records.test_a_jump_of_the_clocks_can_be_seen", "XrApp.cpp",
     "labMeasuringStarts || labInterval.display_ns >= labClockOffsetDueNs_", "false"),
    ("no clock comparison at the end", "records.Records.test_ends", "XrApp.cpp",
     "if (!RecordClockOffset() || !labClockOffsetRecorded_)", "if (!labClockOffsetRecorded_)"),
    ("wrong order P x inverse(H) x R", "motion.Motion.test_whole_path", "LabMotion.h",
     "SubmittedPose(realHead_, path_.head.pose, drawn)", "SubmittedPose(drawn, path_.head.pose, realHead_)"),
    ("correction the wrong way", "motion.Motion.test_whole_path", "LabMotion.h",
     "SubmittedPose(realHead_, path_.head.pose, drawn)", "SubmittedPose(realHead_, drawn, path_.head.pose)"),
    ("constant path: factors swapped", "parts", "LabMotion.h",
     "SubmittedPose(realHead_, path_.head.pose, drawn)", "SubmittedPose(drawn, path_.head.pose, realHead_)"),
    ("path one refresh late", "motion.Motion.test_whole_path", "XrApp.cpp",
     "PathTimeNs(frameState.predictedDisplayTime)", "PathTimeNs(frameState.predictedDisplayTime - 11111111)"),
    ("compositor gets the drawn pose", "motion.Motion.test_whole_path", "XrApp.cpp",
     "view.pose = ToXrPose(labInjector_.Submitted(ToLabPose(view.pose)));", ""),
    ("real head speed sent", "motion.Motion.test_whole_path", "LabMotion.cpp",
     "ToFloats(path_.head.linear, packet->headLinearVelocity);", ""),
    ("hand flags stay", "motion.Motion.test_whole_path", "LabMotion.cpp",
     "packet->trackingFlags & protocol::TRACKING_FLAG_STAGE_BOUNDS_VALID", "packet->trackingFlags & 0x43"),
    ("buttons stay", "motion.Motion.test_whole_path", "LabMotion.cpp", "packet->buttonState = 0;", ""),
    ("reconnects while the path moves", "motion.Motion.test_safety_stops", "XrApp.cpp",
     "if (lab::TheRun().PathMoves())", "if (false)"),
    ("a drop before the start ends the run", "motion.Motion.test_two_drops_before_the_start_and_then_a_good_run",
     "XrApp.cpp", "if (lab::TheRun().PathMoves())", "if (lab::TheRun().PathOn())"),
    ("steady time goes on after a drop", "motion.Motion.test_two_drops_before_the_start_and_then_a_good_run",
     "LabRun.cpp", "        connectionLost_ = true;\n", ""),
    ("picture of an older connection counts", "motion.Motion.test_start_needs_a_picture_of_the_present_connection",
     "LabRun.cpp", "        pictureShown_ = false;\n", ""),
    ("time of the drop not recorded", "motion.Motion.test_two_drops_before_the_start_and_then_a_good_run",
     "LabRun.cpp", "connectionLostNs_.store(timeNs);", ""),
    ("lifting before the start not noticed", "motion.Motion.test_lifted_before_the_start", "LabRun.cpp",
     "else if (pathOn_ && tracked && HasMoved", "else if (pathOn_ && moving && HasMoved"),
    ("a correction after the start ends the run", "motion.Motion.test_before_the_start_lost_tracking_only_delays",
     "LabRun.cpp", "stopOnMovement_ = startClock_.WasSteady();", "stopOnMovement_ = tracked;"),
    ("armed only with a connection", "motion.Motion.test_lifted_before_the_start", "LabRun.cpp",
     "if (steadyNow && !wasSteady_)", "if (pathStartNs_ != 0 && !wasSteady_)"),
    ("one refresh without tracking ends the run", "motion.Motion.test_short_loss_of_tracking_does_not_end_the_run",
     "LabRun.cpp", "kTrackingLostNs = 500000000", "kTrackingLostNs = 480000000"),
    ("losses of tracking add up", "motion.Motion.test_short_loss_of_tracking_does_not_end_the_run", "LabRun.cpp",
     "if (tracked || !moving)", "if (!moving)"),
    ("left aim pose missing", "motion.Motion.test_whole_path", "LabMotion.cpp",
     "    ToFloats(leftAim.pose, packet->leftControllerAimPos, packet->leftControllerAimRot);\n", ""),
    ("left aim speed missing", "motion.Motion.test_whole_path", "LabMotion.cpp",
     "    ToFloats(leftAim.linear, packet->leftControllerAimLinearVelocity);\n", ""),
    ("only the left eye corrected", "motion.Motion.test_whole_path", "XrApp.cpp",
     "                view.pose = ToXrPose", "                if (&view == projectionViews) view.pose = ToXrPose"),
    ("local shell keeps the real controllers",
     "motion.Motion.test_real_controllers_do_not_press_the_buttons_of_the_local_shell", "XrApp.cpp",
     "                shellControllers_[hand].active = false;\n                shellControllers_[hand].triggerValue = 0.0f;\n",
     ""),
    ("waits for the start without limit", "motion.Motion.test_path_that_does_not_start_in_90_s", "LabRun.cpp",
     "bootNowNs >= pathStartLimitNs_", "false"),
    ("no picture for 10 s not noticed", "motion.Motion.test_no_picture_while_the_path_moves", "LabRun.cpp",
     "bootNowNs - lastPictureBootNs_ >= kNoPictureNs", "false"),
    ("new pictures do not count", "motion.Motion.test_two_drops_before_the_start_and_then_a_good_run", "LabRun.cpp",
     "    if (PathMoves())\n    {\n        lastPictureBootNs_", "    if (false)\n    {\n        lastPictureBootNs_"),
    ("end time not checked with a silent stream", "motion.Motion.test_silent_stream_ends_at_the_end_time",
     "LabRun.cpp", "bootNowNs >= endDeadlineNs_", "false"),
    ("movement does not stop", "motion.Motion.test_safety_stops", "LabRun.cpp",
     "RequestEnd(ExitReason::HeadsetMoved);", ""),
    ("lift before arming: no rule at all", "motion.Motion.test_lifted_before_the_stop_is_armed", "LabRun.cpp",
     "        CheckMovementBeforeArmed(movementsBefore, tracked, realHead);\n",
     ""),
    ("lift before arming: movements not counted", "motion.Motion.test_lifted_before_the_stop_is_armed", "LabRun.cpp",
     "startClock_.Movements() >= kMovementsLimit",
     "false"),
    ("lift before arming: distance not checked", "motion.Motion.test_lifted_before_the_stop_is_armed", "LabRun.cpp",
     "sinceFirst.IsMoreThan(kFarMetres, kFarDegrees)",
     "false"),
    ("25 cm allowed before arming", "motion.Motion.test_lifted_before_the_stop_is_armed", "LabRun.cpp",
     "kFarMetres = 0.20",
     "kFarMetres = 0.25"),
    ("35 degrees allowed before arming", "motion.Motion.test_lifted_before_the_stop_is_armed", "LabRun.cpp",
     "kFarDegrees = 30.0",
     "kFarDegrees = 35.0"),
    ("only 18 cm allowed before arming", "motion.Motion.test_small_corrections_before_the_stop_is_armed", "LabRun.cpp",
     "kFarMetres = 0.20",
     "kFarMetres = 0.18"),
    ("only 28 degrees allowed before arming", "motion.Motion.test_small_corrections_before_the_stop_is_armed", "LabRun.cpp",
     "kFarDegrees = 30.0",
     "kFarDegrees = 28.0"),
    ("four movements before arming", "motion.Motion.test_lifted_before_the_stop_is_armed", "LabRun.cpp",
     "kMovementsLimit = 3",
     "kMovementsLimit = 4"),
    ("two movements are too many", "motion.Motion.test_small_corrections_before_the_stop_is_armed", "LabRun.cpp",
     "kMovementsLimit = 3",
     "kMovementsLimit = 2"),
    ("lost tracking counts as movement", "motion.Motion.test_small_corrections_before_the_stop_is_armed", "LabRun.cpp",
     "        if (steady_)\n        {\n            ++movements_",
     "        {\n            ++movements_"),
    ("first pose taken without full tracking", "motion.Motion.test_small_corrections_before_the_stop_is_armed", "LabRun.cpp",
     "    if (!tracked)\n    {\n        return;\n    }\n    if (!firstHeadKnown_)",
     "    if (!firstHeadKnown_)"),
    ("the 10 s keep their own reference pose", "motion.Motion.test_slow_creep_across_a_reconnect", "LabRun.cpp",
     "        steadyHead_ = realHead; // from now", "        // from now"),
    ("reference pose taken again at PathStart", "motion.Motion.test_slow_creep_across_a_reconnect", "LabRun.cpp",
     "        LOGI(\"LAB path starts\");\n",
     "        startHead_ = realHead;\n"),
    ("lost tracking does not stop", "motion.Motion.test_safety_stops", "LabRun.cpp",
     "RequestEnd(ExitReason::TrackingLost);", ""),
    ("stop shows one more picture", "motion.Motion.test_safety_stops", "XrApp.cpp",
     "        layerCount = 0;\n        labInterval", "        labInterval"),
    ("low-latency component not used", "records.Records.test_low_latency_component_and_its_fallbacks",
     "VideoDecoder.cpp", "lowLatencyName != nullptr ? AMediaCodec_createCodecByName(lowLatencyName) : nullptr",
     "nullptr"),
    ("no fallback when the low-latency component refuses the format",
     "records.Records.test_low_latency_component_and_its_fallbacks", "VideoDecoder.cpp",
     "status != AMEDIA_OK && byName", "false"),
    ("Qualcomm keys only for H.264", "records.Records.test_low_latency_component_and_its_fallbacks",
     "VideoDecoder.cpp", "videoCodec == protocol::VideoCodec::H264 || videoCodec == protocol::VideoCodec::H265",
     "videoCodec == protocol::VideoCodec::H264"),
    ("no operating rate", "records.Records.test_decoder_is_described_once", "VideoDecoder.cpp",
     'AMediaFormat_setInt32(format, "operating-rate", kLabOperatingRate);', ""),
    ("tracking sent after drawing", "records.Records.test_stamps_are_on_the_right_side_of_the_calls", "XrApp.cpp",
     "#if OXRSYS_TRACKING_SAMPLES_PER_REFRESH == 1 && !OXRSYS_LAB\n        // Send tracking data\n",
     "#if OXRSYS_TRACKING_SAMPLES_PER_REFRESH == 1\n        // Send tracking data\n"),
    ("decoder component not described", "records.Records.test_decoder_is_described_once", "VideoDecoder.cpp",
     'LabLogComponent(newCodec, "createCodecByName");', ""),
    ("decoder described without an order", "records.Records.test_normal_start_without_order", "VideoDecoder.cpp",
     "bool LabLogs() { return lab::TheRun().IsActive(); }", "bool LabLogs() { return true; }"),
    ("stops without the path too", "motion.Motion.test_no_path_without_a_good_order", "LabRun.cpp",
     "else if (pathOn_ && tracked && HasMoved", "else if (tracked && HasMoved"),
    ("frame timing measured from the pick-up", "timing.Timing.test_one_report_per_new_picture_matches_the_records",
     "XrApp.cpp", "frameWakeNs_ - frame.localDecoderOutputTimeNs", "frame.localAcquireTimeNs - frame.localDecoderOutputTimeNs"),
    ("frame timing counts no repeats", "timing.Timing.test_one_report_per_new_picture_matches_the_records", "XrApp.cpp",
     "        refreshesSinceNewPicture_ = std::min<uint32_t>(refreshesSinceNewPicture_ + 1, 0xffff);\n", ""),
    ("frame timing sequence goes on over a reconnect", "timing.Timing.test_a_new_connection_counts_from_zero",
     "XrApp.cpp", "    frameTimingSequence_ = 0;\n", ""),
    ("frame timing in microseconds", "timing.Timing.test_one_report_per_new_picture_matches_the_records", "XrApp.cpp",
     "frame.presentationTimeUs * 1000;", "frame.presentationTimeUs;"),
    ("frame timing only in lab builds", "timing.Timing.test_the_normal_build_reports_too", "VideoDecoder.cpp",
     "        NoteDecoderOutput(info.presentationTimeUs, outputTimeNs);\n", ""),
    ("one tracking sample per refresh", "tracking.Tracking.test_three_samples_per_refresh", "XrApp.cpp",
     "constexpr int kSamples = OXRSYS_TRACKING_SAMPLES_PER_REFRESH;", "constexpr int kSamples = 1;"),
    ("extra samples not predicted", "tracking.Tracking.test_three_samples_per_refresh", "XrApp.cpp",
     "const XrTime target = sampleNs + refresh.leadNs;", "const XrTime target = sampleNs + refresh.leadNs / 2;"),
    ("extra samples bunched", "tracking.Tracking.test_three_samples_per_refresh", "XrApp.cpp",
     "refresh.periodNs * k / kSamples;", "refresh.periodNs * k / (2 * kSamples);"),
    ("extra samples located for the frame loop's time", "tracking.Tracking.test_three_samples_per_refresh", "XrApp.cpp",
     "LocateTrackingSample(target, &packet", "LocateTrackingSample(refresh.packet.timestampNs, &packet"),
    ("extra samples not recorded", "tracking.Tracking.test_three_samples_per_refresh", "XrApp.cpp",
     "            SendTrackingPacket(packet, &extra);\n",
     "            if (trackingSender_) trackingSender_->Send(packet);\n"),
    ("extra samples on the real head", "tracking.Tracking.test_path_drives_every_sample", "XrApp.cpp",
     "                injector.Replace(&packet);\n", ""),
    ("extra samples on the path one refresh late", "tracking.Tracking.test_path_drives_every_sample", "XrApp.cpp",
     "target - refresh.pathStartNs;", "target - refresh.pathStartNs - refresh.periodNs;"),
    # A decoder that stops working (DecoderHealth.h)
    ("no wait for the first input buffer", "records.Records.test_first_input_is_waited_for", "VideoDecoder.cpp",
     "constexpr int64_t kFirstInputWaitUs = 10000;", "constexpr int64_t kFirstInputWaitUs = 0;"),
    ("output thread spins on a dead decoder", "records.Records.test_decoder_error_rebuilds", "VideoDecoder.cpp",
     "            std::this_thread::sleep_for(kOutputErrorPause);\n", ""),
    ("decoder errors taken for a full decoder", "records.Records.test_decoder_error_rebuilds", "VideoDecoder.cpp",
     "    failed_.store(true);\n", ""),
    ("dead decoder never rebuilt", "records.Records.test_decoder_error_rebuilds", "XrApp.cpp",
     "        RebuildDecoderIfDead(nowNs);\n", ""),
    ("no keyframe asked for after a rebuild", "records.Records.test_decoder_error_rebuilds", "XrApp.cpp",
     "        RequestKeyframe(protocol::KEYFRAME_REASON_STREAM_RECOVERY, decoderRebuilds_, true);\n", ""),
    ("no picture after a keyframe not seen", "records.Records.test_decoder_without_output_rebuilds", "VideoDecoder.cpp",
     "        keyframeWithoutOutputNs_.compare_exchange_strong(none, submitTimeNs);", "        (void)none;"),
    ("refused input never rebuilds", "records.Records.test_decoder_refusing_input_rebuilds", "DecoderHealth.h",
     "state.inputRefusedLastNs - std::max(state.inputRefusedFirstNs, drawing.sinceNs) >= kInputRefusedNs", "false"),
    ("one old refusal rebuilds", "parts", "DecoderHealth.h",
     "state.inputRefusedLastNs - std::max(state.inputRefusedFirstNs, drawing.sinceNs) >= kInputRefusedNs",
     "nowNs - state.inputRefusedFirstNs >= kInputRefusedNs"),
    ("a new decoder every frame", "parts", "DecoderHealth.h",
     "if (lastRebuildNs != 0 && nowNs - lastRebuildNs < kRebuildIntervalNs)",
     "if (lastRebuildNs < 0 && nowNs - lastRebuildNs < kRebuildIntervalNs)"),
    ("ordered decoder fault more than once", "records.Records.test_ordered_decoder_faults", "VideoDecoder.cpp",
     "!labFaultDone.exchange(true)", "true"),
    ("stalls count while nothing is drawn", "parts", "DecoderHealth.h",
     "if (drawing.lastNs == 0 || nowNs - drawing.lastNs > kDrawingNs)",
     "if (drawing.lastNs < 0 && nowNs - drawing.lastNs > kDrawingNs)"),
    ("unknown decoder fault accepted", "parts", "LabOrder.cpp",
     'return "unknown decoder_fault";', "order->decoderFault = DecoderFault::None;"),
    # Review of bf58b95
    ("refusals from before drawing count", "records.Records.test_resume_after_not_drawing", "DecoderHealth.h",
     "state.inputRefusedLastNs - std::max(state.inputRefusedFirstNs, drawing.sinceNs) >= kInputRefusedNs",
     "state.inputRefusedLastNs - state.inputRefusedFirstNs >= kInputRefusedNs"),
    ("refusals from before drawing count (rules)", "parts", "DecoderHealth.h",
     "state.inputRefusedLastNs - std::max(state.inputRefusedFirstNs, drawing.sinceNs) >= kInputRefusedNs",
     "state.inputRefusedLastNs - state.inputRefusedFirstNs >= kInputRefusedNs"),
    ("keyframe from before drawing counts", "parts", "DecoderHealth.h",
     "nowNs - std::max(state.keyframeWithoutOutputNs, drawing.sinceNs)", "nowNs - state.keyframeWithoutOutputNs"),
    ("drawing never starts again after a break", "parts", "DecoderHealth.h",
     "if (drawing->lastNs == 0 || nowNs - drawing->lastNs > kDrawingNs)", "if (drawing->lastNs == 0)"),
    ("keyframe without its VPS into a new codec", "records.Records.test_new_decoder_takes_only_whole_keyframes",
     "VideoDecoder.cpp", "    if (needsWholeKeyframe_ && !wholeKeyframe)\n", "    if (false)\n"),
    ("health not reset for a new codec", "records.Records.test_decoder_error_rebuilds", "VideoDecoder.cpp",
     "    ResetHealth();\n    imageReader_", "    imageReader_"),
    ("refusal clock never reset by a taken buffer", "records.Records.test_healthy_decoder_is_kept", "VideoDecoder.cpp",
     "    NoteInputTaken(submitTimeNs);\n", ""),
    ("first input buffer waited for every time", "records.Records.test_healthy_decoder_is_kept", "VideoDecoder.cpp",
     "    inputWaitDone_ = true;\n", ""),
    ("first input waited for until one is taken", "records.Records.test_decoder_refusing_input_rebuilds",
     "VideoDecoder.cpp", "    inputWaitDone_ = true;\n", ""),
    ("output never clears the keyframe timer", "records.Records.test_healthy_decoder_is_kept", "VideoDecoder.cpp",
     "        keyframeWithoutOutputNs_.store(0);\n", ""),
    ("any refused input buffer counts as an error", "records.Records.test_healthy_decoder_is_kept", "VideoDecoder.cpp",
     "    if (code != AMEDIACODEC_INFO_TRY_AGAIN_LATER)\n    {\n        NoteError", "    {\n        NoteError"),
    ("rebuild on the render thread", "records.Records.test_rebuild_does_not_stop_drawing", "XrApp.cpp",
     "        pendingDecoderRebuild_ = why;\n", "        RebuildDecoderOnWorker(why);\n"),
    ("new codec started under the decoder's lock", "records.Records.test_rebuild_does_not_stop_drawing", "XrApp.cpp",
     "    bool prepared = VideoDecoder::Prepare(plan, &parts);\n",
     "    std::unique_lock<std::mutex> held(videoDecoderMutex_);\n"
     "    bool prepared = VideoDecoder::Prepare(plan, &parts);\n    held.unlock();\n"),
    ("rebuild result never taken", "records.Records.test_decoder_error_rebuilds", "XrApp.cpp",
     "decoderRebuildResult_.exchange(DecoderRebuildResult::None)", "DecoderRebuildResult::None"),
    # Review of c3b3a01
    ("Install ignores the generation", "records.Records.test_rebuild_races_a_codec_change", "VideoDecoder.cpp",
     "    if (generation_ != parts->plan.generation)\n    {\n        return false;\n    }\n    Swap(parts);",
     "    if (false)\n    {\n        return false;\n    }\n    Swap(parts);"),
    ("rebuilt codec need not start with a whole keyframe", "records.Records.test_rebuild_in_the_middle_of_a_keyframe",
     "VideoDecoder.cpp", "    needsWholeKeyframe_ = true;\n", ""),
    ("H.264 keyframe start not recognised", "records.Records.test_h264_keyframe_needs_its_sps", "VideoDecoder.cpp",
     "(header & 0x1F) == 7", "(header & 0x1F) == 8"),
    ("fallback without shutting the dead one down",
     "records.Records.test_new_decoder_when_the_old_one_holds_the_hardware", "XrApp.cpp",
     "videoDecoder_->DetachForRebuild(&plan, &parts)", "false"),
    ("fallback under the decoder's lock", "records.Records.test_new_decoder_when_the_old_one_holds_the_hardware",
     "XrApp.cpp", "            VideoDecoder::Release(&parts);\n            prepared = VideoDecoder::Prepare(plan, &parts);\n",
     "            std::unique_lock<std::mutex> held(videoDecoderMutex_);\n            VideoDecoder::Release(&parts);\n"
     "            prepared = VideoDecoder::Prepare(plan, &parts);\n            held.unlock();\n"),
    ("network thread makes its own decoder during the fallback",
     "records.Records.test_new_decoder_when_the_old_one_holds_the_hardware", "XrApp.cpp",
     "videoDecoder_ && !videoDecoder_->IsWaitingForRebuild() &&", "videoDecoder_ &&"),
    ("keyframe timer never set", "records.Records.test_decoder_without_output_rebuilds", "VideoDecoder.cpp",
     "    if (wholeKeyframe)\n    {\n        // The oldest", "    if (false)\n    {\n        // The oldest"),
    # Review of ea37365
    ("AbandonRebuild keeps waiting", "records.Records.test_new_decoder_does_not_start_twice", "VideoDecoder.cpp",
     "    if (generation_ == plan.generation)\n    {\n        waitingForRebuild_ = false;",
     "    if (generation_ == plan.generation)\n    {\n        (void)0;"),
    ("Detach keeps waitingForRebuild", "records.Records.test_codec_change_after_a_fallback",
     "VideoDecoder.cpp", "    waitingForRebuild_ = false;\n    outputThreadRunning_", "    outputThreadRunning_"),
    ("DetachForRebuild ignores the generation", "records.Records.test_failed_rebuild_races_a_codec_change",
     "VideoDecoder.cpp", "codec_ == nullptr || generation_ != plan->generation", "codec_ == nullptr"),
    ("P frames into a new codec on a stream that starts mid-GOP",
     "records.Records.test_stream_starting_with_p_frames", "VideoDecoder.cpp",
     "    if (needsWholeKeyframe_ && !wholeKeyframe)\n", "    if (false)\n"),
    ("120 Hz builds ask for 90 Hz", "rate120.Rate120.test_120_hz_builds_ask_for_120_hz_at_the_start", "XrApp.cpp",
     "static_cast<float>(OXRSYS_PREFERRED_DISPLAY_REFRESH_RATE_HZ);", "90.0f;"),
    ("the Mac's rate is ignored", "rate120.Rate120.test_the_mac_decides_the_rate", "XrApp.cpp",
     "if (!InitializeDisplayRefreshRate(static_cast<float>(server.refreshRateHz)))",
     "if (!InitializeDisplayRefreshRate(kPreferredDisplayRefreshRateHz))"),
    ("frame timing reports the 90 Hz period", "rate120.Rate120.test_frame_timing_and_records_at_120_hz", "XrApp.cpp",
     "std::min<int64_t>(predictedDisplayPeriodNs_, 0xffffffffLL));", "std::min<int64_t>(11111111LL, 0xffffffffLL));"),
    ("extra samples spaced for 90 Hz", "rate120.Rate120.test_three_samples_per_refresh_at_120_hz", "XrApp.cpp",
     "refresh.periodNs * k / kSamples;", "11111111LL * k / kSamples;"),
    # FrameTiming version 2: the wake lead
    ("wake lead not sent", "timing.Timing.test_the_wake_lead", "XrApp.cpp",
     "pendingFrameTiming_.wakeLeadNs = static_cast<int32_t>(frameWakeLeadNs_);", "(void)frameWakeLeadNs_;"),
    ("FrameTiming sent with the 24 bytes of version 1", "timing.Timing.test_one_report_per_new_picture_matches_the_records",
     "XrApp.cpp", "&pendingFrameTiming_, sizeof(pendingFrameTiming_));\n        }",
     "&pendingFrameTiming_, protocol::FRAME_TIMING_BASE_SIZE);\n        }"),
    ("wake lead out of its range sent", "timing.Timing.test_no_wake_lead_out_of_its_range", "XrApp.cpp",
     "frameWakeLeadNs_ >= 1000000 && frameWakeLeadNs_ <= 200000000", "true"),
    ("wake lead of the wrong clock", "timing.Timing.test_the_wake_lead", "XrApp.cpp",
     "frameWakeLeadNs_ = frameState.predictedDisplayTime - (frameWakeNs_ + xrMinusSteadyNs);",
     "frameWakeLeadNs_ = frameState.predictedDisplayTime - (frameWakeNs_ + xrMinusSteadyNs) - frameState.predictedDisplayPeriod;"),
    # FrameTiming only once the display has the rate asked for
    ("reports while the display switches", "timing.Timing.test_no_report_while_the_display_switches", "XrApp.cpp",
     "frameWakeNs_ > 0 && rateKnown)", "frameWakeNs_ > 0 && predictedDisplayPeriodNs_ > 0)"),
    ("reports while the display switches to 120 Hz", "rate120.Rate120.test_frame_timing_and_records_at_120_hz",
     "XrApp.cpp", "frameWakeNs_ > 0 && rateKnown)", "frameWakeNs_ > 0 && predictedDisplayPeriodNs_ > 0)"),
    # Review of 7bff812
    ("refreshes counted from the last reported picture", "timing.Timing.test_no_report_while_the_display_switches",
     "XrApp.cpp", "                                frameTimingPending_ = true;\n                            }\n                        }\n"
     "                        refreshesSinceNewPicture_ = 0;\n",
     "                                frameTimingPending_ = true;\n                                refreshesSinceNewPicture_ = 0;\n"
     "                            }\n                        }\n"),
    ("no report while the display never has the rate", "timing.Timing.test_reports_when_the_display_never_has_the_rate",
     "XrApp.cpp", "std::chrono::steady_clock::now() - refreshRequestTime_).count());\n                        if",
     "std::chrono::steady_clock::now() - refreshRequestTime_).count(), INT64_MAX);\n                        if"),
    ("lab lead assumes one epoch", "timing.Timing.test_the_wake_lead", "XrApp.cpp",
     "    xrMinusSteadyNs = xrMinusSteadyNs_;\n", "    (void)xrMinusSteadyNs_;\n"),
    ("wake lead warning every frame", "timing.Timing.test_one_report_per_new_picture_matches_the_records", "XrApp.cpp",
     "                                    frameWakeLeadWarned_ = true;\n", ""),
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
            variants = {"records": {"FAKE_HEADSET": ["-DOXRSYS_LAB=1"]},
                        "motion": {"FAKE_HEADSET": ["-DOXRSYS_LAB=1", "-DOXRSYS_LAB_MOTION=1"]},
                        "rates": {"FAKE_NORMAL": [], "FAKE_PLAIN": ["-DOXRSYS_LAB=1"],
                                  "FAKE_MOTION": ["-DOXRSYS_LAB=1", "-DOXRSYS_LAB_MOTION=1"]},
                        "timing": {"FAKE_HEADSET": ["-DOXRSYS_LAB=1"], "FAKE_NORMAL": []},
                        "tracking": {"FAKE_HEADSET": ["-DOXRSYS_LAB=1", "-DOXRSYS_LAB_MOTION=1"],
                                     "FAKE_RECORDS": ["-DOXRSYS_LAB=1"]},
                        "rate120": {"FAKE_PLAIN120": ["-DOXRSYS_LAB=1"],
                                    "FAKE_MOTION120": ["-DOXRSYS_LAB=1", "-DOXRSYS_LAB_MOTION=1"],
                                    "FAKE_PLAIN90": ["-DOXRSYS_LAB=1"]}}[suite]
            environment["FAKE_HEADSET"] = "-"
            # build-host.sh runs LAB_JOBS compilers at once and four faults are tried at once: 4 in all.
            environment.setdefault("LAB_JOBS", "1")
            if suite == "tracking":
                environment["TRACKING_SAMPLES"] = "3"
            builds = []
            for variable, options in variants.items():
                # The 120 Hz builds as lab/test.sh makes them; every other one at the lab builds' 90 Hz.
                rate = {"LAB_DISPLAY_RATE_HZ": "120", "TRACKING_SAMPLES": "3"} if variable.endswith("120") else {}
                builds.append(([str(TESTS / "build-host.sh"), str(folder / variable)] + options, rate))
                environment[variable] = str(folder / variable / "fake_headset")
            check = [sys.executable, str(TESTS / f"test_{suite}.py")] + case.split()
        for build, rate in builds if test != "parts" else [(build, {})]:
            built = subprocess.run(build, env=dict(environment, **rate), capture_output=True, text=True)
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
