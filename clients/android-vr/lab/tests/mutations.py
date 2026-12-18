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
    # Lab options of LabPerf.h (lab-perf.txt): test_perf.py and the parts.
    ("perf: unknown words ignored", "parts", "LabPerf.cpp", "if (!TakeWord(word, &parsed))",
     "if (!TakeWord(word, &parsed) && false)"),
    ("perf: p1boost asks for high", "parts", "LabPerf.cpp", 'word == "p1" ? 50 : 75;', "50;"),
    ("perf: a long file accepted", "parts", "LabPerf.cpp", "kMaxFileBytes = 256", "kMaxFileBytes = 512"),
    ("perf: performance settings enabled without the file", "perf.Perf.test_without_the_file_nothing_changes",
     "XrApp.cpp", "const bool labPerfSettings = lab::Perf().UsesPerfSettings() &&",
     "const bool labPerfSettings = true &&"),
    ("perf: levels not set at the session start", "perf.Perf.test_levels", "XrApp.cpp",
     "            LabApplyPerfSettings();\n", ""),
    ("perf: only the CPU level set", "perf.Perf.test_levels", "XrApp.cpp",
     'setLevel(XR_PERF_SETTINGS_DOMAIN_GPU_EXT, "gpu", perf.gpuLevel);', ""),
    ("perf: level set without the extension", "perf.Perf.test_levels_without_the_extension", "XrApp.cpp",
     "if (xrPerfSettingsSetPerformanceLevelEXT_ == nullptr)", "if (false)"),
    ("perf: notices of the wrong sub-domain", "perf.Perf.test_notices_of_the_runtime_are_logged", "XrApp.cpp",
     '{"?", "compositing", "rendering", "thermal"}', '{"compositing", "rendering", "thermal", "?"}'),
    ("perf: impaired shown as warning", "perf.Perf.test_notices_of_the_runtime_are_logged", "XrApp.cpp",
     ': value == XR_PERF_SETTINGS_NOTIF_LEVEL_IMPAIRED_EXT ? "impaired"', ': value == XR_PERF_SETTINGS_NOTIF_LEVEL_IMPAIRED_EXT ? "warning"'),
    ("perf: no wait before the picture goes back", "perf.Perf.test_without_the_file_nothing_changes", "XrApp.cpp",
     ": videoDecoder_->AcquireFrame(&frame, [](void*) { glFinish(); return -1; }, nullptr);",
     ": videoDecoder_->AcquireFrame(&frame, [](void*) { return -1; }, nullptr);"),
    ("perf: fence not flushed", "perf.Perf.test_fence_instead_of_glfinish", "XrApp.cpp",
     "            glFlush(); // the fence gets its fd", "            // the fence gets its fd"),
    ("perf: no glFinish when no fence is made", "perf.Perf.test_fence_falls_back_to_glfinish", "XrApp.cpp",
     "    glFinish();\n    return -1;\n}", "    return -1;\n}"),
    ("perf: fence not given with the picture", "perf.Perf.test_fence_instead_of_glfinish", "VideoDecoder.cpp",
     "AImage_deleteAsync(currentImage_, releaseFence);", "AImage_delete(currentImage_);"),
    ("perf: cache takes any image", "perf.Perf.test_one_image_per_buffer", "XrApp.cpp",
     "if (entry.buffer == buffer)", "if (true)"),
    ("perf: cache kept for a new image reader", "perf.Perf.test_one_image_per_buffer", "XrApp.cpp",
     "if (readerGeneration != labImageCacheGeneration_)", "if (false)"),
    ("perf: cache without its own buffer reference", "perf.Perf.test_one_image_per_buffer", "XrApp.cpp",
     "    AHardwareBuffer_acquire(buffer);\n    labImageCache_.push_back", "    labImageCache_.push_back"),
    ("perf: cached image destroyed after binding", "perf.Perf.test_one_image_per_buffer", "XrApp.cpp",
     "if (!lab::Perf().cache) // the cache keeps", "if (true) // the cache keeps"),
    ("perf: cache not emptied with the GL resources", "perf.Perf.test_one_image_per_buffer", "XrApp.cpp",
     "    LabClearImageCache();\n#endif\n    hasVideoTexture_ = false;", "#endif\n    hasVideoTexture_ = false;"),
    ("perf: cache failure logged as the client buffer's", "perf.Perf.test_an_image_that_cannot_be_made", "XrApp.cpp",
     "else if (decodedFrameCount_ <= 5 && !lab::Perf().cache)", "else if (decodedFrameCount_ <= 5)"),
    ("perf: cache never full", "perf.Perf.test_more_buffers_than_the_cache_holds", "XrApp.cpp",
     "constexpr size_t kMaxImages = 12;", "constexpr size_t kMaxImages = 64;"),
    ("perf: another thread given to the runtime", "perf.Perf.test_thread_of_the_frame_loop", "XrApp.cpp",
     "static_cast<uint32_t>(gettid())", "static_cast<uint32_t>(gettid() + 1)"),
    ("perf: thread set without the extension", "perf.Perf.test_thread_of_the_frame_loop", "XrApp.cpp",
     "if (xrSetAndroidApplicationThreadKHR_ == nullptr)", "if (false)"),
    ("perf: stats every second", "perf.Perf.test_all_together", "XrApp.cpp",
     "labPerfStats_.Due(labInterval.display_ns, 10000000000)", "labPerfStats_.Due(labInterval.display_ns, 1000000000)"),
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
                        "perf": {"FAKE_HEADSET": ["-DOXRSYS_LAB=1"]},
                        "tracking": {"FAKE_HEADSET": ["-DOXRSYS_LAB=1", "-DOXRSYS_LAB_MOTION=1"],
                                     "FAKE_RECORDS": ["-DOXRSYS_LAB=1"]}}[suite]
            environment["FAKE_HEADSET"] = "-"
            # build-host.sh runs LAB_JOBS compilers at once and four faults are tried at once: 4 in all.
            environment.setdefault("LAB_JOBS", "1")
            if suite == "tracking":
                environment["TRACKING_SAMPLES"] = "3"
            builds = []
            for variable, options in variants.items():
                builds.append([str(TESTS / "build-host.sh"), str(folder / variable)] + options)
                environment[variable] = str(folder / variable / "fake_headset")
            check = [sys.executable, str(TESTS / f"test_{suite}.py")] + case.split()
        for build in builds if test != "parts" else [build]:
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
