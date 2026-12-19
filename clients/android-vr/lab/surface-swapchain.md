# Lab option "surface": the decoder writes into a surface swapchain

A lab prototype that skips the client's own drawing of the video. It is off unless `lab-perf.txt` has the word
`surface`, and only lab builds have it. The word `metrics` adds the runtime's `XR_META_performance_metrics`
counters to the `LAB perf stats` line, with or without `surface`. Use it on both paths, so the two are compared by the
runtime's numbers and not only by ours.

## What it does

- At instance creation the client enables `XR_KHR_android_surface_swapchain` and
  `XR_FB_android_surface_swapchain_create`. If the runtime lacks one of them, or `XR_KHR_convert_timespec_time`,
  the client logs `LAB surface refused: ...` and the normal path draws as before.
- The surface swapchain is declared at the size of the decoder's pictures: both eyes side by side, as the server
  announced them (or as a stream configuration changes them). Each eye's `imageRect` is half of that. A view's
  rectangle then means the same whether the runtime measures it in the declared size or in the producer's buffers.
  - The client asks for a surface of the announced size when it connects, and a decoder asks for one of its size
    when it is made. The frame thread makes the surface at the start of its next refresh, with
    `SYNCHRONOUS | USE_TIMESTAMPS`, and attaches to the VM only while it does. A decoder's thread waits for it (up to
    250 ms, and only while the frame thread runs refreshes) without the decoder's lock, which the frame thread takes.
  - A new size takes a new decoder and a new surface. The old codec is stopped without the decoder's lock, and the
    old surface goes only once no codec writes into it. A rebuild holds the surface while it has no codec in it.
- MediaCodec writes into that window instead of an `AImageReader`. Its output thread releases each picture with
  `AMediaCodec_releaseOutputBufferAtTime`, as ALVR does (`alvr/client_core/src/video_decoder/android.rs`, MIT). The
  timestamp is the picture's lab id, minus 4 ms. The lab id is the display time of the refresh in which the tracking
  sample was taken.
- With the real Mac that time has always passed when the picture comes out of the decoder, because the stream takes
  longer than the client's lead. So `USE_TIMESTAMPS` changes nothing in practice: the compositor takes the newest
  picture that is in the queue when it composes. That is the gain of this path. A picture no longer waits for the app's
  next frame and draw; it waits only for the next composition. A timestamp would hold a picture back only if it named a
  later display time. That would add latency for even pacing, and this prototype does not do it.
- While there is video the app draws nothing: `RenderFrame` and the blit do not run.
  - The projection layer has one view per eye on the surface swapchain.
  - If `xrEndFrame` refuses that layer (validation, layer, rectangle or handle errors only), the client submits one
    quad per eye, 10 m away. Any other failure of `xrEndFrame` changes nothing.
  - If the runtime refuses the quads too, the option ends. The decoder gets an image reader again, the surface goes,
    and the normal path draws from then on.
- The pose of each view is the render pose of the picture the client expects the compositor to take for that refresh.
  `lab::SurfaceLatch` models the queue as BufferQueue does with presentation times: first in, first out, with a
  composition 4 ms before the display time. It counts pictures already queued, and also pictures whose render pose has
  come but which the decoder has not given yet. The model expects those after the learned delay from render pose to
  release, plus two deviations. For a render pose that came before the codec started, the delay counts from the
  codec's start: that picture waited for the codec, not for the stream.
- Only the decoder's output thread releases pictures. At most 2 pictures that no composition took are queued; any
  further one is dropped (`surface_dropped`).
- Rebuilds: the old codec always goes before the new one connects, because a surface has one producer at a time.
- At session stop the network (and with it the decoder) stops first. Then the window reference is released and the
  surface swapchain destroyed. `LAB surface totals` gives the counts for the whole session.

## What the numbers mean, and what they cannot show

- `surface_match`, `surface_mismatch`, `surface_none` and `surface_ahead` are the client's own model of the compositor.
  So is the picture named by a record's `presentation_time_us`. The fake headset of the tests composes with the same
  4 ms lead, so the tests show only that the client follows its own model. A real compositor that takes pictures at
  another time would not show in these counts.
- What the consumer really took comes from MediaCodec's frame-rendered callback (`AMediaCodec_setOnFrameRenderedCallback`,
  Android 13, looked up at run time). The log says `LAB surface: frame-rendered callback set` or `not available`.
  - `surface_rendered` counts the pictures MediaCodec reports as rendered. `surface_rendered_model_shown` counts how
    many of those the model had shown too: on the headset the two should be equal.
  - `surface_rendered_after_release_max_us` is the longest wait in the queue.
  - Whether MediaCodec reports a SurfaceTexture consumer's latch (rather than a later buffer return) is not known; that
    is the first thing to look at on the headset.
- Other read-backs looked at:
  - `XR_FB_swapchain_update_state_android_surface` sets the surface's buffer size; it reports nothing about latches.
  - `XR_META_performance_metrics` has per-app and per-compositor counters (such as `app/motion_to_photon_latency` and
    `compositor/dropped_frame_count`). The `LAB metrics` line at session start lists what the runtime has. Nothing
    there names the picture a refresh showed.
  - So the frame-rendered callback is the only per-picture signal of the real latch.
- `QuestInterval.acquire_ns` is when the picture went into the surface, set in the first refresh with that picture. It
  is 0 when the picture was submitted before it was released; its decoder output is in `QuestFrame`.
- FrameTiming keeps its literal meaning: from decoder output to the wake-up of the refresh whose layer first carries
  the picture. It is often negative here, so the Mac's phase lock needs a new target on this path, or must be held
  fixed for a comparison.

## The first headset run (120 Hz, 19 Dec)

- Video flowed: about 1200 pictures per 10 s went into the surface, and the runtime's `app/motion_to_photon_latency`
  was 17.4 to 17.8 ms, against 20.6 ms on the normal path.
- The Mac heard of no picture: its "client latency" lines come from the client's latency report, which only the
  normal path's drawing filled. Now the surface path fills it for each picture, with compositor and total time to
  the model's latch. The log says so once. A picture submitted ahead of its release (about a quarter in that run)
  gets its sample once it is out, to the latch of the first refresh after its release.
- The report itself cannot say that these times are modelled. `LatencyReport` has three reserved bytes, which the
  Mac neither checks nor logs, so a flag there would need a change to the protocol and to the Mac's log line.
- `surface_match` was 3 to 9 % (26 to 104 per 10 s); `surface_mismatch` was about 1100 per 10 s. The records explain
  it:
  - The app's frame goes about 15 ms before the display time. It carries the newest picture then, which came out of
    the decoder 1.5 ms (median) before the submit, 16.5 ms before the display time.
  - Pictures come every 8.3 ms. So by the model's latch, 4 ms before the display time, one or two newer pictures are
    in the surface. The render poses of those had not come when the frame went, so the model could not expect them.
  - The submitted picture is the newest one out 10 ms before the display time in 93 % of the refreshes, and the
    newest one out 4 ms before it in 3 %.
  - So the counts are the model's honest verdict on its own 4 ms assumption, not broken accounting. Either the Quest's
    compositor takes its picture much earlier than 4 ms before the display time (the runtime's
    `compositor/reprojection_latency` was 12.6 ms), or the path shows newer pictures than the pose submitted. Only the
    frame-rendered callback can tell which.
  - To try the first: `lead=<ms>` in `lab-perf.txt` (whole ms, 0 to 20; 4 without it) moves the model's latch, and
    so the picture whose pose the frame carries. The "LAB surface: on" line gives the lead used. A sweep of 8, 10
    and 12 ms shows the one with the most `surface_match`.
- That callback said -10002, which was this client's own code for "not found". The lookup now also opens
  libmediandk, and the log says the API level and where the symbol was found.
- The decoder's line came at the start only, and logcat had dropped it by the time the bench read the log. It now
  comes again with every stats line.

## What this path gives up

- Our YUV shader. The runtime converts the decoder's buffer, and its colour matrix and range may differ from ours.
- Foveated encoding and client upscaling, which need our shader. The compositor shows the encoded picture, and the
  client logs an error. Turn both off on the Mac for this path.
- The client's own pose correction: the compositor's timewarp is the only correction.
- Passthrough and the shell's passthrough modes while there is video. The layer is opaque, and packed-alpha streams
  are not handled.
- Fixed foveated rendering on our swapchains, which no longer carry the video.
- Any visual check: there is none without a capture. This path has only been run against
  `lab/tests/fake_headset.cpp`.

## Risks

- Whether the Quest runtime accepts a projection layer on a surface swapchain is unknown; if it does not, the quads are
  flat.
- In synchronous mode the codec waits in `dequeueBuffer` for a free buffer of the surface. A queue the compositor
  drains too slowly shows up as decoder stalls, and then as health rebuilds; `releaseOutputBufferAtTime` itself does
  not wait. The limit of 2 queued pictures assumes the surface has at least 3 buffers plus those the codec holds. Watch
  `surface_dropped`, the decoder's health lines and `surface_call_max_us`.
- The 4 ms composition lead and the 4 ms timestamp margin are estimates. The first changes only the counts; the second
  matters only for pictures timestamped in the future, which the real Mac does not send.
- A decoder that asks for its surface waits up to 200 ms for the frame thread. A frame thread that is blocked longer
  costs that decoder, and the next video piece tries again.

## How to measure the gain on the bench (no capture, no screenshots)

Run pairs of runs with the same order, path and Mac build. One has `lab-perf.txt` = `metrics`, the other `surface
metrics`. Do it at 90 and at 120 Hz.

1. Runtime ground truth on both paths: the `meta:` counters of the stats lines (motion-to-photon latency, dropped
   frames). They are measured the same way on both paths.
2. Latency from the records. For each picture, from the Mac's submit (`MacFrame`) to its decoder output (`QuestFrame`)
   and to `display_ns` of its first interval. On the surface path, `display_ns` is the model's refresh. Check it
   against `surface_rendered` and `surface_rendered_model_shown` before trusting it.
3. Pose: `surface_match / (match + mismatch + none)` is the model's. `surface_rendered_model_shown / surface_rendered`
   says whether the model is right.
4. Health: `surface_dropped`, `surface_slow`, `surface_call_max_us`, and the decoder's health lines (no rebuild
   storms).
5. Phase lock: on this path it needs the new target described above, or it must be held fixed for the comparison.
