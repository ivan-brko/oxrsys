# Lab option "surface": the decoder writes into a surface swapchain

A lab prototype that skips the client's own drawing of the video. It is off unless `lab-perf.txt` has the word
`surface`, and only lab builds have it. The word `metrics` adds the runtime's `XR_META_performance_metrics`
counters to the `LAB perf stats` line, with or without `surface`.

## What it does

- At instance creation the client enables `XR_KHR_android_surface_swapchain` and
  `XR_FB_android_surface_swapchain_create`. If the runtime lacks one of them, or `XR_KHR_convert_timespec_time`,
  the client logs `LAB surface refused: ...` and the normal path draws as before.
- With the other swapchains it makes one surface swapchain, `2 * width` by `height` (both eyes side by side, as the
  stream has them), with `SYNCHRONOUS | USE_TIMESTAMPS`. Its Java `Surface` becomes an `ANativeWindow`. The frame
  thread is attached to the VM only while it does this.
- MediaCodec is configured with that window instead of an `AImageReader`. Its output thread releases each picture
  with `AMediaCodec_releaseOutputBufferAtTime`, as ALVR does (`alvr/client_core/src/video_decoder/android.rs`, MIT).
  The timestamp is the display time the Mac drew the picture for (the lab id echoed in the render pose, converted
  from XrTime to `CLOCK_MONOTONIC`), minus 4 ms. Without an id it is the release time, and it is never more than
  100 ms after the release.
- With `USE_TIMESTAMPS` the compositor takes, for each refresh, the newest queued picture whose timestamp is not
  later than that refresh's display time. The 4 ms margin covers small differences between the compositor's idea of
  the display time and our prediction. It is less than half a refresh at 120 Hz, so a picture is never due one
  refresh early.
- While there is video the app draws nothing. `RenderFrame` and the blit do not run. The projection layer has one
  view per eye, and each view's `imageRect` is that eye's half of the surface swapchain. If `xrEndFrame` refuses the
  layer, the client logs that once and from then on submits one quad per eye, each 10 m away and filling that eye's
  field of view.
- The pose of each view is the render pose of the picture that the client expects the compositor to take for that
  refresh. `lab::SurfaceLatch` (LabSurface.h) models the queue the way BufferQueue handles presentation times:
  - First in, first out. The front picture is retired while the next one is due, then taken if it is due itself.
  - A composition happens 4 ms before the display time. That is an estimate, from
    `persist.oculus.timewarpRenderTime=2.7`.
  - Pictures that are already queued count. So do pictures whose render pose has come but which the decoder has not
    given yet. The model expects those after the learned delay from render pose to release (mean plus two
    deviations).
  - Afterwards the same model decides which picture each submitted refresh showed. The stats line counts
    `surface_match` (the pose was that picture's), `surface_mismatch`, `surface_none` and `surface_ahead` (submitted
    before the picture was released).
- Only the decoder's output thread releases pictures, and the frame thread never waits for it. In synchronous mode a
  release waits for a free buffer. To keep that from happening, never more than 2 pictures that no composition has
  taken are queued; any further picture is dropped (`surface_dropped`). The stats line also has the slowest release
  call (`surface_call_max_us`) and how many took over 2 ms (`surface_slow`).
- Rebuilds: a surface has one producer at a time. On this path the new codec is never made beside the old one:
  - The old codec is detached, stopped and deleted first.
  - The new codec is configured with the same window.
  - The pictures the old codec queued are no longer expected to be shown.
- At session stop the network (and with it the decoder) stops first. Then the window reference is released and the
  surface swapchain is destroyed. `LAB surface totals` gives the counts for the whole session.

## What the records and reports mean on this path

- `QuestInterval.presentation_time_us` is the picture whose pose was submitted for that refresh, which is the picture
  the model expects the compositor to show.
- `acquire_ns` is set in the first refresh with that picture: the time the picture went into the surface. It is 0 if
  the picture was submitted before it was released. Its decoder output is in `QuestFrame` either way.
- FrameTiming keeps its literal meaning: the time from decoder output to the wake-up of the refresh whose layer first
  carries the picture. When the picture is submitted ahead of its release, the report goes out once the picture is
  out. The value is often negative here. The Mac's phase lock target was tuned for the draw path, so it needs new
  tuning for this one. The useful target is decoder output shortly before the composition, at about display time
  minus 4 ms, not before the app's wake-up.

## What this path gives up

- Our YUV shader. The runtime converts the decoder's buffer, and its colour matrix and range may differ from ours.
- Our crop, scale and padding of the picture (blit offsets, content UVs). Each view rectangle is half of the
  encoded picture, at the size the stream configuration gives. Before the first configuration it is half of the
  surface swapchain's declared size.
- Foveated encoding and client upscaling. Both need our shader. The compositor shows the encoded picture, and the
  client logs an error when the stream has either one. Turn both off on the Mac for this path.
- The client's own reprojection and pose correction: the compositor's timewarp is the only correction.
- Passthrough and the shell's passthrough modes while there is video. The layer is opaque, and packed-alpha streams
  are not handled. The shell still draws when there is no video.
- Fixed foveated rendering on our swapchains, which no longer carry the video.
- Any check of the picture by the app. There is no visual verification without a capture, and this prototype was
  tested only against `lab/tests/fake_headset.cpp`.

## Risks

- Whether the Quest runtime accepts a projection layer on a surface swapchain is unknown. If it does not, the quad
  per eye is a fallback with a flat picture.
- What `imageRect` units mean on a surface swapchain when the producer's buffer is not the declared size. The client
  assumes they are the buffer's pixels.
- What the compositor passes as the expected present time (its own vsync, or our display time), and how many buffers
  the surface really has. `kSurfaceMaxQueued` is 2 on the assumption of at least 3 buffers, one of them held by the
  compositor.
- Codec2 on the Quest may block in `releaseOutputBufferAtTime` even when buffers are free. `surface_call_max_us` and
  `surface_slow` show it.
- The 4 ms composition lead is an estimate. If it is wrong, `surface_mismatch` rises; the picture shown does not
  change.
- Stream resizes after the first configuration are not handled beyond what the decoder does.

## How to measure the gain on the bench (no capture, no screenshots)

Run pairs of runs with the same order, path and Mac build. One has `lab-perf.txt` = `metrics`, the other `surface
metrics`. Also do it at 90 and at 120 Hz.

1. Latency from the records. For each picture, take its first interval (join on `presentation_time_us`). Compare
   `display_ns` against the Mac's `MacFrame` submit time and against `QuestFrame` decoder output. The display wait is
   the difference between decoder output and `display_ns`. The draw path shows about 19 ms here, and the surface path
   should cut most of it.
2. Pose accuracy: the stats line's `surface_match / (match + mismatch + none)`. On the draw path the submitted pose is
   always that of the drawn picture. Here a mismatch means the compositor warped a picture with the wrong pose. The
   interval records' `drawn_head` and `real_head` still give the motion error per refresh.
3. Health: `surface_dropped`, `surface_slow`, `surface_call_max_us`, and the decoder's health lines (no rebuild
   storms).
4. Runtime view: the `meta:` counters in the stats line. The `LAB metrics` line at session start lists them; the
   compositor's dropped-frame and latency counters are the useful ones. Compare them between the pair.
5. Phase lock: watch the Mac's FrameTiming handling. On this path it needs the new target described above, or it
   must be held fixed for the comparison.
