# Native recording format

Choose a new or empty recording directory. Each recording owns its output directory;
starting another recording there fails without replacing existing data. Software
Windows Media Foundation H.264 encoding and MP4 muxing run on one owning worker.
The worker initializes COM/MF and finalizes every opened video before exiting.
Windows must provide the Media Foundation H.264 encoder and MP4 sink (Windows N
editions may require the Media Feature Pack).

* `part_0001_cam0.mp4` through `part_0001_cam3.mp4`: four H.264 videos, preserving
  the transmitted width, height and orientation. Padded input rows are compacted
  into NV12. Nominal frame rate and bitrate come from recording settings.
* `frames.csv`: one row per encoded frame, identifying video part, camera, source
  session and host generation, producer generation, group/frame IDs, wire sequence,
  raw capture timestamp, descriptive system timestamp, video PTS, mapped timestamp
  and independent validity/sync flags, clock/source/generation, geometry and
  exposure metadata. `simulated` is recorded per row.
* `imu.csv`: source session, header timestamp, sensor/accel/gyro/FSYNC times and
  sequence information, status/CRC, SI acceleration and angular velocity,
  temperature, complete time mapping provenance and simulated flag. IMU-only
  recording does not create frame CSVs or MP4s.
* `manifest.json`: recording options, explicit simulated/device provenance,
  accepted complete-group/sample counts, dropped queue counts, errors and each
  part's source session, dimensions, files and per-camera submitted frame counts.

The manifest's drop counters describe the recorder queues. To check end-to-end
IMU continuity, compare `sample_sequence` within each source session in `imu.csv`;
a missing sequence can originate before the recorder accepts the sample.

Video PTS is `(source header capture ns - part origin ns) / 100`, where the origin
is the earliest camera timestamp in the first group of the part. Arrival times and
mapped UTC never drive video PTS. Capture gaps remain gaps; sample durations use
the nominal `1/fps`, including the last frame. Session identity, host/producer
generation, source-session metadata, source provenance, dimensions or raw clock
domain changes start a new part. Any camera's regressing raw timestamp also starts
a new part. File names and `frames.csv` associate each video with its source.

The receiver enqueues immutable complete groups by shared ownership. It never
encodes or waits for encoder work. Pending queues hold at most eight groups and
96 MiB of image wire data, plus 8192 IMU samples. Full queues reject the newly
arrived item and increment a visible drop counter. `stop()` stops accepting new
items, drains accepted queues and joins the worker. An encoding/file error closes
the recording, counts pending/incomplete work as dropped, finalizes all opened
MP4s and exposes the error through recording status; capture can continue.

A four-video write is not a filesystem transaction. If a disk/encoder error occurs
mid-group, the final part can contain a partial camera set; the recording is
marked failed, complete-group counts exclude that group and the manifest records
individual submitted frame counts. Forced process termination/power loss can
prevent MP4 finalization. The manifest is refreshed on orderly stop/failure.

Snapshots create unique `snapshot_{GUID}` subdirectories containing `cam0.png`
through `cam3.png` and `metadata.json`. Metadata retains source IDs, capture/mapped
timestamps, sync validity, orientation, exposure and explicit simulated
provenance. Files contain the board-transmitted orientation without host rotation.
An unsuccessful snapshot is marked `INCOMPLETE.txt` and its exception is surfaced.
No calibration or camera-info export is produced.

`test_recording.cpp` creates real recordings, decodes H.264 through an MF Source
Reader, decodes PNGs through WIC and checks all nine board resolution profiles,
irregular capture-time PTS, UTC jumps, session/geometry/timestamp splits, pixel
values, metadata, IMU-only recordings, queue drops and worker failure finalization.
The missing-encoder startup path is exercised only on Windows installations that
actually lack that component; the test does not modify system codec registration.

Microsoft references: [Sink Writer video tutorial](https://learn.microsoft.com/en-us/windows/win32/medfound/tutorial--using-the-sink-writer-to-encode-video),
[H.264 encoder input formats](https://learn.microsoft.com/en-us/windows/win32/medfound/h-264-video-encoder),
[MP4 finalization](https://learn.microsoft.com/en-us/windows/win32/api/mfreadwrite/nf-mfreadwrite-imfsinkwriter-finalize),
[WIC pixel writing](https://learn.microsoft.com/en-us/windows/win32/api/wincodec/nf-wincodec-iwicbitmapframeencode-writepixels).
