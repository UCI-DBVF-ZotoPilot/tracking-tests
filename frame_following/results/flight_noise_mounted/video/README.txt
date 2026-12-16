Simulated hard-mounted descent in light wind (descent_mounted_light_s1), tracked by payload_vision

What it is: a physically based digital-twin render of an Arducam B0332 (OV9281 mono, 1280x800) camera at 100 FPS. The camera is hard-mounted on the drone (no gimbal) and descends from 10.05 m to 1.95 m over 6 s (601 frames) in light wind (profile mounted_realistic, seed 1). It rolls up to 11.2 deg and pitches up to 8.1 deg. The target is a ring-coded payload (ID 7) on grass. Every frame is a full render (pbrt-v4 K16 GPU build, 128 spp). The payload stays in view on every frame, and the outer ring is never cut.

Files:
- mounted_descent_raw_realtime.mp4 (100 fps, 6.01 s): the camera frames only (3_mjpeg.png), in real time. H.264 CRF 18.
- mounted_descent_annotated_labelled.mp4 (30 fps, 20.0 s, slowed down): ring labelling ON and tilt-aware, so the tracker gets the camera's gravity direction each frame (gravity_cam from pose.json camera_to_m). H.264 CRF 20. Same layout as flight_noise/video/noisy_descent_annotated_labelled.mp4:
  - Green ring: the true payload centre.
  - Orange X: the labelled centre (Detection.centre_labelled). The error is measured from it.
  - Faint light-blue +: the plain, unlabelled Detection.centre, for comparison.
  - Bottom strip: time, height, camera roll and pitch, centre error (px), the ID read, the tracker mode (tracking / full-frame search / no lock), and the frame number.
  - Timeline bar: green where the tracker has lock (all 601 frames here). The white marker is the current frame.
  - Top right of the timeline row: which centre is in use. "labelled (pair)" or "labelled (inner)" is a real label; "FALLBACK" would mean no rings could be labelled (it never happens here).
- video_summary.json: the numbers below, as written by the video script.

Headline numbers:
- Found on 601 of 601 frames: no lock loss, no false locks. ID 7 was read on all 601 frames, with 0 wrong.
- Labelling ON with attitude (this video): 0.042 / 0.223 / 0.375 px (median / 95th percentile / max). Labelling method: pair on 436 frames, inner on 165, fallback on 0.
  - All 44 frames above 0.2 px are high up, between frames 1 and 184 (10.0-7.2 m), where inner-ring labels are used (frames 0-184) at up to 11 deg roll. The max is 0.375 px at frame 61 (9.0 m). Below 4 m the max is 0.085 px.
- For comparison (not in a video): labelling OFF gives 0.111 / 0.434 / 0.581 px. Labelling ON without attitude gives 0.361 / 0.715 / 0.895 px: under tilt, labelling needs the gravity direction.

Sources:
- Script: results/flight_noise_mounted/scripts/make_videos.py (tracking_tests), payload_vision 2f4567a. It re-tracks on the CPU exactly as accuracy_pass_2/scripts/evaluate.py --labelled --attitude does. It asserts the same found frames as data/eval_mounted_lab_att.json; the per-frame errors match within 0.00005 px.
- Truth: truth.py via accuracy_pass_2/scripts/common.py, using camera_to_m. Every pose file has optics_image_scale = 1.
- Report: results/flight_noise_mounted/render_result.md.
