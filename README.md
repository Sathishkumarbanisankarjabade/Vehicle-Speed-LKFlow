# Vehicle Speed Estimation with Lucas–Kanade Optical Flow

Estimate the **relative motion / speed of vehicles** on a highway from a single
monocular video, using classic **Shi–Tomasi feature detection + sparse
Lucas–Kanade optical flow** — no deep learning, no GPU required.

![Demo](docs/vehicle-speed-demo.gif)

> The overlay shows tracked corner features (red points), their frame-to-frame
> motion vectors (green), and the mean scene speed in km/h (top-left).

---

## Problem statement

Traffic cameras produce plain video with no per-vehicle speed labels. A
lightweight, classical computer-vision pipeline can estimate the **apparent
motion** of vehicles directly from pixel displacement, without training data or
a detector — useful as a low-cost baseline or teaching example for optical flow.

## Objectives

- Track feature points across consecutive frames with Lucas–Kanade optical flow.
- Convert mean pixel displacement into an (uncalibrated) km/h figure.
- Run headless, write an annotated output video, and log honest per-frame metrics.

## Key features

- Shi–Tomasi corner detection (`cv.goodFeaturesToTrack`, up to 100 corners).
- Sparse **Lucas–Kanade** optical flow (`cv.calcOpticalFlowPyrLK`, 50×50 window, 2 pyramid levels).
- Mean-displacement → km/h estimate with an outlier band filter (2–7 px).
- Optional **bird's-eye perspective transform**.
- Video-file **or** webcam input.
- Headless annotated-video writer + **per-frame metrics CSV**.

## Technical architecture / pipeline

```
video frame ─► grayscale ─► Shi-Tomasi corners (prev frame)
                                  │
                                  ▼
                    Lucas-Kanade sparse optical flow  ─► matched (old, new) points
                                  │
                                  ▼
              filter displacements to 2–7 px band ─► mean px displacement
                                  │
                                  ▼
        speed_kmh = mean_disp × fps × METER_PER_PIXEL × 3.6  (uncalibrated)
                                  │
                                  ▼
              overlay tracks + speed text ─► annotated video / metrics CSV
```

## Tech stack

Python 3.10 · OpenCV (`opencv-python`) · NumPy · FFmpeg (evidence only)

## Repository structure

```text
Vehicle-Speed-LKFlow/
├── main.py                 # Full pipeline (CLI)
├── data/                   # Sample highway videos
│   └── cars_on_highway.mp4
├── docs/                   # Demo GIF + screenshots
├── project_flowchart.png
├── requirements.txt
├── LICENSE
└── README.md
```

## Installation

```bash
git clone https://github.com/Sathishkumarbanisankarjabade/Vehicle-Speed-LKFlow.git
cd Vehicle-Speed-LKFlow

python3 -m venv venv
source venv/bin/activate         # Windows: venv\Scripts\activate
pip install -r requirements.txt
```

## Environment requirements

- Python 3.10+
- OpenCV 4.x or 5.x, NumPy
- A display is **only** needed for `--display`; the default run is fully headless.

## Step-by-step execution

Headless run on the bundled sample, writing an annotated video + metrics CSV:

```bash
python main.py \
  --input_file data/cars_on_highway.mp4 \
  --output_file_name output/annotated.mp4 \
  --metrics_csv output/metrics.csv
```

Live preview window (needs a display):

```bash
python main.py --input_file data/cars_on_highway.mp4 --display
```

Webcam, with the bird's-eye transform, first 300 frames only:

```bash
python main.py --webcam --transform --max_frames 300
```

Show all options:

```bash
python main.py -h
```

## Example inputs / outputs

| Raw input frame | Processed frame (features + speed) |
|---|---|
| ![raw](docs/raw-frame.png) | ![processed](docs/processed-frame.png) |

## Measured metrics

Measured on 2026-07-12, Intel Core i7-14650HX, **CPU-only OpenCV**, on the
bundled `data/cars_on_highway.mp4`.

| Metric | Value | Source |
|---|---|---|
| Input resolution | 1280 × 720 | ffprobe |
| Input FPS | 29.97 | ffprobe / program |
| Frames processed | 715 | program summary |
| Tracked features / frame | mean 70.9, std 22.5 | `metrics.csv` → `features_tracked` |
| Processing time / frame (core) | 8.28 ms | `metrics.csv` → `proc_ms` |
| Compute-only throughput | ~120 FPS | 1000 / mean proc_ms |
| Estimated speed (uncalibrated) | min 0.0 · median 34.7 · max 75.2 km/h | `metrics.csv` → `speed_kmh` |

`proc_ms` times only the feature-detection + optical-flow core, excluding
decode / draw / encode, so it is a compute-only figure, not real-time
end-to-end FPS.

## Methodology / algorithms

1. Convert each frame to grayscale.
2. Detect up to 100 Shi–Tomasi corners on the previous frame.
3. Track them into the current frame with pyramidal Lucas–Kanade optical flow.
4. Keep only successfully tracked points (`status == 1`).
5. Compute per-point displacement, keep the 2–7 px band (rejects near-static
   background and gross outliers), average it.
6. Scale to km/h with `fps` and a fixed `METER_PER_PIXEL`.

## Limitations & failure cases

- **No ground truth** exists for this video, so **no accuracy (MAE/RMSE) is or
  can be reported** — only measured pixel motion and *relative* km/h.
- **Uncalibrated:** `METER_PER_PIXEL = 0.1` is a placeholder, not a scene
  calibration. Absolute km/h values are **not** metric truth.
- **Single video / single viewpoint**; the perspective-transform points are
  hardcoded to one camera geometry.
- **Sparse-flow, small-motion assumption:** Lucas–Kanade assumes small,
  locally-constant motion; fast vehicles or large frame gaps break it.
- **Scene-level, not per-vehicle:** one averaged speed per frame, not a speed
  per tracked car.
- Features are recomputed every frame, so tracks are frame-to-frame, not
  long-lived trajectories.

## Potential improvements

- Calibrate `METER_PER_PIXEL` from a known real-world reference length.
- Add a vehicle detector (e.g. YOLO) to report **per-vehicle** speeds.
- Persist feature tracks across multiple frames for smoother trajectories.
- Evaluate against a labelled dataset to produce real accuracy numbers.

## Skills demonstrated

Classical computer vision (Shi–Tomasi, Lucas–Kanade optical flow), OpenCV,
NumPy, perspective transforms, CLI tooling, headless video I/O, honest
measurement and reporting.

## Author

**Sathish Kumar Bani Sankar Jabade** — M.Eng. Robotics, DIT Campus Cham
- GitHub: https://github.com/Sathishkumarbanisankarjabade
- LinkedIn: https://www.linkedin.com/in/sathishjabade
- Portfolio: https://sathish-portfolio-five.vercel.app/
- Email: jabadesbanisankar@gmail.com

## License

Released under the [MIT License](LICENSE).
