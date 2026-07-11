'''
Estimate the speed of vehicles on a highway using Lucas-Kanade optical flow.

The pipeline reads a video (or webcam), detects Shi-Tomasi corner features,
tracks them frame-to-frame with sparse Lucas-Kanade optical flow, and converts
the mean pixel displacement into an *uncalibrated* km/h estimate.

NOTE ON CALIBRATION: METER_PER_PIXEL below is a fixed placeholder. Without a
scene-specific calibration (or a known reference length) the km/h numbers are
relative, not metric ground truth. See the README "Limitations" section.
'''
import numpy as np
import argparse
import cv2 as cv
from pathlib import Path
import csv
import os
import time


'''
Neccesary file paths
'''
curr_dir = os.getcwd()
dir_path = Path(curr_dir)
default_video = dir_path/'data/cars_on_highway.mp4'
default_op_video = dir_path/'output/output_OF_LK_video.mp4'

lk_params = dict(winSize=(50, 50),
                 maxLevel=2,
                 criteria=(cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_COUNT, 10, 0.03))

feature_params = dict( maxCorners = 100,
                       qualityLevel = 0.3,
                       minDistance = 7,
                       blockSize = 5 )


# Placeholder scene calibration (metres represented by one pixel of motion).
# This is NOT calibrated to any real scene; speeds are relative, not metric.
METER_PER_PIXEL = 0.1

def time_decorator(func):
    def time_wrapper(*args, **kwargs):
        start_time = time.perf_counter()
        print('Execution started!')
        result = func(*args, **kwargs)
        end_time = time.perf_counter()
        print(f'Execution completed in {end_time-start_time:.3f} seconds.')
        return result
    return time_wrapper

def arg_parser() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Estimate vehicle speed with Lucas-Kanade optical flow')
    parser.add_argument('--input_file',
                        type=str,
                        default=str(default_video),
                        help='Input video file path')

    parser.add_argument('--webcam',
                        action='store_true',
                        help='Read from webcam (device 0) instead of --input_file')

    parser.add_argument('--output_file_name',
                        type=str,
                        default=str(default_op_video),
                        help='Path for the annotated output video (set empty to disable writing)')

    parser.add_argument('--metrics_csv',
                        type=str,
                        default='',
                        help='Optional path to write per-frame metrics as CSV')

    parser.add_argument('--display',
                        action='store_true',
                        help='Show a live preview window (requires a display; off by default for headless runs)')

    parser.add_argument('--transform',
                        action='store_true',
                        help='Apply the perspective (bird\'s-eye) transform')

    parser.add_argument('--max_frames',
                        type=int,
                        default=0,
                        help='Stop after N frames (0 = process whole video)')

    return parser.parse_args()

def transform_frame(frame) -> np.ndarray:
    #Window for transformation
    tl = [40, 380]
    bl = [80, 450]
    tr = [400, 320]
    br = [478, 390]
    src_pts = np.array([tl, bl, tr, br], dtype=np.float32)
    dst_pts = np.array([[[0, 0], [0, 640], [480, 0], [480, 640]]], dtype=np.float32)
    perspective_mat = cv.getPerspectiveTransform(src_pts, dst_pts)
    trans_frame = cv.warpPerspective(frame, perspective_mat, (640, 480))

    return trans_frame

def calculate_speed(prev_pts, curr_pts, fps, meters_per_pixel):
    displacement = np.linalg.norm(curr_pts - prev_pts, axis=1)
    filtered_displacement = [pt for pt in displacement if pt > 2 and pt < 7]
    if len(filtered_displacement) == 0:
        filtered_displacement = 0
    speed = np.mean(filtered_displacement) * fps * meters_per_pixel * 3.6
    return speed

def get_fps(vid):
    ip_fps = vid.get(cv.CAP_PROP_FPS)
    if ip_fps == 0:
        ip_fps = 30
    return ip_fps

def calculate_optical_flow(vid, fps, args):
    '''Run the L-K tracking loop, optionally writing an annotated video and
    returning a list of per-frame metric dicts.'''
    metrics = []

    status, old_org_frame = vid.read()
    if not status:
        print('Could not read the first frame. Exiting.')
        return metrics

    old_frame = transform_frame(old_org_frame) if args.transform else old_org_frame
    old_gray = cv.cvtColor(old_frame, cv.COLOR_BGR2GRAY)

    # Set up the output writer against the size of the frames we actually save.
    writer = None
    want_write = bool(args.output_file_name)
    if want_write:
        h, w = old_org_frame.shape[:2]
        out_path = Path(args.output_file_name)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        fourcc = cv.VideoWriter_fourcc(*'mp4v')
        writer = cv.VideoWriter(str(out_path), fourcc, fps, (w, h))

    frame_idx = 0
    while vid.isOpened():
        status, org_frame = vid.read()
        if not status:
            print('Video read complete. Exiting loop.')
            break

        frame = transform_frame(org_frame) if args.transform else org_frame
        gray_frame = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        mask = np.zeros_like(org_frame)

        t0 = time.perf_counter()
        prev_pts = cv.goodFeaturesToTrack(old_gray, mask=None, **feature_params)
        n_detected = 0 if prev_pts is None else len(prev_pts)

        if prev_pts is None:
            # No features to track this frame; carry the gray frame forward.
            old_gray = gray_frame.copy()
            continue

        curr_pts, st, err = cv.calcOpticalFlowPyrLK(old_gray, gray_frame, prev_pts, None, **lk_params)
        proc_ms = (time.perf_counter() - t0) * 1000.0

        good_new = curr_pts[st == 1]
        good_old = prev_pts[st == 1]
        n_tracked = len(good_new)

        average_speed = calculate_speed(good_old, good_new, fps, METER_PER_PIXEL)
        speed_text = f"Average speed: {average_speed:.2f} km/hr"
        cv.putText(org_frame, speed_text, (15, 30), cv.FONT_HERSHEY_SIMPLEX, 1, (255, 0, 0), 2, cv.LINE_AA)

        for new, old in zip(good_new, good_old):
            a, b = new.ravel().astype(int)
            c, d = old.ravel().astype(int)
            mask = cv.line(mask, (a, b), (c, d), (0, 255, 0), 2)
            org_frame = cv.circle(org_frame, (a, b), 4, (0, 0, 255), -1)

        # Composite the motion-vector overlay onto the frame we save/show.
        op_frame = cv.add(org_frame, mask)

        metrics.append({
            'frame': frame_idx,
            'features_detected': n_detected,
            'features_tracked': n_tracked,
            'proc_ms': round(proc_ms, 3),
            'speed_kmh': round(float(average_speed), 3),
        })

        if writer is not None:
            writer.write(op_frame)

        if args.display:
            cv.imshow('Output_video', op_frame)
            if cv.waitKey(1) & 0xFF == ord('q'):
                break

        old_gray = gray_frame.copy()
        frame_idx += 1
        if args.max_frames and frame_idx >= args.max_frames:
            print(f'Reached --max_frames={args.max_frames}. Stopping.')
            break

    if writer is not None:
        writer.release()
        print(f'Annotated video written to: {args.output_file_name}')

    return metrics

def write_metrics_csv(metrics, csv_path):
    if not metrics:
        return
    with open(csv_path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(metrics[0].keys()))
        w.writeheader()
        w.writerows(metrics)
    print(f'Per-frame metrics written to: {csv_path}')

@time_decorator
def main() -> None:
    args = arg_parser()

    if args.webcam:
        vid = cv.VideoCapture(0)
        if not vid.isOpened():
            print("Couldn't open webcam. Stopping execution.")
            return
    else:
        vid = cv.VideoCapture(str(args.input_file))
        if not vid.isOpened():
            print("Couldn't open the provided video file. Make sure it is an OpenCV-readable video.")
            return

    fps = get_fps(vid)
    print(f'Meter per pixel is set to: {METER_PER_PIXEL} (placeholder - not scene-calibrated).')
    if args.transform:
        print('Warning! Perspective transformation applied.')

    metrics = calculate_optical_flow(vid, fps, args)
    vid.release()
    cv.destroyAllWindows()

    if args.metrics_csv:
        write_metrics_csv(metrics, args.metrics_csv)

    # Console summary
    if metrics:
        tracked = [m['features_tracked'] for m in metrics]
        proc = [m['proc_ms'] for m in metrics]
        speeds = [m['speed_kmh'] for m in metrics]
        print('--- Summary ---')
        print(f'Frames processed : {len(metrics)}')
        print(f'Input FPS        : {fps:.2f}')
        print(f'Tracked features : mean {np.mean(tracked):.1f}, std {np.std(tracked):.1f}')
        print(f'Proc time / frame: mean {np.mean(proc):.2f} ms  -> {1000.0/np.mean(proc):.1f} FPS (compute only)')
        print(f'Speed est (km/h) : min {np.min(speeds):.1f}, median {np.median(speeds):.1f}, max {np.max(speeds):.1f} (uncalibrated)')

if __name__ == "__main__":
    main()
