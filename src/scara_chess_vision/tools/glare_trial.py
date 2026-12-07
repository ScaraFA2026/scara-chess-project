#!/usr/bin/env python3
"""Camera-only paired D435 exposure trial on a known board; no ROS or motion."""
import argparse
from contextlib import nullcontext
from datetime import datetime
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

from camera_preview import find_rgb_device, verify_rgb_stream
from glare_replay import MODEL, expand, scores, square_images
from rgb_profile import RGBControls
from vision_processing import PieceClassifier, crop_batch, fen_placement, lock_marker_plane, local_log_contrast, highlight_log_contrast
from chessboard_detection import square_name

START = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR"


def frame(camera):
    ok, im = camera.read()
    verify_rgb_stream(camera, im if ok else None)
    return im


def settle(camera):
    start = time.monotonic()
    for _ in range(32):
        frame(camera)
    return 32 / (time.monotonic()-start)


def trial(args):
    truth=expand(args.expected)
    device=args.device or find_rgb_device()
    model=PieceClassifier(MODEL)
    controls=RGBControls(device)
    out=args.output / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    out.mkdir(parents=True)
    camera=cv2.VideoCapture(device,cv2.CAP_V4L2)
    try:
        if not camera.isOpened():
            raise RuntimeError("Cannot open RGB camera "+device)
        for prop,val in ((cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*"YUYV")),
                         (cv2.CAP_PROP_FRAME_WIDTH,640),(cv2.CAP_PROP_FRAME_HEIGHT,480),
                         (cv2.CAP_PROP_FPS,30),(cv2.CAP_PROP_BUFFERSIZE,1)):
            camera.set(prop,val)
        input("Clear the board and press Enter to lock the grid. ")
        settle(camera)
        empty=frame(camera)
        plane=lock_marker_plane(empty,Path(__file__).with_name("realsense_color_calibration.json"),31.75,63.)
        if not cv2.imwrite(str(out/"empty.png"),empty):
            raise OSError("Cannot save empty-board frame")
        input(f"Place this position, keep the board still, then press Enter: {args.expected} ")
        settle(camera)
        initial=controls.snapshot()
        profiles=[("as_found",None)]+[(f"locked_{ms:g}ms",controls.profile(ms,initial)) for ms in args.ms]
        (out/"setup.json").write_text(json.dumps(dict(device=device,controls=initial,limits=controls.limits,
            expected=args.expected,top_left=args.top_left,marker_to_image=plane.tolist(),checkpoint=model.checkpoint_sha256),indent=2))
        masks=[truth[(8-int(s[1]))*8+"abcdefgh".index(s[0])]!="." for s in
               [square_name(i//8,i%8,args.top_left) for i in range(64)]]
        for name,profile in profiles:
            with (controls.locked(profile) if profile is not None else nullcontext()):
                fps=settle(camera)
                actual=controls.snapshot()
                if profile is not None:
                    (out/(name+".json")).write_text(json.dumps(profile,indent=2))
                for i in range(args.repeats):
                    # Drain frames queued while the previous inference ran.
                    for _ in range(3):
                        im=frame(camera)
                    batch=crop_batch(im,plane)
                    cells=square_images(im,plane)[masks,24:72,24:72]
                    white=(cells.min(axis=3)>=250).mean(axis=(1,2)) if len(cells) else np.array([0.])
                    if not cv2.imwrite(str(out/f"{name}-{i+1}.png"),im):
                        raise OSError("Cannot save trial frame")
                    for method, tensor in (("current",batch),("local_log_contrast",local_log_contrast(batch)),
                                           ("highlight_log_contrast",highlight_log_contrast(batch))):
                        pred=fen_placement(model.classify(tensor),args.top_left)
                        p=expand(pred)
                        row=dict(profile=name, repeat=i+1, method=method, controls=actual,
                                 measured_fps=round(fps,2), placement=pred,
                                 errors={f"{'abcdefgh'[j%8]}{8-j//8}":f"{truth[j]}>{p[j]}" for j in range(64) if p[j]!=truth[j]},
                                 worst_occupied_center_near_white_pct=round(float(white.max())*100,2),**scores(p,truth))
                        with (out/"scores.jsonl").open("a") as f:
                            f.write(json.dumps(row)+"\n")
                        print(name,method,i+1,row["correct"],"/ 64; errors",row["errors"],"near-white %",row["worst_occupied_center_near_white_pct"])
        print("Saved camera profiles, original PNGs and scores in",out)
    finally:
        camera.release()


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device")
    ap.add_argument("--ms",type=float,nargs="+",default=[8,4,2])
    ap.add_argument("--repeats",type=int,default=5)
    ap.add_argument("--top-left",choices=["h1","h8","a1","a8"],default="h1")
    ap.add_argument("--expected",default=START)
    ap.add_argument("--output",type=Path,default=Path.home()/"scara-glare-trials")
    args=ap.parse_args()
    if args.repeats<1 or any(not np.isfinite(t) or t<=0 for t in args.ms):
        ap.error("Exposure and repeats must be positive")
    trial(args)
