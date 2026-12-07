"""Compare fixed V6 inputs on a review zip and/or the existing labeled split."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys
from zipfile import ZipFile

import cv2
import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "scripts"))
from vision_processing import PieceClassifier, rectify_board, fen_placement

MODEL = PACKAGE / "models/v6-team-rotation/model.json"
METHODS = ("current", "mild_clahe", "gamma_1.6", "darkest_channel", "local_log_contrast")
CLAHE = cv2.createCLAHE(clipLimit=1.5, tileGridSize=(3,3))


def inputs(images, method):
    gray = np.stack([cv2.cvtColor(im.astype(np.float32)/255, cv2.COLOR_BGR2GRAY) for im in images])
    if method == "mild_clahe":
        enhanced = np.stack([CLAHE.apply(np.rint(g*255).astype("uint8")) for g in gray])
        gray = .65*gray + .35*enhanced.astype(np.float32)/255
    elif method == "gamma_1.6":
        gray = gray**1.6
    elif method == "local_log_contrast":
        # A bounded single-scale Retinex-style candidate. Preserve most of the
        # trained luminance signal, including dark versus light team markings.
        surround = np.stack([cv2.GaussianBlur(g, (0,0), 10) for g in gray])
        residual = np.log(gray+.04) - np.log(surround+.04)
        gray = .7*gray + .3*np.clip(.5+.4*residual,0,1)
    elif method == "darkest_channel":
        gray = images.min(axis=3).astype(np.float32)/255
    return gray[:,None]


def square_images(frame, plane):
    warped = rectify_board(frame,plane)
    return warped.reshape(8,96,8,96,3).transpose(0,2,1,3,4).reshape(64,96,96,3)


def expand(fen):
    ranks = ["".join("."*int(c) if c.isdigit() else c for c in row) for row in fen.split("/")]
    if len(ranks)!=8 or any(len(row)!=8 or set(row)-set(".pnbrqkPNBRQK") for row in ranks):
        raise ValueError("Expected a FEN placement of eight ranks")
    return "".join(ranks)


def scores(pred, truth):
    return dict(correct=sum(a==b for a,b in zip(pred,truth)), squares=len(truth),
        occupied_correct=sum(a==b and b!="." for a,b in zip(pred,truth)), occupied=sum(b!="." for b in truth),
        wrong_team=sum(a!="." and b!="." and a.isupper()!=b.isupper() for a,b in zip(pred,truth)),
        false_empty=sum(a=="." and b!="." for a,b in zip(pred,truth)),
        false_occupied=sum(a!="." and b=="." for a,b in zip(pred,truth)))


def replay(model, path):
    with ZipFile(path) as archive:
        meta=json.loads(archive.read("metadata.json"))
        image=cv2.imdecode(np.frombuffer(archive.read("frame.png"),np.uint8),cv2.IMREAD_COLOR)
    cells=square_images(image,np.array(meta["marker_to_image"]))
    expected=meta.get("expected_placement")
    for method in METHODS:
        placement=fen_placement(model.classify(inputs(cells,method)),meta["top_left"])
        result=dict(review=path.name, method=method, reference=meta.get("label_status"),
                    placement=placement, matches_saved_prediction=placement==meta["predicted_placement"])
        if expected:
            p,t=expand(placement),expand(expected)
            result.update(scores(p,t),differences={f"{'abcdefgh'[i%8]}{8-i//8}":f"{t[i]}>{p[i]}" for i in range(64) if p[i]!=t[i]})
        print(json.dumps(result),flush=True)


def benchmark(model, root):
    with (root/"manifest.csv").open() as file:
        rows=[r for r in csv.DictReader(file) if r["split"]=="test"]
    linear=np.arange(256,dtype=np.float32)/255
    linear=np.where(linear<=.04045,linear/12.92,((linear+.055)/1.055)**2.4)
    y,x=np.mgrid[:96,:96]
    stats={}
    classes=dict(pawn="p",knight="n",bishop="b",rook="r",queen="q",king="k",none=".")
    for i in range(0,len(rows),64):
        block=rows[i:i+64]
        truth=[classes[r["piece"]].upper() if r["team"]=="white" else classes[r["piece"]] for r in block]
        originals=[]; reflections=[]
        for r in block:
            im=cv2.imread(str(root/r["image_path"]))
            originals.append(im)
            rng=np.random.default_rng(int.from_bytes(hashlib.sha256(r["image_path"].encode()).digest()[:8],"little"))
            cx,cy=rng.uniform(30,66,2)
            a=rng.uniform(0,np.pi); dx=x-cx; dy=y-cy
            dist=((dx*np.cos(a)+dy*np.sin(a))/rng.uniform(11,24))**2+((dy*np.cos(a)-dx*np.sin(a))/rng.uniform(5,15))**2
            # Achromatic specular spot with a near-flat core and a sharp shoulder.
            reflections.append(linear[im]+(rng.uniform(1.1,2.1)*np.exp(-dist**3))[...,None])
        rad=np.stack(reflections)
        for scene,factor in (("original",0),("synthetic_spot",1),("synthetic_spot_minus_1EV",.5), ("reduced_reflection_only",1)):
            z=np.clip(rad*factor,0,1)
            if scene == "reduced_reflection_only":
                base = linear[np.stack(originals)]
                z = np.clip(base + .15*(rad-base),0,1)
            images=np.stack(originals) if not factor else np.rint(255*np.where(z<=.0031308,z*12.92,1.055*z**(1/2.4)-.055)).astype(np.uint8)
            if len(images)<64:
                images=np.concatenate((images,np.repeat(images[-1:],64-len(images),0)))
            for method in (("current",) if scene=="reduced_reflection_only" else METHODS):
                pred=model.classify(inputs(images,method))[:len(truth)]
                current=scores(pred,truth)
                key=(scene,method)
                if key not in stats:
                    stats[key]=current
                else:
                    for metric,val in current.items():
                        stats[key][metric]+=val
    for (scene,method),v in stats.items():
        print(json.dumps(dict(scene=scene,method=method,**v)),flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reviews",nargs="*",type=Path)
    parser.add_argument("--dataset",type=Path)
    args=parser.parse_args()
    if not args.reviews and not args.dataset:
        parser.error("supply review zip(s) or --dataset")
    model=PieceClassifier(MODEL)
    for review in args.reviews:
        replay(model,review)
    if args.dataset:
        benchmark(model,args.dataset)
