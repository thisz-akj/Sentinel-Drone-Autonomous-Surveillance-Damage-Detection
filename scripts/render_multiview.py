"""Export continuous synchronized mission takes with all five views visible."""
import argparse
from bisect import bisect_right
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np

PANELS = {
    "follow": (0, 0, 1280, 720, "FOLLOWING CAMERA"),
    "forward": (0, 720, 640, 360, "FORWARD CAMERA / RUST SEGMENTATION"),
    "down": (640, 720, 640, 360, "DOWNWARD CAMERA / APRILTAG"),
    "map": (1280, 0, 640, 540, "LIVE ROUTE / RECORDED POSES"),
    "lidar": (1280, 540, 640, 540, "LIDAR / SAFETY BUFFER"),
}


def export_take(capture, output, start, end, title):
    feeds = {}
    for name in PANELS:
        paths = sorted((capture / name).glob("*.jpg"))
        if not paths:
            raise ValueError(f"No frames for {name}")
        feeds[name] = {
            "paths": paths, "stamps": [int(p.stem) for p in paths],
            "index": -1, "image": None,
        }
    output.parent.mkdir(parents=True, exist_ok=True)
    command = [
        "ffmpeg", "-v", "error", "-y", "-f", "rawvideo",
        "-pixel_format", "bgr24", "-video_size", "1920x1080",
        "-framerate", "30", "-i", "-", "-an", "-c:v", "libx264",
        "-preset", "fast", "-crf", "19", "-pix_fmt", "yuv420p",
        "-movflags", "+faststart", str(output),
    ]
    encoder = subprocess.Popen(command, stdin=subprocess.PIPE)
    count = int(np.ceil((end-start)*30/1e9))
    try:
        for frame in range(count):
            stamp = start + round(frame*1e9/30)
            canvas = np.full((1080, 1920, 3), (17, 24, 25), np.uint8)
            for name, (x, y, width, height, label) in PANELS.items():
                feed = feeds[name]
                index = max(0, bisect_right(feed["stamps"], stamp)-1)
                if index != feed["index"]:
                    image = cv2.imread(str(feed["paths"][index]))
                    if image is None:
                        raise OSError(feed["paths"][index])
                    ratio = min(width/image.shape[1], height/image.shape[0])
                    feed["image"] = cv2.resize(
                        image, (round(image.shape[1]*ratio), round(image.shape[0]*ratio)),
                        interpolation=cv2.INTER_AREA)
                    feed["index"] = index
                image = feed["image"]
                h, w = image.shape[:2]
                px, py = x+(width-w)//2, y+(height-h)//2
                canvas[py:py+h, px:px+w] = image
                cv2.rectangle(canvas, (x, y+height-32), (x+width, y+height), (15, 24, 27), -1)
                cv2.putText(canvas, label, (x+12,y+height-10),
                            cv2.FONT_HERSHEY_SIMPLEX, .55, (226,244,237), 1, cv2.LINE_AA)
                age = (stamp-feed["stamps"][index])/1e9
                if age > .3:
                    cv2.putText(canvas, f"FEED AGE {age:.1f}s", (x+12,y+34),
                                cv2.FONT_HERSHEY_SIMPLEX, .6, (65,160,255), 2)
            cv2.rectangle(canvas, (0, 0), (1280, 38), (15,24,27), -1)
            cv2.putText(canvas, f"{title} | SIMULATION | {frame/30:.1f}s",
                        (15,26), cv2.FONT_HERSHEY_SIMPLEX, .65, (226,244,237), 1, cv2.LINE_AA)
            encoder.stdin.write(canvas.tobytes())
            if frame % 900 == 0:
                print(f"{output.name}: {frame}/{count}", flush=True)
        encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError("Video encoder failed")
    except BaseException:
        encoder.kill()
        encoder.wait()
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("flight", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    events = [json.loads(l) for l in (args.flight/"flight.log").read_text().splitlines()
              if l.startswith("{")]
    scene = json.loads((args.flight/"inspection_scene.json").read_text())
    start = next(e["sim_ns"] for e in events if e.get("event") == "takeoff")
    last_asset = scene["panels"][-1]["asset"]
    split = next(e["sim_ns"] for e in events
                 if e.get("event") == "orbit_complete" and e.get("asset") == last_asset)
    end = next(e["sim_ns"] for e in events if e.get("event") == "landed_and_disarmed")
    export_take(args.capture, args.output/"take-1-launch-and-three-tanks.mp4",
                start-2_000_000_000, split, "TAKE 1 / TAKEOFF AND THREE-TANK INSPECTION")
    export_take(args.capture, args.output/"take-2-return-align-land.mp4",
                split, end+2_000_000_000, "TAKE 2 / RETURN, ALIGNMENT AND LANDING")
    report = {}
    for name in PANELS:
        stamps = np.array([int(p.stem) for p in sorted((args.capture/name).glob("*.jpg"))])
        stamps = stamps[(stamps >= start) & (stamps <= end)]
        gaps = np.diff(stamps)/1e9
        report[name] = {
            "frames": len(stamps),
            "median_simulation_fps": float(1/np.median(gaps)),
            "maximum_gap_seconds": float(gaps.max()),
            "gaps_over_200ms": int((gaps > .2).sum()),
        }
    (args.output/"capture-quality.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
