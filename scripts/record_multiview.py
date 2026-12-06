"""Record synchronized simulator image feeds without desktop capture."""
import argparse
import json
from pathlib import Path
import signal
import threading
import time

import cv2
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node
from record_dock import rgb_image, timestamp_ns

TOPICS = {
    "follow": "/warehouse_inspection/follow/image",
    "forward": "/warehouse_inspection/camera/rust_overlay",
    "down": "/inspection_dock/camera/pose_overlay",
    "lidar": "/warehouse_inspection/lidar/overlay",
    "map": "/warehouse_inspection/route/map",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    node = Node()
    stopping = threading.Event()
    failures = []
    counts = dict.fromkeys(TOPICS, 0)
    callbacks = []

    def stop(*_):
        stopping.set()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    for name, topic in TOPICS.items():
        directory = args.output / name
        directory.mkdir()
        previous = [None]

        def capture(message, name=name, directory=directory, previous=previous):
            stamp = timestamp_ns(message.header)
            if stopping.is_set() or stamp == previous[0]:
                return
            try:
                image = cv2.cvtColor(rgb_image(message), cv2.COLOR_RGB2BGR)
                target = directory / f"{stamp:019d}.jpg"
                if not cv2.imwrite(str(target), image, [cv2.IMWRITE_JPEG_QUALITY, 92]):
                    raise OSError(target)
                previous[0] = stamp
                counts[name] += 1
            except Exception as error:
                failures.append(str(error))
                stopping.set()

        callbacks.append(capture)
        node.subscribe(Image, topic, capture)

    while not stopping.wait(.2):
        pass
    for topic in TOPICS.values():
        node.unsubscribe(topic)
    time.sleep(.5)
    (args.output / "capture-summary.json").write_text(json.dumps(
        {"frames": counts, "errors": failures}, indent=2))
    if failures or not all(counts.values()):
        raise SystemExit("Incomplete multiview recording")
    # Gazebo Transport may abort during interpreter teardown after files close.
    import os
    os._exit(0)


if __name__ == "__main__":
    main()
