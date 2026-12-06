"""Local JSON messages between the inspection controller and camera worker."""

import json
import socket

import numpy as np


STATE = ("127.0.0.1", 14662)
RESULT = ("127.0.0.1", 14661)
SCAN = ("127.0.0.1", 14663)
PREVIEW = "/warehouse_inspection/camera/rust_overlay"
NED_TO_ENU = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
BODY_ABOVE_PAD_M = 0.3405


def udp_listener(endpoint):
    link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    link.bind(endpoint)
    link.setblocking(False)
    return link


def read_messages(link):
    for _ in range(128):
        try:
            payload = link.recv(8192)
        except BlockingIOError:
            break
        try:
            yield json.loads(payload)
        except ValueError:
            continue


def send_message(link, endpoint, payload):
    link.sendto(json.dumps(payload, separators=(",", ":")).encode(), endpoint)
