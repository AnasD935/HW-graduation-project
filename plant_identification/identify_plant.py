import os
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import requests


API_URL = "https://my-api.plantnet.org/v2/identify/all"
CAMERA_INDEX = 0
SCAN_INTERVAL = 5


def identify_plant(frame, api_key):
    encoded, image = cv2.imencode(
        ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 90]
    )
    if not encoded:
        raise ValueError("Could not prepare camera image.")

    response = requests.post(
        API_URL,
        params={"api-key": api_key, "nb-results": 1},
        files={"images": ("camera.jpg", image.tobytes(), "image/jpeg")},
        data={"organs": "auto"},
        timeout=(10, 30),
    )

    if response.status_code == 404:
        return "No plant identified"

    if response.status_code in (401, 403):
        raise ValueError("API key rejected. Check your account.")

    if response.status_code == 429:
        raise ValueError("Request limit reached.")

    if not response.ok:
        raise ValueError(f"Service error: HTTP {response.status_code}")

    results = response.json().get("results", [])
    if not results:
        return "No plant identified"

    return results[0]["species"]["scientificNameWithoutAuthor"]


def main():
    api_key = os.getenv("PLANTNET_API_KEY", "").strip()
    if not api_key:
        print("Save PLANTNET_API_KEY on Windows, then restart VS Code.")
        return

    camera = cv2.VideoCapture(CAMERA_INDEX)
    if not camera.isOpened():
        camera.release()
        print("Could not open camera. Try CAMERA_INDEX = 1.")
        return

    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 960)

    executor = ThreadPoolExecutor(max_workers=1)
    pending = None
    next_scan = time.monotonic() + 2
    label = "Starting camera..."
    status = "Waiting"
    stopped_on_error = False

    try:
        while True:
            success, frame = camera.read()
            if not success:
                print("Could not read camera image.")
                break

            if pending is not None and pending.done():
                try:
                    label = pending.result()
                    status = "Ready"
                    print(label)
                except requests.RequestException:
                    label = "Connection error"
                    status = "Retrying shortly"
                    print("Connection error. Check your internet.")
                except (ValueError, KeyError, TypeError):
                    label = "Identification failed"
                    status = "See terminal"
                    stopped_on_error = True
                    print(
                        "Identification failed. Check API key, request "
                        "quota, or service response. Restart after fixing."
                    )

                pending = None
                next_scan = time.monotonic() + SCAN_INTERVAL

            if (
                pending is None
                and not stopped_on_error
                and time.monotonic() >= next_scan
            ):
                pending = executor.submit(
                    identify_plant, frame.copy(), api_key
                )
                label = "Identifying..."
                status = "Sending camera image"

            preview = frame.copy()
            cv2.rectangle(
                preview, (0, 0), (preview.shape[1], 115), (25, 25, 25), -1
            )
            cv2.putText(
                preview, label, (15, 35),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2
            )
            cv2.putText(
                preview, status, (15, 70),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1
            )
            cv2.putText(
                preview, "Q: Quit", (15, 100),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1
            )

            cv2.imshow("ViraBot - Plant Identification", preview)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break

            if cv2.getWindowProperty(
                "ViraBot - Plant Identification", cv2.WND_PROP_VISIBLE
            ) < 1:
                break

    finally:
        camera.release()
        cv2.destroyAllWindows()
        executor.shutdown(wait=True, cancel_futures=True)


if __name__ == "__main__":
    main()
