import os

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from PIL import Image, ImageDraw, ImageFont, features

import plant_id
import live_frame


CAMERA_URL = os.getenv("VIRABOT_CAMERA_URL", "")
PANEL_COLOR = (25, 25, 25)
NAME_ROW_HEIGHT = 48


def load_arabic_font():
    font_path = "DejaVuSans.ttf"
    if os.name == "nt":
        font_path = Path(os.environ.get("WINDIR", r"C:\Windows")) / "Fonts" / "arial.ttf"

    layout = ImageFont.Layout.RAQM if features.check_feature("raqm") else ImageFont.Layout.BASIC
    return ImageFont.truetype(str(font_path), 29, layout_engine=layout)


def draw_arabic_name(text, width, font):
    row = Image.new("RGB", (width, NAME_ROW_HEIGHT), PANEL_COLOR)
    direction = "rtl"
    if font.layout_engine == ImageFont.Layout.BASIC:
        # Shape and order the text for Pillow builds without libraqm.
        import arabic_reshaper
        from bidi.algorithm import get_display

        text = get_display(arabic_reshaper.reshape(text))
        direction = None

    ImageDraw.Draw(row).text(
        (width - 15, 8),
        text,
        font=font,
        anchor="rt",
        direction=direction,
        fill=(0, 255, 0),
    )
    return np.asarray(row)


def resolve(frame, force=False):
    db = plant_id.connect()
    try:
        tag = plant_id.marker(frame)
        if tag is None:
            return {"status":"need_one_marker"}
        saved = plant_id.lookup(db, tag)
        if saved["status"] == "pending" and not force:
            return saved
        return plant_id.visit(db,frame)
    finally:
        db.close()


def main():
    import dashboard
    dashboard.background()
    font = load_arabic_font()
    camera = cv2.VideoCapture(CAMERA_URL, cv2.CAP_FFMPEG)
    if not camera.isOpened():
        camera.release()
        print(f"Could not open camera stream at {CAMERA_URL}.")
        return

    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 960)

    executor = ThreadPoolExecutor(max_workers=1)
    pending = None
    label = "Starting camera..."
    status = "Waiting"
    arabic_name = None
    name_row = None
    last = shown = None
    stable = 0
    force = False

    try:
        while True:
            success, frame = camera.read()
            if not success:
                print("Could not read camera image.")
                break

            live_frame.publish(frame)
            tag = plant_id.marker(frame)
            if tag != last:
                last, stable, shown = tag, 0, None
                name_row = arabic_name = None
                label, status = "Show one ArUco marker", "Waiting"
                force = False
            stable += 1
            if pending is not None and pending.done():
                try:
                    result = pending.result()
                    if tag is not None and result.get("aruco_id") == tag:
                        shown = tag
                        if result["status"] == "known":
                            label = result["scientific_name"]
                            status = f"ID {tag} | {result['source']} | {label}"
                            arabic_name = result["local_name_ar"]
                            try:
                                name_row = draw_arabic_name(arabic_name, frame.shape[1], font)
                            except ImportError:
                                name_row = None
                        else:
                            label = f"ID {tag} pending"
                            status = result["reason"] + " | R: retry with current frame"
                        print(status)
                except Exception as exc:
                    shown = tag
                    label, status = "Identification failed", type(exc).__name__ + " | R: retry"
                pending = None
            if tag is not None and stable >= 3 and pending is None and shown != tag:
                pending = executor.submit(resolve,frame.copy(),force)
                force = False
                label, status = f"ID {tag}", "Checking local identity..."
                name_row = None

            preview = frame.copy()
            height, width = preview.shape[:2]
            cv2.rectangle(preview, (0, 0), (width, 115), PANEL_COLOR, -1)
            if name_row is not None and name_row.shape[1] != width:
                name_row = draw_arabic_name(arabic_name, width, font)
            if name_row is not None:
                row_height = min(height, NAME_ROW_HEIGHT)
                preview[:row_height] = name_row[:row_height]
            else:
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
            if key == ord("r") and pending is None and tag is not None:
                shown, force = None, True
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
