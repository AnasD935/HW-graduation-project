"""Measure one frontal ArUco marker. No actuator or network access."""
import cv2
import numpy as np


def observation(frame, expected, matrix=None, distortion=None):
    if frame is None or not frame.size:
        return None
    if matrix is not None and distortion is not None:
        frame = cv2.undistort(frame, matrix, distortion)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    ar = cv2.aruco
    dictionary = ar.getPredefinedDictionary(ar.DICT_4X4_50)
    if hasattr(ar, 'ArucoDetector'):
        corners, ids, _ = ar.ArucoDetector(dictionary).detectMarkers(gray)
    else:
        corners, ids, _ = ar.detectMarkers(gray, dictionary)
    if ids is None or len(ids) != 1 or int(ids[0, 0]) != expected:
        return None
    pts = corners[0].reshape(4, 2)
    edges = np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1)
    if edges.min() < 12 or edges.max()/edges.min() > 1.12:
        return None
    u, v = pts.mean(axis=0)
    return dict(id=expected, width=float(edges.mean()), u=float(u), v=float(v))


if __name__ == "__main__":
    import json
    ar = cv2.aruco
    dictionary = ar.getPredefinedDictionary(ar.DICT_4X4_50)
    draw = ar.generateImageMarker if hasattr(ar, "generateImageMarker") else ar.drawMarker
    samples = []
    for tag, size, u, v in [(1,51,375,600),(2,101,380,620),(3,137,402,876)]:
        image = np.full((960,640),255,dtype=np.uint8)
        x,y = u-size//2,v-size//2
        image[y:y+size,x:x+size] = draw(dictionary,tag,size)
        assert observation(image,tag+1) is None
        assert observation(np.hstack((image,image)),tag) is None
        samples.append(observation(image,tag))
    print(json.dumps(samples))
