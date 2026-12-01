"""Metric chassis poses from an overhead video and a registered floor board (mm)."""
import argparse
import hashlib
import json
import math
from collections import Counter
from pathlib import Path

import av
import cv2 as cv
import numpy as np

DICT = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50)
ANCHORS = {0: (-96, 54), 1: (96, 54), 2: (96, -54), 3: (-96, -54)}
BODY_ID = 17
BOARD_SIDE, BODY_SIDE = 38, 54
GRID, TILE = (9, 6), 22
PARAMS = cv.aruco.DetectorParameters()
PARAMS.cornerRefinementMethod = cv.aruco.CORNER_REFINE_APRILTAG
DETECTOR = cv.aruco.ArucoDetector(DICT, PARAMS)


def digest(path):
    with open(path, 'rb') as src:
        sha = hashlib.sha256()
        for chunk in iter(lambda: src.read(1024 * 1024), b''):
            sha.update(chunk)
    return sha.hexdigest()


def video_frames(path):
    with av.open(str(path)) as container:
        stream = container.streams.video[0]
        zero = last = None
        for frame in container.decode(stream):
            if frame.pts is None:
                raise ValueError('В видео есть кадр без времени показа.')
            stamp = float(frame.pts * frame.time_base)
            if last is not None and stamp <= last:
                raise ValueError('Время показа кадров должно возрастать.')
            if zero is None:
                zero = stamp
            last = stamp
            yield stamp - zero, frame.to_ndarray(format='gray')


def square(side, xy=(0, 0)):
    h = side / 2
    return np.array([[x + xy[0], y + xy[1], 0.] for x, y in
                     [(-h, h), (h, h), (h, -h), (-h, -h)]], dtype=np.float64)


def calibrate(src):
    grid = np.zeros((GRID[0] * GRID[1], 3), np.float32)
    grid[:, :2] = np.mgrid[0:GRID[0], 0:GRID[1]].T.reshape(-1, 2) * TILE
    samples, size, last = [], None, -1.
    for t, image in video_frames(src):
        if size is None:
            size = image.shape[::-1]
        if size != image.shape[::-1]:
            raise ValueError('Размер кадров меняется.')
        if t - last < .24:
            continue
        last = t
        found, corners = cv.findChessboardCornersSB(image, GRID)
        if found and all(np.sqrt(np.mean((corners - other)**2)) > .025 * min(size) for other in samples):
            samples.append(corners)
        if len(samples) == 50:
            break
    if len(samples) < 12:
        raise ValueError('Нужно минимум 12 различных положений целой шахматной доски.')
    centers = np.array([p.reshape(-1, 2).mean(axis=0) for p in samples])
    if np.any(np.ptp(centers, axis=0) < np.array(size) * .25):
        raise ValueError('Перемещайте таблицу по горизонтали и вертикали, в том числе к краям кадра.')
    rms, K, dist, rotations, _ = cv.calibrateCamera([grid] * len(samples), samples, size, None, None,
                                                     flags=cv.CALIB_FIX_K3)
    normals = [cv.Rodrigues(r)[0][:, 2] for r in rotations]
    tilt_span = max(math.acos(float(np.clip(abs(a @ b), 0, 1))) for a in normals for b in normals)
    if tilt_span < np.radians(20) or not 0 <= rms <= 1.2 or not np.isfinite(K).all():
        raise ValueError('Калибровка ненадёжна. Снимите резкие кадры с наклоном таблицы в разные стороны.')
    return dict(format='terrain-camera-1', size=size, K=K.tolist(), dist=dist.ravel().tolist(),
                views=len(samples), rms_px=rms, tilt_span_deg=math.degrees(tilt_span))


def poses(obj, pixels, K, dist):
    ok, rotations, translations, _ = cv.solvePnPGeneric(obj, pixels, K, dist, flags=cv.SOLVEPNP_IPPE)
    if not ok:
        return []
    results = []
    for rotation, trans in zip(rotations, translations):
        if len(obj) > 4:
            rotation, trans = cv.solvePnPRefineLM(obj, pixels, K, dist, rotation, trans)
        R = cv.Rodrigues(rotation)[0]
        if (R.T @ -trans)[2, 0] <= 0 or np.min((R @ obj.T + trans)[2]) <= 0:
            continue
        reproj = cv.projectPoints(obj, rotation, trans, K, dist)[0].reshape(-1, 2)
        error = float(np.sqrt(np.mean(np.sum((pixels - reproj)**2, axis=1))))
        if error <= 1.7:
            results.append((error, R, trans.ravel()))
    return sorted(results, key=lambda p: p[0])


def observation(img, K, dist, offset):
    corners, ids, _ = DETECTOR.detectMarkers(img)
    tags = {}
    for marker, pts in zip(() if ids is None else ids.flatten(), corners):
        if marker not in ANCHORS and marker != BODY_ID:
            continue
        if marker in tags:
            return None, 'duplicate'
        p = pts.reshape(4, 2).astype(np.float64)
        if np.linalg.norm(p - np.roll(p, 1, axis=0), axis=1).min() >= 22:
            tags[marker] = p
    if BODY_ID not in tags:
        return None, 'body'
    seen = [i for i in ANCHORS if i in tags]
    if len(seen) < 3:
        return None, 'board'
    world = poses(np.concatenate([square(BOARD_SIDE, ANCHORS[i]) for i in seen]),
                  np.concatenate([tags[i] for i in seen]), K, dist)
    body = poses(square(BODY_SIDE), tags[BODY_ID], K, dist)
    candidates = []
    for err1, ground, center in world:
        for err2, marker, loc in body:
            axes = ground.T @ marker
            if axes[2, 2] < .65:
                continue
            pos = ground.T @ (loc - center) - axes @ offset
            yaw = math.atan2(axes[1, 0], axes[0, 0])
            candidates.append((err1 + err2, pos, yaw))
    if not candidates:
        return None, 'pose'
    candidates.sort(key=lambda c: c[0])
    best, pos, yaw = candidates[0]
    for err, alt, angle in candidates[1:]:
        if err > best + .22:
            break
        if np.linalg.norm((pos - alt)[:2]) > 5 or abs(math.remainder(angle - yaw, math.tau)) > .055:
            return None, 'ambiguity'
    return [round(float(x), 3) for x in (pos[0], pos[1], math.degrees(yaw))], 'ok'


def track(src, camera, trace, offset, video_anchor, robot_anchor):
    if camera.get('format') != 'terrain-camera-1':
        raise ValueError('Нужен файл из команды calibrate.')
    K, dist = np.array(camera['K'], dtype=float), np.array(camera['dist'], dtype=float)
    if (K.shape != (3, 3) or dist.shape != (5,) or not np.isfinite(K).all() or not np.isfinite(dist).all()
            or min(K[0, 0], K[1, 1]) <= 0):
        raise ValueError('Неверные параметры камеры.')
    auto = video_anchor is None and robot_anchor is None
    if (not all(math.isfinite(x) for x in offset) or (not auto and
            (None in (video_anchor, robot_anchor) or not all(math.isfinite(x) and x >= 0 for x in (video_anchor, robot_anchor))))):
        raise ValueError('Проверьте смещение метки и секунды синхронизации.')
    samples, counts = [], Counter()
    for t, img in video_frames(src):
        if list(img.shape[::-1]) != list(camera['size']):
            raise ValueError('Размер кадров отличается от калибровки.')
        m, reason = observation(img, K, dist, offset)
        counts[reason] += 1
        samples.append([round(t, 6), m])
    if not samples or (not auto and video_anchor > samples[-1][0]) or counts['ok'] < 3:
        raise ValueError('Недостаточно измерений или метка времени за пределами видео.')
    return dict(format='terrain-video-1', trace_sha256=digest(trace), video_sha256=digest(src),
                video_anchor_s=video_anchor, robot_anchor_s=robot_anchor, offset_mm=list(offset),
                counts=dict(counts), samples=samples)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='action', required=True)
    c = sub.add_parser('calibrate')
    c.add_argument('video', type=Path)
    c.add_argument('output', type=Path)
    c = sub.add_parser('track')
    for key in ('video', 'camera', 'trace', 'output'):
        c.add_argument(key, type=Path)
    c.add_argument('--offset', nargs=3, type=float, required=True, metavar=('X', 'Y', 'Z'))
    c.add_argument('--video-anchor', type=float)
    c.add_argument('--robot-anchor', type=float)
    a = p.parse_args()
    sources = [getattr(a, k) for k in ('video', 'camera', 'trace') if hasattr(a, k)]
    if any(src.resolve() == a.output.resolve() for src in sources):
        p.error('Укажите отдельный выходной файл.')
    try:
        result = calibrate(a.video) if a.action == 'calibrate' else track(
            a.video, json.loads(a.camera.read_bytes()), a.trace, np.array(a.offset), a.video_anchor, a.robot_anchor)
        a.output.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(',', ':'))+'\n')
    except (ValueError, OSError, cv.error, KeyError, IndexError) as e:
        p.exit(1, str(e)+'\n')
    print(a.output, result.get('counts', f"RMS {result.get('rms_px', 0):.3f} px"))


if __name__ == '__main__':
    main()
