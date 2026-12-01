"""Exercise printed geometry, camera calibration and video tracking with known motion."""
import argparse
from fractions import Fraction
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'vision'))
import track
from track import cv, np, av

K = np.array([[1510., 0., 637.], [0., 1503., 396.], [0., 0., 1.]])
SIZE = (1280, 800)
ZERO = np.zeros(5)
OFFSET = np.array([12., -5., 35.])
CHECKS = ROOT/'checks'
SOURCE = CHECKS/'indoor_trace.json'


def rotate(axis, angle):
    a = np.zeros(3)
    a[axis] = angle
    return cv.Rodrigues(a)[0]


def put(img, tile, uv):
    # Map printed outer boundaries to pixel *edges*. Supersampled board corners
    # are subsequently estimated from the independently decoded video.
    h, w = tile.shape
    src = np.float32([[-.5, -.5], [w-.5, -.5], [w-.5, h-.5], [-.5, h-.5]])
    uv = np.asarray(uv, np.float32)
    x, y, sw, sh = cv.boundingRect(uv)
    x1, y1 = max(x-2, 0), max(y-2, 0)
    x2, y2 = min(x+sw+2, SIZE[0]), min(y+sh+2, SIZE[1])
    if x2 <= x1 or y2 <= y1:
        return
    warp = cv.getPerspectiveTransform(src, uv - [np.float32(x1), np.float32(y1)])
    patch = cv.warpPerspective(tile, warp, (x2-x1, y2-y1), borderValue=255)
    img[y1:y2, x1:x2] = np.minimum(img[y1:y2, x1:x2], patch)


def projection(points, R, T):
    return cv.projectPoints(points, cv.Rodrigues(R)[0], T, K, ZERO)[0].reshape(-1, 2)


def write_movie(path, timed_images):
    with av.open(str(path), 'w') as movie:
        video = movie.add_stream('libx264', rate=25)
        video.width, video.height = SIZE
        video.pix_fmt = 'yuv420p'
        video.time_base = video.codec_context.time_base = Fraction(1, 1000)
        video.options = {'crf': '18', 'preset': 'ultrafast', 'threads':'1'}
        for t, img in timed_images:
            f = av.VideoFrame.from_ndarray(img, format='gray')
            f.pts, f.time_base = t, Fraction(1, 1000)
            for packet in video.encode(f):
                movie.mux(packet)
        for packet in video.encode():
            movie.mux(packet)


def calibration_images():
    checker = np.kron(np.indices((7, 10)).sum(axis=0)%2, np.ones((30, 30))).astype('uint8')*255
    pts = np.array([[-110., -77., 0], [110., -77., 0], [110., 77., 0], [-110., 77., 0]])
    rng = np.random.default_rng(940)
    for i in range(35):
        R = rotate(1,rng.uniform(-.55,.55)) @ rotate(0,rng.uniform(-.4,.4)) @ rotate(2,rng.uniform(-.22,.22))
        T = np.array([rng.uniform(-123,123), rng.uniform(-73,73), rng.uniform(560,740)])
        img = np.full(SIZE[::-1], 255, np.uint8)
        put(img, checker, projection(pts, R, T))
        yield i*300, img


def qmatrix(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def walking_images(frames, truths):
    marker = {i:cv.aruco.generateImageMarker(track.DICT, i, 240) for i in [*track.ANCHORS, track.BODY_ID]}
    ground = {i:track.square(track.BOARD_SIDE, xy) for i, xy in track.ANCHORS.items()}
    t = 0
    while t <= 8400:
        f = frames[min(len(frames)-1, round(t/20))]
        q = f['qpos']; axes=qmatrix(q[3:7])
        pos=np.array(q[:3])*1000+[0,140,0]
        yaw=math.degrees(math.atan2(axes[1,0],axes[0,0]))
        truths.append([t/1000, pos[0], pos[1], yaw])
        R = rotate(0,math.pi-.24+.008*math.sin(t*.001)) @ rotate(2,.025)
        T = np.array([0.,0.,1170.])-R@np.array([198.,61.,0.])
        img = np.full(SIZE[::-1], 255, np.uint8)
        for i, model in ground.items():
            if 1620 <= t <= 1940 and i in (1,2):
                continue
            put(img, marker[i], projection(model, R, T))
        if not 3800 <= t <= 4230:
            pts=pos+(axes@(track.square(track.BODY_SIDE)+OFFSET).T).T
            put(img,marker[track.BODY_ID],projection(pts,R,T))
        yield t, cv.GaussianBlur(img,(3,3),.55)
        t += (40, 40, 60)[len(truths)%3]


def run_cli(*args,success=True):
    p=subprocess.run([sys.executable,str(ROOT/'vision/track.py'),*map(str,args)],capture_output=True,text=True)
    assert (p.returncode==0)==success, (p.stdout,p.stderr)


def main(tmp):
    tmp.mkdir(exist_ok=True, parents=True)
    doc = ROOT/'vision/camera_targets.pdf'
    subprocess.run(['pdftoppm','-png','-r','120',str(doc),str(tmp/'sheet')],check=True)
    sheets=[cv.imread(str(tmp/f'sheet-{i}.png'),cv.IMREAD_GRAYSCALE) for i in (1,2,3)]
    for sheet,wanted,side in [(sheets[0],set(track.ANCHORS),38),(sheets[1],{17},54)]:
        corners,ids,_=track.DETECTOR.detectMarkers(sheet)
        assert set(ids.ravel())==wanted
        for i,c in zip(ids.ravel(),corners):
            obs=c.reshape(4,2)
            assert np.allclose(np.linalg.norm(obs-np.roll(obs,1,axis=0),axis=1)*25.4/120,side,atol=.4)
            if i in track.ANCHORS:
                x,y=track.ANCHORS[i]
                assert np.allclose(obs.mean(axis=0)*25.4/120,[148.5+x,210-103-y],atol=.4)
    ok,c=cv.findChessboardCornersSB(sheets[2],track.GRID)
    assert ok and abs(np.linalg.norm(c[1]-c[0])*25.4/120-22)<.35
    calib,video,cam=tmp/'chess.mp4',tmp/'dog.mp4',tmp/'camera.json'
    write_movie(calib,calibration_images())
    run_cli('calibrate',calib,cam)
    camera=json.loads(cam.read_bytes())
    focal_error=max(abs(camera['K'][i][i]/K[i,i]-1) for i in (0,1))
    assert focal_error<.018, camera
    src=json.loads(SOURCE.read_bytes())
    src['frames']=src['frames'][:421]
    short=tmp/'trace.json'
    short.write_text(json.dumps(src,ensure_ascii=False,separators=(',',':'))+'\n')
    truths=[]
    write_movie(video,walking_images(src['frames'],truths))
    out=tmp/'track.json'
    cmd=['track',video,cam,short,out,'--offset',*OFFSET,'--video-anchor',1.2,'--robot-anchor',1.2]
    run_cli(*cmd)
    data=json.loads(out.read_bytes())
    assert data['trace_sha256']==track.digest(short) and data['video_sha256']==track.digest(video)
    assert len(truths)==len(data['samples'])
    errs=[]; ya=[]; bad=0; gaps=0
    for (t,pose),(tt,x,y,yaw) in zip(data['samples'],truths):
        assert abs(t-tt)<1e-6
        occluded=1.62<=t<=1.94 or 3.80<=t<=4.23
        if occluded:
            assert pose is None
            gaps+=1
        elif pose is None:
            bad+=1
        else:
            errs.append(float(np.linalg.norm([x-pose[0],y-pose[1]])))
            ya.append(abs(math.remainder(yaw-pose[2],360)))
    print('Camera', camera,'valid',len(errs),'other exclusions',bad,'XY error mm', np.percentile(errs,[50,95,100]),flush=True)
    assert len(errs)>.85*(len(truths)-gaps)
    assert np.percentile(errs,95)<4 and max(errs)<6 and max(ya)<2
    wrong={**camera,'size':[640,480]}
    wrong_path=tmp/'wrong.json';wrong_path.write_text(json.dumps(wrong))
    run_cli('track',video,wrong_path,short,tmp/'invalid.json',*cmd[5:],success=False)
    (CHECKS/'video_example_trace.json').write_bytes(short.read_bytes())
    (CHECKS/'video_example.json').write_bytes(out.read_bytes())
    paths=['checks/indoor_trace.json','checks/video_example_trace.json','checks/video_example.json',
           'vision/track.py','vision/templates.py','vision/camera_targets.pdf','checks/check_video.py']
    summary=dict(physical_tests=0,video_frames=len(truths),visible_accepted=len(errs),occluded_rejected=gaps,
                 other_rejected=bad,calibration_views=camera['views'],rms_reprojection_px=camera['rms_px'],
                 focal_relative_error=focal_error,position_p95_mm=float(np.percentile(errs,95)),
                 position_max_mm=max(errs),yaw_max_deg=max(ya),hashes={p:track.digest(ROOT/p) for p in paths})
    (CHECKS/'video_tracking.json').write_text(json.dumps(summary,indent=2)+'\n')


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--work',type=Path);a=ap.parse_args()
    if a.work:
        main(a.work)
    else:
        with tempfile.TemporaryDirectory() as d:main(Path(d))
