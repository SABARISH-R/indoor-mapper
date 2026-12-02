import json
cells = []
def md(s): cells.append({"cell_type":"markdown","metadata":{},"source":s})
def code(s): cells.append({"cell_type":"code","metadata":{},"execution_count":None,"outputs":[],"source":s})

md("""# House VPS: map from video + positioning server
Runtime → Change runtime type → **T4 GPU**. Run the cells in order.

1. Record a slow walk-through video of the house on your phone (landscape or portrait, 3–6 min, walk slowly, turn slowly, cover every room in both directions).
2. Upload it to Google Drive as `MyDrive/house_vps/walk.mp4` (more videos: `walk2.mp4`, … all get used).
3. Run cells 1–4 to build the map (saved to Drive, so you only build it once).
4. Run cell 5 to start the server; open the printed link's `vps.html` URL on the phone.""")

code("""# 1. Install (about 3 min)
!pip -q install pycolmap kornia
!git clone --quiet --recursive https://github.com/cvg/Hierarchical-Localization /content/hloc
!pip -q install -e /content/hloc
!wget -q https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-linux-amd64 -O /usr/local/bin/cloudflared && chmod +x /usr/local/bin/cloudflared
!pip -q install flask flask-cors
from google.colab import drive; drive.mount('/content/drive')
import sys; sys.path.insert(0, '/content/hloc')  # the clone folder would otherwise shadow the hloc package
import hloc, pycolmap; print('hloc OK |', 'pycolmap', pycolmap.__version__)""")

code("""# 2. Extract frames: 2 per second, max 1280 px
import glob, os, subprocess
from pathlib import Path
VIDEOS = ['/content/drive/MyDrive/house_vps.mp4']   # path(s) of your walk video(s) in Drive
ROOT = Path('/content/drive/MyDrive/house_vps'); OUT = ROOT/'map'; IMG = Path('/content/frames')
OUT.mkdir(parents=True, exist_ok=True); IMG.mkdir(exist_ok=True)
for i, v in enumerate(VIDEOS):
    assert os.path.exists(v), f'Video not found: {v}'
    subprocess.run(['ffmpeg','-loglevel','error','-i',v,'-vf',"fps=2,scale='if(gt(iw,ih),1280,-2)':'if(gt(iw,ih),-2,1280)'",
                    '-q:v','2',str(IMG/f'v{i}_%05d.jpg')], check=True)
print(len(list(IMG.glob('*.jpg'))), 'frames')""")

code("""# 3. Build the 3D map (SuperPoint + LightGlue, MegaLoc pairs). 20–60 min for ~1500 frames.
from hloc import extract_features, match_features, reconstruction, pairs_from_retrieval
import pycolmap
retrieval_conf = extract_features.confs['megaloc']  # NetVLAD's ETH download server times out
feature_conf = extract_features.confs['superpoint_aachen']
matcher_conf = match_features.confs['superpoint+lightglue']
refs = sorted(p.name for p in IMG.glob('*.jpg'))
glob_desc = extract_features.main(retrieval_conf, IMG, OUT)
pairs = OUT/'pairs-sfm.txt'
pairs_from_retrieval.main(glob_desc, pairs, num_matched=20)
feats = extract_features.main(feature_conf, IMG, OUT)
matches = match_features.main(matcher_conf, pairs, feature_conf['output'], OUT)
model = reconstruction.main(OUT/'sfm', IMG, pairs, feats, matches,
        camera_mode=pycolmap.CameraMode.SINGLE, image_list=refs,
        mapper_options={'ba_global_max_num_iterations': 30})
assert model is not None, 'Map build failed: frames did not match well enough (see log above). Record slower, with more light.'
print(model.summary())""")

code("""# 4. Check the map: registered frames and a top-down view of the camera path
import numpy as np, matplotlib.pyplot as plt
model = pycolmap.Reconstruction(OUT/'sfm')
C = np.array([im.projection_center() for im in model.images.values()])
P = np.array([p.xyz for p in model.points3D.values()])
print(len(model.images), 'of', len(refs), 'frames registered;', len(P), 'points')
# gravity guess: smallest-variance axis of camera centres is 'up'
w, V = np.linalg.eigh(np.cov((C-C.mean(0)).T)); ax1, ax2 = V[:,2], V[:,1]
np.save(OUT/'plane.npy', np.stack([C.mean(0), ax1, ax2, V[:,0]]))
pp = (P-C.mean(0)); keep = np.abs(pp@V[:,0]) < 1.0
plt.figure(figsize=(8,8)); plt.scatter(pp[keep]@ax1, pp[keep]@ax2, s=.2, c='#bbb')
cc = C-C.mean(0); plt.plot(cc@ax1, cc@ax2, 'r.', ms=2); plt.axis('equal'); plt.title('top view (map units, not metres yet)')""")

code("""# 5. Positioning server: prints the link to open on the phone. Keep this cell running.
import threading, time, re, io, uuid, shutil
from flask import Flask, request, jsonify
from flask_cors import CORS
from hloc import pairs_from_retrieval
from hloc.localize_sfm import QueryLocalizer, pose_from_cluster
from PIL import Image
# hloc's main() rebuilds each model per call (~40 s/frame); keep one instance per model instead
_models = {}
def _cached(orig):
    def dl(root, name):
        Model = orig(root, name)
        def make(conf):
            k = (name, repr(sorted(conf.items())))
            if k not in _models: _models[k] = Model(conf)
            return _models[k]
        return make
    return dl
if not getattr(extract_features, '_cached', False):
    extract_features.dynamic_load = _cached(extract_features.dynamic_load)
    match_features.dynamic_load = _cached(match_features.dynamic_load)
    extract_features._cached = True
model = pycolmap.Reconstruction(OUT/'sfm')
plane = np.load(OUT/'plane.npy')
db_names = [im.name for im in model.images.values()]
Q = Path('/content/queries'); Q.mkdir(exist_ok=True)
loc_conf = {'estimation': {'ransac': {'max_error': 12}}, 'refinement': {'refine_focal_length': True, 'refine_extra_params': True}}
localizer = QueryLocalizer(model, loc_conf)
lock = threading.Lock()
import h5py
mf = OUT/'q_allfeat.h5'; shutil.copy(feats, mf)  # map features + one query at a time
app = Flask(__name__); CORS(app)

@app.post('/localize')
def localize():
    try: return _localize()
    except Exception as e:
        import traceback; tb = traceback.format_exc(); print(tb)
        return jsonify(ok=False, error=tb[-400:])

def _localize():
    t0 = time.time()
    name = f'q_{uuid.uuid4().hex[:8]}.jpg'
    img = Image.open(io.BytesIO(request.data)).convert('RGB'); img.thumbnail((1280,1280)); img.save(Q/name, quality=92)
    with lock:
        qd = OUT/'q_glob.h5'; qf = OUT/'q_feat.h5'; qp = OUT/'q_pairs.txt'; qm = OUT/'q_match.h5'
        for f in (qd,qf,qm):
            f.unlink(missing_ok=True)
        extract_features.main(retrieval_conf, Q, image_list=[name], feature_path=qd)
        pairs_from_retrieval.main(qd, qp, num_matched=10, db_descriptors=glob_desc, db_list=db_names, query_list=[name])
        extract_features.main(feature_conf, Q, image_list=[name], feature_path=qf)
        # merge query features into a temp copy of the map features for matching
        with h5py.File(qf,'r') as a, h5py.File(mf,'a') as b: a.copy(a[name], b, name=name)
        match_features.main(matcher_conf, qp, features=mf, matches=qm)
        ref_ids = [model.find_image_with_name(l.split()[1]).image_id for l in open(qp).read().split('\\n') if l.strip()]
        cam = pycolmap.infer_camera_from_image(Q/name)
        ret, log = pose_from_cluster(localizer, name, cam, ref_ids, mf, qm)
        with h5py.File(mf,'a') as b: del b[name]
    (Q/name).unlink(missing_ok=True)
    if ret is None:
        return jsonify(ok=False, ms=int((time.time()-t0)*1000))
    cfw = ret['cam_from_world']
    c = cfw.inverse().translation if hasattr(cfw,'inverse') else ret['tvec']
    fwd = cfw.rotation.inverse() * np.array([0,0,1.0])
    d = c - plane[0]
    return jsonify(ok=True, inliers=int(ret['num_inliers']), matches=int(len(ret.get('inlier_mask', ret.get('inliers', [])))),
                   x=float(d@plane[1]), y=float(d@plane[2]), h=float(d@plane[3]),
                   fx=float(fwd@plane[1]), fy=float(fwd@plane[2]), ms=int((time.time()-t0)*1000))

@app.get('/map')
def get_map():
    cc = np.array([im.projection_center() for im in model.images.values()]) - plane[0]
    pp = np.array([p.xyz for p in model.points3D.values()]) - plane[0]
    pp = pp[np.abs(pp@plane[3]) < 1.0][::5]
    return jsonify(path=np.round(np.stack([cc@plane[1], cc@plane[2]],1),3).tolist(),
                   pts=np.round(np.stack([pp@plane[1], pp@plane[2]],1),3).tolist())

threading.Thread(target=lambda: app.run(port=8000, threaded=True), daemon=True).start()
proc = subprocess.Popen(['cloudflared','tunnel','--url','http://localhost:8000'], stderr=subprocess.PIPE, text=True)
for line in proc.stderr:
    m = re.search(r'https://[a-z0-9-]+\\.trycloudflare\\.com', line)
    if m:
        print('SERVER:', m.group(0)); print('On the phone open: https://sabarish-r.github.io/indoor-mapper/vps.html#' + m.group(0)); break""")

nb = {"cells":cells,"metadata":{"accelerator":"GPU","colab":{"gpuType":"T4"},"kernelspec":{"name":"python3","display_name":"Python 3"}},"nbformat":4,"nbformat_minor":0}
json.dump(nb, open('house_vps.ipynb','w'), indent=1)
