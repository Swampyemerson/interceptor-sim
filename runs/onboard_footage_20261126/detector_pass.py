import sys, glob, os, csv
from ultralytics import YOLO
root='data/own_target/onboard_20261126'
m=YOLO('scripts/seeker/weights/drone_yolo11x.pt')
fh=open(root+'/teacher_boxes.csv','w',newline=''); w=csv.writer(fh); w.writerow(['video','frame','x0','y0','x1','y1','conf'])
for vd in sorted(glob.glob(root+'/video_*')):
    fs=sorted(glob.glob(vd+'/frames/*.jpg')); n=0
    for k in range(0,len(fs),8):
        for p,r in zip(fs[k:k+8], m.predict(fs[k:k+8], imgsz=1280, conf=0.10, verbose=False, device=0)):
            for b,c in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy()):
                w.writerow([os.path.basename(vd), int(os.path.basename(p)[1:7])]+[round(float(x),1) for x in b]+[round(float(c),3)]); n+=1
    print(os.path.basename(vd), len(fs), 'frames', n, 'boxes', flush=True); fh.flush()
