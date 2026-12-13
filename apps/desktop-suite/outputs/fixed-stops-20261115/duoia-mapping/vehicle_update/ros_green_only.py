"""Camera worker for fixed-position stops: green observations only, no motors."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
import argparse,json,time,threading,signal
from pathlib import Path
import cv2
import numpy as np


def green_lamps(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (38, 85, 130), (92, 255, 255))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    joined = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(joined, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    height, width = mask.shape
    boxes = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if min(w, h) < 7 or not 0.55 <= w / h <= 1.65:
            continue
        area = cv2.contourArea(contour)
        if area < 0.4 * w * h or area > 0.045 * width * height:
            continue
        patch = mask[y:y+h, x:x+w]
        if cv2.countNonZero(patch) < 0.23 * w * h:
            continue
        # The illuminated lens sits in a dark housing.
        margin = max(3, round(0.35 * max(w, h)))
        left, top = max(0, x-margin), max(0, y-margin)
        surround = hsv[top:y+h+margin, left:x+w+margin, 2]
        ring = np.ones(surround.shape, dtype=bool)
        ring[y-top:y-top+h, x-left:x-left+w] = False
        if not ring.any() or np.median(surround[ring]) > 105:
            continue
        boxes.append((x, y, w, h))
    return boxes


def main():
    import cv2,yaml,rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    p=argparse.ArgumentParser();p.add_argument('--config',type=Path,default=Path.home()/'duoia/config/vehicle.json')
    p.add_argument('--confidence',type=float,default=.4)
    p.add_argument('--duration',type=float,default=0)
    a=p.parse_args();cv2.setNumThreads(1)
    cfg=json.loads(a.config.read_text());cal=yaml.safe_load(Path(cfg['camera_calibration']).read_text())
    cap=cv2.VideoCapture(cfg['camera_device'],cv2.CAP_V4L2)
    if not cap.isOpened():raise RuntimeError('Cannot open camera; close camera preview')
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,cal['image_width']);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,cal['image_height']);cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=rclpy.create_node('forward_green_only')
    pub=node.create_publisher(String,'/forward/traffic_light_observations',1)
    stop=threading.Event();lock=threading.Lock();latest=[None];counter=[0]
    def capture():
        try:
            while not stop.is_set():
                ok,frame=cap.read()
                if ok:
                    with lock:counter[0]+=1;latest[0]=(counter[0],time.monotonic(),frame)
                else:stop.wait(.03)
        finally:cap.release()
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:stop.set())
    thread=threading.Thread(target=capture,daemon=True);thread.start()
    last=-1;begun=time.monotonic();last_frame=begun
    print(json.dumps(dict(event='green_only_loaded',model='opencv_hsv_green',confidence_kind='binary_rule',gate_threshold=a.confidence)),flush=True)
    try:
        while not stop.is_set() and rclpy.ok():
            now=time.monotonic()
            if a.duration>0 and now-begun>=a.duration:break
            with lock:item=latest[0]
            if item is None or item[0]==last:
                if now-last_frame>5:raise RuntimeError('No new camera frames for 5s')
                stop.wait(.01);continue
            seq,stamp,frame=item;last=seq;last_frame=now;begin=time.monotonic()
            # HSV is a binary decision. Keep the existing observation message format.
            hits = [dict(class_id=0, label='green', confidence=1.0, box_xywh=list(box))
                    for box in green_lamps(frame)]
            end=time.monotonic();message=dict(sequence=seq,capture_monotonic=stamp,detections=hits,
                inference_ms=(end-begin)*1000,frame_age=end-stamp,error=None,model_kind='opencv_hsv_green')
            pub.publish(String(data=json.dumps(message)));print(json.dumps(message),flush=True)
            rclpy.spin_once(node,timeout_sec=0.)
    finally:
        stop.set();thread.join(timeout=1);node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
