"""独立斑马线推理进程；最新帧覆盖旧帧，无电机接口。"""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
os.environ.setdefault('SPACEMIT_EP_THREADS','4')
os.environ.setdefault('PREVIEW_CPU_THREADS','2')
import argparse,json,time,threading,signal
from pathlib import Path
ENTRY_STARTED=time.monotonic()

MODEL=Path.home()/'duoia/light_preview/models/v2-20261018/crosswalk-640-v2-ep-int8.q.onnx'


def letterbox(frame,size=640):
    import cv2,numpy as np
    h,w=frame.shape[:2];r=min(size/h,size/w);nw,nh=round(w*r),round(h*r)
    dw,dh=(size-nw)/2,(size-nh)/2
    image=cv2.copyMakeBorder(cv2.resize(frame,(nw,nh)),round(dh-.1),round(dh+.1),round(dw-.1),round(dw+.1),cv2.BORDER_CONSTANT,value=(114,114,114))
    return np.ascontiguousarray(image[:,:,::-1].transpose(2,0,1)[None],dtype=np.float32)/255.,r,(dw,dh)


def main():
    def timing(event):
        print(json.dumps(dict(event=event,elapsed_s=time.monotonic()-ENTRY_STARTED)),flush=True)
    import cv2,rclpy,yaml
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from crosswalk_yolo import PreviewDetector,decode,CROSSWALK_EP_SHA
    p=argparse.ArgumentParser();p.add_argument('--model',type=Path,default=MODEL)
    p.add_argument('--config',type=Path,default=Path.home()/'duoia/config/vehicle.json')
    p.add_argument('--confidence',type=float,default=.20)
    p.add_argument('--duration',type=float,default=0.,help='仅视觉采样时长，0表示持续运行；不限制车辆运行时间')
    a=p.parse_args();cv2.setNumThreads(1);timing('vision_imports_ready');detector=PreviewDetector(a.model,threads=2)
    timing('model_ready')
    if detector.sha256!=CROSSWALK_EP_SHA or detector.names!=('crosswalk',):raise RuntimeError('Expected verified crosswalk INT8 model')
    if 'SpaceMITExecutionProvider' not in detector.providers or detector.fallback_note:
        raise RuntimeError('Crosswalk INT8 accelerator unavailable; refusing silent slow CPU fallback')
    cfg=json.loads(a.config.read_text());cal=yaml.safe_load(Path(cfg['camera_calibration']).read_text())
    cap=cv2.VideoCapture(cfg['camera_device'],cv2.CAP_V4L2)
    if not cap.isOpened():raise RuntimeError('Cannot open crosswalk camera; close any camera preview first')
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,cal['image_width']);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,cal['image_height']);cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
    timing('camera_opened')
    stop=threading.Event();lock=threading.Lock();latest=[None];counter=[0]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=rclpy.create_node('forward_crosswalk')
    pub=node.create_publisher(String,'/forward/crosswalk_observations',1)
    def capture():
        try:
            while not stop.is_set():
                ok,frame=cap.read()
                if ok:
                    with lock:
                        counter[0]+=1;latest[0]=(counter[0],time.monotonic(),frame)
                else:stop.wait(.03)
        finally:
            # 采集线程独占读和释放，避免另一线程在cap.read期间释放缓冲区。
            cap.release()
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:stop.set())
    thread=threading.Thread(target=capture,daemon=True);thread.start();last=-1;begun=time.monotonic();last_frame=begun;first_result=False
    print(json.dumps(dict(event='crosswalk_loaded',model=str(a.model),sha256=detector.sha256,providers=detector.providers,ep_threads=os.environ['SPACEMIT_EP_THREADS'],confidence=a.confidence)),flush=True)
    try:
        while not stop.is_set() and rclpy.ok():
            now=time.monotonic()
            if a.duration>0 and now-begun>=a.duration:break
            with lock:item=latest[0]
            if item is None or item[0]==last:
                if now-last_frame>5:raise RuntimeError('No new camera frames for 5s')
                stop.wait(.01);continue
            seq,stamp,frame=item;last=seq;last_frame=now;begin=time.monotonic()
            tensor,ratio,pad=letterbox(frame);output=detector.session.run(None,{detector.input_name:tensor})[0]
            hits=decode(output,frame.shape,ratio,pad,confidence=a.confidence,names=detector.names)
            end=time.monotonic();message=dict(sequence=seq,capture_monotonic=stamp,width=frame.shape[1],height=frame.shape[0],detections=hits,inference_ms=(end-begin)*1000,frame_age=end-stamp,error=None)
            pub.publish(String(data=json.dumps(message)));print(json.dumps(message),flush=True)
            if not first_result:
                first_result=True;timing('first_result_ready')
            rclpy.spin_once(node,timeout_sec=0.)
    finally:
        stop.set();thread.join(timeout=1);node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
