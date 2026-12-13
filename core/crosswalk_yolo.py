"""Checksum-approved traffic-light models for the camera-only preview.

2026-10-17: 红绿灯和斑马线的推理后端都从 CPUExecutionProvider 换到 SpaceMIT EP（K1 的 2 TOPS
IME 单元），部署模型是 xslim 量化的 models/ep-int8-20261017/*.q.onnx（opset 18，Detect 头保持浮点）。
见同目录 README.md。不要把 EP_SHAS 里的模型改回 CPU 后端：这类量化图在纯 CPU 上要 1.7-2.5 s。
"""
import hashlib
import os
from pathlib import Path

CROSSWALK_SHA = '4fb8ffa388d561ae256df09c8315b8777bb3f9613649dcd7efd0ea082de1b560'
# 2026-10-17: xslim 量化的 EP 版本（int8 激活 + Detect 头保持浮点），必须由 SpaceMIT EP 执行。
EP_SHA = '9f78b5c6ff3a55c7193c101be8bec77d1a9a3511cfa705ceb488a71fbf16f11b'
# 2026-10-17: 斑马线模型的 EP 版本（同一套 xslim 量化流程）。
CROSSWALK_V1_EP_SHA = 'a2786c00f13ca1b85c624437a397f6de4f63075877445893e808619f5e3f6fc8'
CROSSWALK_EP_SHA = '155c7b3386e43e024da69db535790c775d7dbf630dd9722a1b7dc2dadefbadf2'
EP_SHAS = {EP_SHA, CROSSWALK_EP_SHA, CROSSWALK_V1_EP_SHA}
NAMES = {CROSSWALK_V1_EP_SHA: ('crosswalk',), CROSSWALK_SHA: ('crosswalk',), CROSSWALK_EP_SHA: ('crosswalk',)}
APPROVED = {
    CROSSWALK_SHA: '斑马线 YOLOv5s · FP32 · 640',
    '13cb98699afdcf6d6cfdca203f671aa9d802cbf07d048b6b860693ac376a8c43': '官方原版 640',
    '64def8a8e41688cab5820d50352c0cfd030890ed85e77374eeb5727d6e85f069': '现场微调 20261016 · 640',
    'a31c37d456ea444f51e491a40cbaa17c6a3a4355f61134754880a8aeb6a2e7fc': '现场微调 INT8 · 640 · CPU',
    EP_SHA: '现场微调 INT8 · 640 · EP',
    CROSSWALK_V1_EP_SHA: '斑马线 v1 INT8 · 640 · EP',
    CROSSWALK_EP_SHA: '斑马线 v2 INT8 · 640 · EP',
}


class PreviewDetector:
    def __init__(self, model, threads=2):
        import onnxruntime as ort
        try:
            import spacemit_ort
        except ImportError:
            pass
        self.sha256 = hashlib.sha256(Path(model).read_bytes()).hexdigest()
        if self.sha256 not in APPROVED:
            raise ValueError('Unverified preview model checksum: ' + self.sha256)
        self.label = APPROVED[self.sha256]
        self.names = NAMES.get(self.sha256, ('green','red'))
        self.fallback_note = None
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        options.add_session_config_entry('session.inter_op.allow_spinning', '0')
        providers = ['SpaceMITExecutionProvider', 'CPUExecutionProvider'] if 'SpaceMITExecutionProvider' in ort.get_available_providers() else ['CPUExecutionProvider']
        # Board profiling: mixed provider adds layout conversions to quantized convolutions.
        if self.sha256 == CROSSWALK_SHA or self.sha256 == 'a31c37d456ea444f51e491a40cbaa17c6a3a4355f61134754880a8aeb6a2e7fc':
            providers = ['CPUExecutionProvider']
        if self.sha256 in EP_SHAS:
            # EP-only int8: ~220ms. int8 activations are EP-tuned; CPU fallback of this
            # graph is ~2s, so an EP failure is reported loudly instead of degrading quietly.
            options.intra_op_num_threads = int(os.environ.get('PREVIEW_CPU_THREADS', max(threads, 4)))
            provider_options = [{'SPACEMIT_EP_INTRA_THREAD_NUM': os.environ.get('SPACEMIT_EP_THREADS', '8')}]
            try:
                self.session = ort.InferenceSession(str(model), sess_options=options,
                                                    providers=['SpaceMITExecutionProvider'],
                                                    provider_options=provider_options)
            except Exception as exc:
                self.fallback_note = 'EP init failed (%s); falling back to CPU' % exc
                print(self.fallback_note, flush=True)
                options.intra_op_num_threads = threads
                self.session = ort.InferenceSession(str(model), sess_options=options,
                                                    providers=['CPUExecutionProvider'])
        else:
            self.session = ort.InferenceSession(str(model), sess_options=options, providers=providers)
        inp = self.session.get_inputs()[0]
        out = self.session.get_outputs()[0]
        if inp.shape != [1, 3, 640, 640] or out.shape != [1, 25200, 5+len(self.names)]:
            raise ValueError('Unexpected light model interface')
        self.input_name = inp.name
        self.providers = self.session.get_providers()

import cv2
import numpy as np

def decode(output,shape,ratio,padding,confidence=.4,iou=.45,names=('green','red')):
    pred=np.asarray(output)
    if pred.ndim!=3 or pred.shape[0]!=1 or pred.shape[2]!=5+len(names):raise ValueError('Expected YOLOv5 [1,N,7] for green/red')
    p=pred[0];p=p[np.isfinite(p).all(axis=1)&(p[:,4]>=confidence)]
    if not len(p):return []
    ids=np.argmax(p[:,5:],axis=1);scores=p[:,4]*p[np.arange(len(p)),5+ids]
    h,w=shape[:2];dw,dh=padding;boxes=[];values=[];labels=[]
    for d,c,s in zip(p,ids,scores):
        if s<confidence:continue
        x1=np.clip((d[0]-d[2]/2-dw)/ratio,0,w-1);y1=np.clip((d[1]-d[3]/2-dh)/ratio,0,h-1)
        x2=np.clip((d[0]+d[2]/2-dw)/ratio,0,w-1);y2=np.clip((d[1]+d[3]/2-dh)/ratio,0,h-1)
        if x2-x1<=1 or y2-y1<=1:continue
        boxes.append([float(x1),float(y1),float(x2-x1),float(y2-y1)]);values.append(float(s));labels.append(int(c))
    result=[]
    for c in set(labels):
        inds=[i for i,k in enumerate(labels) if k==c]
        keep=cv2.dnn.NMSBoxes([boxes[i] for i in inds],[values[i] for i in inds],confidence,iou)
        for k in np.asarray(keep).reshape(-1):
            i=inds[int(k)];result.append({'class_id':c,'label':names[c],'confidence':values[i],'box_xywh':boxes[i]})
    return result
