"""Offline integration exercise; synthetic inputs, no vehicle connection."""
from pathlib import Path
import base64,dataclasses,hashlib,json,sys,tempfile
ROOT=Path(__file__).resolve().parent
MAP=ROOT/'outputs/fixed-stops-20261115/duoia-mapping'
sys.path.insert(0,str(MAP/'planner'))
from national_workflow import build_candidates,selected_candidate,default_config,INPUT_NAMES
from simulate import make_map

with tempfile.TemporaryDirectory(prefix='duoia-planner-check-') as directory:
    folder=make_map(Path(directory)/'synthetic')
    files={}
    for name in INPUT_NAMES:
        blob=(folder/name).read_bytes()
        files[name]=dict(data=base64.b64encode(blob).decode(),sha256=hashlib.sha256(blob).hexdigest())
    token=dict(directory='/offline-test/synthetic',state='ready',sha256={n:d['sha256'] for n,d in files.items()})
    snapshot=dict(token=token,files=files,config=dataclasses.asdict(default_config()),active='/offline-test/no-vehicle')
    template=json.loads((MAP/'standard_track.json').read_text(encoding='utf-8'))
    data=Path(directory)/'planner'
    result=build_candidates(snapshot,template,data,'main','OFFLINE-TEST')
    candidates=result['candidates']
    assert len(candidates)==4 and all(c['available'] for c in candidates),candidates
    for item in candidates:
        output,meta,index=selected_candidate(data,item['id'],'main','OFFLINE-TEST')
        assert (output/'route-preview.png').is_file() and (output/'fixed_stops.json').is_file()
    try:selected_candidate(data,candidates[0]['id'],'backup','DIFFERENT-TEST')
    except ValueError:pass
    else:raise AssertionError('Vehicle isolation failed')
    report=dict(ok=True,synthetic_inputs=True,uploaded=False,candidates=candidates)
    logs=ROOT/'运行日志';logs.mkdir(exist_ok=True)
    (logs/'规划检查结果.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print('实测流程和 PDF 流程均生成上绕、下绕及预览；候选校验和车辆隔离通过。测试使用合成地图，无车端操作。')
