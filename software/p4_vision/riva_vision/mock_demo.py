"""Deterministic synthetic bounding-box sequence. NOT object detection."""
import json
from .pipeline import VisionPipeline
from .tracker import Detection

def main():
    p=VisionPipeline(max_distance=200)
    # An artificial target moves to center, disappears, then returns.
    for n,cx in enumerate([180,250,320,None,330]):
        boxes=[] if cx is None else [Detection((cx-20,100,40,60),.8,"mock_bottle")]
        target,_=p.process(boxes,640,480,n)
        print(json.dumps({"mode":"synthetic_mock",**target.to_dict()},allow_nan=False))

if __name__=="__main__":
    main()
