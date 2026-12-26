"""Standalone recorded-video or webcam pipeline; no ROS required."""
import argparse
import json
import time
import uuid
from pathlib import Path
from .detector import YoloDetector
from .pipeline import VisionPipeline

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--source",required=True,help="video path or camera index (e.g. 0)")
    parser.add_argument("--weights",help="local weights file (.pt or YOLOX .onnx)")
    parser.add_argument("--deployment",type=Path,help="frozen deployment.json: model, classes and thresholds")
    parser.add_argument("--backend",choices=("ultralytics","yolox"),default="ultralytics")
    parser.add_argument("--hold-frames",type=int,default=3,help="frames to keep a missing target locked")
    parser.add_argument("--labels",default="bottle",help="comma-separated class names to keep")
    parser.add_argument("--classes",help="yolox only: every class the model outputs, in order (default: 80 COCO names)")
    parser.add_argument("--channels",choices=("rgb","bgr"),help="yolox only: input order (zoo model rgb, own training bgr)")
    parser.add_argument("--stream-id",help="identifies this camera run (default: new random ID)")
    parser.add_argument("--timestamp-source",choices=("auto","monotonic","media"),default="auto",
                        help="auto: monotonic clock for a camera, video position (replay) for a file")
    parser.add_argument("--start-ms",type=int,default=0,help="media timestamps: clock time of the first frame")
    parser.add_argument("--confidence",type=float,help="default 0.35, or the frozen value")
    parser.add_argument("--device",default="cpu")
    parser.add_argument("--size",type=int,default=640)
    parser.add_argument("--output",type=Path,default=Path("annotated.mp4"))
    parser.add_argument("--log",type=Path,default=Path("detections.jsonl"))
    parser.add_argument("--show",action="store_true")
    parser.add_argument("--max-frames",type=int,default=0)
    args=parser.parse_args()
    if args.deployment:
        if args.weights or args.classes or args.channels or args.confidence is not None:
            parser.error("--deployment already fixes the model, classes, channels and confidence")
        args.backend="yolox"
    elif not args.weights:
        parser.error("give --weights or --deployment")
    elif args.confidence is None:
        args.confidence=.35
    if args.backend!="yolox" and (args.classes or args.channels):
        parser.error("--classes and --channels need --backend yolox")
    if args.start_ms<0:
        parser.error("--start-ms must not be negative")
    if args.timestamp_source=="media" and args.source.isdecimal():
        parser.error("a camera has no video position; use --timestamp-source monotonic")
    stream_id=args.stream_id or uuid.uuid4().hex
    import cv2
    if args.deployment:
        from .yolox_detector import from_deployment
        detector=from_deployment(args.deployment)
        args.confidence=detector.confidence
    elif args.backend=="yolox":
        from .yolox_detector import YoloxDetector
        options={}
        if args.classes:
            options["classes"]=tuple(c.strip().casefold() for c in args.classes.split(","))
        if args.channels:
            options["channels"]=args.channels
        detector=YoloxDetector(args.weights,args.labels.split(","),args.confidence,**options)
    else:
        detector=YoloDetector(args.weights,args.labels.split(","),args.confidence,args.size,args.device)
    pipeline=VisionPipeline(confidence_threshold=args.confidence,target_hold_frames=args.hold_frames)
    camera=args.source.isdecimal()
    source=int(args.source) if camera else args.source
    clock=args.timestamp_source
    if clock=="auto":
        clock="monotonic" if camera else "media"
    if not camera and not Path(source).is_file():
        raise FileNotFoundError(source)
    for path in (args.output,args.log):
        if path.exists():
            raise FileExistsError(f"Choose a new output path: {path}")
        path.parent.mkdir(parents=True,exist_ok=True)
    if args.output.resolve()==args.log.resolve():
        raise ValueError("Output video and log must be distinct")
    cap=cv2.VideoCapture(source)
    writer=None
    count=0
    started=time.perf_counter()
    try:
        if not cap.isOpened():
            raise RuntimeError("Could not open source")
        fps=cap.get(cv2.CAP_PROP_FPS)
        if not 1<=fps<=240:
            fps=30.0
        with args.log.open("x",encoding="utf-8") as log:
            while True:
                ok, frame=cap.read()
                # Stamped as soon as the frame arrives, before detection. Exposure was slightly earlier.
                arrived_ms=time.monotonic_ns()//1_000_000
                if not ok:
                    break
                media_ms=None if camera else cap.get(cv2.CAP_PROP_POS_MSEC)
                stamp=arrived_ms if clock=="monotonic" else args.start_ms+round(media_ms)
                h,w=frame.shape[:2]
                begin=time.perf_counter()
                if args.backend=="yolox":
                    predictions=detector.detect_all(frame)
                    detections=detector.select(predictions)
                else:
                    predictions=detections=detector.detect(frame)
                detected=time.perf_counter()
                target,visible=pipeline.process(detections,w,h,count,stamp,stream_id)
                tracked=time.perf_counter()
                latency=(tracked-begin)*1000
                row=target.to_dict()
                row["detector_processing_ms"]=round(latency,3)  # detector + tracking
                row["detector_ms"]=round((detected-begin)*1000,3)
                row["tracking_ms"]=round((tracked-detected)*1000,3)
                row["backend"]=args.backend
                # ultralytics backend only returns the requested labels
                row["detections"]=[{"label":d.label,"confidence":d.confidence,"bbox_xywh":d.bbox}
                                   for d in predictions]
                row["source_frame_time_ms"]=media_ms
                row["timestamp_source"]=clock   # "media" is replay time, not live acquisition
                row["visible_track_count"]=len(visible)
                log.write(json.dumps(row,allow_nan=False)+"\n")
                for tid,track in visible.items():
                    d=track.detection
                    x,y,bw,bh=map(int,d.bbox)
                    col=(0,220,120) if tid==target.track_id else (220,160,0)
                    cv2.rectangle(frame,(x,y),(x+bw,y+bh),col,2)
                    cv2.putText(frame,f"#{tid} {d.label} {d.confidence:.2f}",
                                (x,max(15,y-5)),cv2.FONT_HERSHEY_SIMPLEX,.5,col,1)
                cv2.line(frame,(w//2,0),(w//2,h),(240,240,240),1)
                status=("ALIGNED" if target.aligned else f"error {target.horizontal_error:+.2f}") if target.valid else "NO TARGET"
                cv2.putText(frame,f"RIVA | {status} | {latency:.0f} ms",(10,25),
                            cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),2)
                if writer is None:
                    writer=cv2.VideoWriter(str(args.output),cv2.VideoWriter_fourcc(*"mp4v"),fps,(w,h))
                    if not writer.isOpened():
                        raise RuntimeError("Could not create output video")
                writer.write(frame)
                count+=1
                if args.show:
                    cv2.imshow("RIVA Vision",frame)
                    if cv2.waitKey(1)&255==ord("q"):
                        break
                if args.max_frames>0 and count>=args.max_frames:
                    break
        if count==0:
            raise RuntimeError("No frames processed")
        elapsed=time.perf_counter()-started
        print(f"Processed {count} frames. Video: {args.output}; log: {args.log}")
        print(f"End-to-end throughput incl. decode and video write: {count/elapsed:.2f} frames/s")
    finally:
        cap.release()
        if writer is not None:
            writer.release()
        if args.show:
            cv2.destroyAllWindows()

if __name__=="__main__":
    main()
