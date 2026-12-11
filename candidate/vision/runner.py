"""CLI for video, webcam index, or image directory; same process_frame API."""
import argparse, os, json, time, glob
from pathlib import Path
import cv2, numpy as np
from grounder import AsyncGrounder
from segmenter_tracker import SegmenterTracker

def process_frame(tracker, frame, timestamp, description, grounding=None):
    return tracker.process(frame,timestamp,grounding)

def draw(frame,mask,result,fps):
    out=frame.copy()
    if np.any(mask):
        tint=np.zeros_like(out); tint[:,:,1]=220
        out=cv2.addWeighted(out,1.0,tint,0.32,0, dst=out, dtype=-1) if False else out
        overlay=out.copy(); overlay[mask>0]=(40,220,60)
        out=cv2.addWeighted(out,0.72,overlay,0.28,0)
        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out,contours,-1,(0,255,255),2)
        c=result.get("centroid_px")
        if c:
            x,y=map(int,c); cv2.drawMarker(out,(x,y),(0,0,255),cv2.MARKER_CROSS,18,2)
            theta=np.deg2rad(result.get("orientation_deg",0))
            cv2.arrowedLine(out,(x,y),(int(x+45*np.cos(theta)),int(y+45*np.sin(theta))),(255,0,0),2)
        x,y,bw,bh=result["bbox"]
        if bw and bh: cv2.rectangle(out,(x,y),(x+bw,y+bh),(255,255,0),2)
    cv2.putText(out,f'{result["status"]} | {fps:.1f} FPS',(12,28),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,255,255),2)
    return out

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--prompt",required=True)
    group=ap.add_mutually_exclusive_group(required=True)
    group.add_argument("--video")
    group.add_argument("--live",help="camera index or frame directory")
    ap.add_argument("--mock-box",default="",help="offline normalized x,y,w,h")
    ap.add_argument("--display",action="store_true")
    ap.add_argument("--sample-every",type=int,default=1)
    args=ap.parse_args()
    mock=[float(x) for x in args.mock_box.split(",")] if args.mock_box else None
    os.makedirs("candidate/vision/out",exist_ok=True)
    outdir=Path(__file__).parent/"out"; outdir.mkdir(exist_ok=True)
    grounder=AsyncGrounder(args.prompt,mock_box=mock).start()
    tracker=SegmenterTracker()
    cap=None; paths=None
    if args.video:
        cap=cv2.VideoCapture(args.video)
    elif args.live.isdigit():
        cap=cv2.VideoCapture(int(args.live))
    else:
        paths=sorted(glob.glob(os.path.join(args.live,"*")))
    if cap is not None and not cap.isOpened():
        raise SystemExit("Cannot open video/camera source")
    log=open(outdir/"tracks.jsonl","w",encoding="utf-8")
    writer=None; idx=0; t_start=time.perf_counter(); frame_times=[]; last_ground=0
    try:
        while True:
            if cap is not None:
                ok,frame=cap.read()
                if not ok: break
                timestamp=cap.get(cv2.CAP_PROP_POS_MSEC)/1000.0
                if timestamp<=0: timestamp=idx/30.0
            else:
                if idx>=len(paths): break
                frame=cv2.imread(paths[idx])
                if frame is None: idx+=1; continue
                timestamp=idx/30.0
            if idx%max(1,args.sample_every): idx+=1; continue
            now=time.perf_counter()
            if now-last_ground>1.5:
                grounder.submit_frame(frame); last_ground=now
            grounding,age=grounder.get()

            if not hasattr(main, "_last_grounding_age"):
                main._last_grounding_age = None

            fresh_grounding = (
                grounding is not None and
                (main._last_grounding_age is None or age < main._last_grounding_age)
            )

            if fresh_grounding:
                main._last_grounding_age = age

            mask,res=process_frame(
                tracker,
                frame,
                timestamp,
                args.prompt,
                grounding if fresh_grounding else None
            )
            elapsed=time.perf_counter()-t_start
            fps=(idx+1)/max(elapsed,1e-9)
            res.update({"frame_idx":idx,"timestamp_ms":round(timestamp*1000,2),
                        "fps_instant":round(1/max(time.perf_counter()-now,1e-9),2),
                        "vlm_sync_age_ms":round(age,2)})
            log.write(json.dumps(res)+"\n")
            frame_times.append((time.perf_counter()-now)*1000)
            vis=draw(frame,mask,res,fps)
            if writer is None:
                h,w=vis.shape[:2]
                writer=cv2.VideoWriter(str(outdir/"annotated.mp4"),cv2.VideoWriter_fourcc(*"mp4v"),30,(w,h))
            writer.write(vis)
            if args.display:
                cv2.imshow("Prompt-driven tracking (q to quit)",vis)
                if cv2.waitKey(1)&0xff==ord("q"): break
            idx+=1
    finally:
        grounder.stop(); log.close()
        if cap is not None: cap.release()
        if writer is not None: writer.release()
        cv2.destroyAllWindows()
    if frame_times:
        print(f"Frames: {len(frame_times)} | avg FPS: {1000/(sum(frame_times)/len(frame_times)):.2f} | "
              f"p95 latency: {float(np.percentile(frame_times,95)):.2f} ms")
        print("Artifacts:",outdir)

if __name__=="__main__": main()
