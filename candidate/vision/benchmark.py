import cv2, numpy as np, time
from segmenter_tracker import SegmenterTracker, synthetic_geometry_test

def main():
    synthetic_geometry_test()
    tracker=SegmenterTracker()
    frame=np.zeros((480,640,3),np.uint8)
    cv2.rectangle(frame,(220,150),(360,300),(20,180,240),-1)
    grounding={"bbox_norm":[220/640,150/480,140/640,150/480],"confidence":.9}
    lat=[]
    for i in range(600):
        t=time.perf_counter()
        tracker.process(frame,i/30,grounding if i==0 or i%90==0 else None)
        lat.append((time.perf_counter()-t)*1000)
    avg=float(np.mean(lat)); p95=float(np.percentile(lat,95))
    print(f"CPU benchmark 640x480, 600 frames: avg latency={avg:.2f} ms, p95={p95:.2f} ms, throughput={1000/avg:.2f} FPS")
    print("Target >=15 FPS:", "PASS" if 1000/avg>=15 else "NOT MET")
if __name__=="__main__": main()
