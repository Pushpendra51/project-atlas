import cv2, numpy as np, time
from segmenter_tracker import SegmenterTracker, synthetic_geometry_test

def sequence_test():
    tracker=SegmenterTracker()
    statuses=[]
    for i in range(45):
        frame=np.zeros((240,320,3),np.uint8)
        # visible, then absent, then return
        if i<15 or i>=30:
            x=30+i*2 if i<15 else 90+(i-30)*2
            cv2.rectangle(frame,(x,90),(x+45,135),(0,0,255),-1)
            # deterministic mock grounding rectangle
            grounding={"bbox_norm":[x/320,90/240,45/320,45/240],"confidence":.95} if i in (0,30,35,40) else None
        else:
            grounding=None
        if i==0: grounding={"bbox_norm":[30/320,90/240,45/320,45/240],"confidence":.95}
        if i==30: grounding={"bbox_norm":[90/320,90/240,45/320,45/240],"confidence":.95}
        mask,res=tracker.process(frame,i/30,grounding)
        statuses.append(res["status"])
    assert "TRACKING" in statuses
    assert "LOST" in statuses, statuses
    assert statuses[-1] in ("TRACKING","REACQUIRING"), statuses[-5:]
    print("Sequence test PASS:", {s:statuses.count(s) for s in set(statuses)})

if __name__=="__main__":
    print("Synthetic geometry:",synthetic_geometry_test())
    sequence_test()
