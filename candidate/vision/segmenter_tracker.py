"""Fast mask extraction, temporal tracking, and mask-derived geometry."""
import cv2, numpy as np, time, math

def clean_mask(mask):
    mask = (mask > 0).astype(np.uint8) * 255
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5,5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    if n <= 1:
        return np.zeros_like(mask)
    idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[idx, cv2.CC_STAT_AREA] < 25:
        return np.zeros_like(mask)
    return (labels == idx).astype(np.uint8) * 255

def geometry(mask):
    h, w = mask.shape[:2]
    ys, xs = np.where(mask > 0)
    area = int(len(xs))
    if area == 0:
        return {"centroid_px": None, "centroid_norm": None, "bbox": [0,0,0,0],
                "orientation_deg": 0.0, "area_px": 0, "area_pct": 0.0}
    x0, x1, y0, y1 = int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())
    cx, cy = float(xs.mean()), float(ys.mean())
    pts = np.column_stack((xs-cx, ys-cy)).astype(np.float64)
    cov = np.cov(pts, rowvar=False) if area > 1 else np.zeros((2,2))
    vals, vecs = np.linalg.eigh(cov)
    v = vecs[:, int(np.argmax(vals))]
    angle = math.degrees(math.atan2(v[1], v[0]))
    return {"centroid_px": [round(cx,2), round(cy,2)],
            "centroid_norm": [round(cx/max(w-1,1),6), round(cy/max(h-1,1),6)],
            "bbox": [x0, y0, x1-x0+1, y1-y0+1],
            "orientation_deg": round(angle,2), "area_px": area,
            "area_pct": round(100.0*area/(w*h),4)}

class SegmenterTracker:
    def __init__(self):
        self.prev_gray = None
        self.prev_mask = None
        self.prev_center = None
        self.prev_time = None
        self.lost_count = 0
        self.status = "LOST"
        self.color = None

    def _box_mask(self, frame, box):
        h,w = frame.shape[:2]
        x,y,bw,bh = box
        x=max(0,min(w-1,x)); y=max(0,min(h-1,y))
        bw=max(1,min(w-x,bw)); bh=max(1,min(h-y,bh))
        rect=(x,y,bw,bh)
        gc=np.zeros((h,w),np.uint8)
        bg=np.zeros((1,65),np.float64); fg=np.zeros((1,65),np.float64)
        try:
            cv2.grabCut(frame, gc, rect, bg, fg, 2, cv2.GC_INIT_WITH_RECT)
            mask=np.where((gc==cv2.GC_FGD)|(gc==cv2.GC_PR_FGD),255,0).astype(np.uint8)
        except cv2.error:
            mask=np.zeros((h,w),np.uint8); mask[y:y+bh,x:x+bw]=255
        return clean_mask(mask)

    def process(self, frame, timestamp, grounding=None):
        t0=time.perf_counter()
        h,w=frame.shape[:2]
        gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        mask=np.zeros((h,w),np.uint8)
        used_grounding=False
        if grounding and grounding.get("bbox_norm") and grounding.get("confidence",0)>=0.15:
            nx,ny,nw,nh=grounding["bbox_norm"]
            box=[int(nx*w),int(ny*h),max(2,int(nw*w)),max(2,int(nh*h))]
            mask=self._box_mask(frame,box)
            if np.count_nonzero(mask)>0:
                used_grounding=True
        # Fast local propagation: optical flow tracks previous mask pixels.
        if not used_grounding and self.prev_gray is not None and self.prev_mask is not None and np.count_nonzero(self.prev_mask):
            p=cv2.goodFeaturesToTrack(self.prev_gray, maxCorners=120, qualityLevel=.01,
                                      minDistance=5, mask=self.prev_mask)
            if p is not None and len(p)>=3:
                q,st,_=cv2.calcOpticalFlowPyrLK(self.prev_gray,gray,p,None)
                good=st.reshape(-1)>0
                if np.count_nonzero(good)>=3:
                    old=p.reshape(-1,2)[good]; new=q.reshape(-1,2)[good]
                    delta=np.median(new-old,axis=0)
                    if np.linalg.norm(delta)<max(40,0.12*math.hypot(w,h)):
                        M=np.float32([[1,0,delta[0]],[0,1,delta[1]]])
                        mask=cv2.warpAffine(self.prev_mask,M,(w,h))
                        # Local appearance refinement around propagated mask.
                        mask=clean_mask(mask)
        mask=clean_mask(mask)
        g=geometry(mask)
        center=g["centroid_px"]
        if center is not None and self.prev_center is not None:
            jump=math.dist(center,self.prev_center)
            if jump>max(80,0.18*math.hypot(w,h)) and not used_grounding:
                mask=np.zeros_like(mask); g=geometry(mask); center=None
        if center is not None:
            self.status="TRACKING" if used_grounding or self.lost_count==0 else "REACQUIRING"
            self.lost_count=0
        else:
            self.lost_count+=1
            self.status="REACQUIRING" if self.lost_count<=5 else "LOST"
            if self.status=="LOST":
                self.prev_center=None
        displacement=None; velocity=None
        if center is not None and self.prev_center is not None:
            displacement=[round(center[0]-self.prev_center[0],2),round(center[1]-self.prev_center[1],2)]
            dt=max(1e-6,float(timestamp)-float(self.prev_time or timestamp))
            velocity=[round(displacement[0]/dt,2),round(displacement[1]/dt,2)]
        if center is not None:
            self.prev_center=center; self.prev_time=timestamp
        self.prev_gray=gray
        self.prev_mask=mask.copy()
        result={"status":self.status,**g,"displacement_px":displacement,"velocity_px_s":velocity,
                "processing_ms":round((time.perf_counter()-t0)*1000,3)}
        return mask,result

def synthetic_geometry_test():
    h, w = 240, 320
    mask = np.zeros((h, w), np.uint8)

    rect = ((160, 120), (100, 40), 30)
    cv2.fillConvexPoly(
        mask,
        cv2.boxPoints(rect).astype(np.int32),
        255
    )

    cleaned = clean_mask(mask)
    g = geometry(cleaned)

    # Check centroid
    assert abs(g["centroid_px"][0] - 160) < 2, g
    assert abs(g["centroid_px"][1] - 120) < 2, g

    # Check principal-axis orientation
    angle = g["orientation_deg"]
    assert min(abs(angle - 30), abs(angle + 150)) < 3, g

    # Check oriented dimensions using minimum-area rectangle
    contours, _ = cv2.findContours(
        cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    rw, rh = cv2.minAreaRect(contours[0])[1]
    dimensions = sorted([rw, rh])

    assert abs(dimensions[0] - 40) < 4, (g, dimensions)
    assert abs(dimensions[1] - 100) < 4, (g, dimensions)

    return g