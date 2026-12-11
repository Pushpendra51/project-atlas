\# PROJECT ATLAS — Level 3 Engineering Answers



\## 1. Hybrid Architecture \& Sampling Rate

The pipeline separates semantic grounding from frame processing using background processing. Local segmentation and tracking process frames without waiting for every VLM request. In offline mock-box testing, the complete video pipeline achieved 181.93 FPS with 6.09 ms p95 latency. Webcam preview reached approximately 23.7 FPS. These measurements were obtained in mock mode, not with a live VLM API.



\## 2. Mask Image Processing

The system applies morphological opening and closing, followed by connected-component filtering to remove noise. It calculates the centroid, normalized centroid, bounding box, area and principal-axis orientation from the binary mask. Synthetic rotated-rectangle testing verified the geometry calculations.



\## 3. Failure \& Re-Acquisition

The tracker uses optical flow, displacement checks and mask validity to detect tracking failure. When the target is absent, it returns an empty mask and zero area, with status transitions through REACQUIRING and LOST. The synthetic sequence test verified tracking and reacquisition state transitions using mock grounding.



\## 4. Live API Readiness

The pipeline accepts a natural-language prompt and supports video and webcam input. The grounding adapter reads VISION\_API\_URL, VISION\_API\_KEY and VISION\_MODEL and supports requests to an OpenAI-compatible vision endpoint. Offline mock mode is verified; real API authentication and semantic recognition still need testing with valid API credentials. Prolonged occlusion and visually similar objects remain challenging cases.

