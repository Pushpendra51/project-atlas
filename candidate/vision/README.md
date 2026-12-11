# Level 3 — Prompt-driven object segmentation and localization

## Install (Windows)
```cmd
cd /d E:\project-atlas
python -m pip install -r candidate\vision\requirements.txt
```
Python, OpenCV and NumPy may already be installed. `requests` is needed for API mode.

## Offline demo (no API key)
The mock box is normalized `x,y,w,h` and is intended for a quick local smoke test:
```cmd
python candidate\vision\runner.py --video path\to\clip.mp4 --prompt "red object" --mock-box 0.25,0.25,0.25,0.25
```
Webcam:
```cmd
python candidate\vision\runner.py --live 0 --prompt "red bottle" --display --mock-box 0.3,0.2,0.2,0.5
```
Frame directory:
```cmd
python candidate\vision\runner.py --live path\to\frames --prompt "red object" --mock-box 0.25,0.25,0.25,0.25
```

## Live VLM grounding
Copy `.env.example` to `.env`, set `VISION_API_URL`, `VISION_API_KEY`, `VISION_MODEL`, then load variables in the shell (or export them in your environment). The adapter expects an OpenAI-compatible `/chat/completions` endpoint returning JSON with `bbox_norm:[x,y,w,h]` and `confidence`. The request runs on a background thread; the frame loop never waits for it.

## Outputs
`out/tracks.jsonl` has one record per sampled frame. `out/annotated.mp4` contains the overlay.
`process_frame(frame, timestamp, description, grounding)` is the shared frame-processing entry point used by both source modes.

## Verification
```cmd
python candidate\vision\tests.py
python candidate\vision\benchmark.py
```
Benchmark values are machine-dependent. Report the measured values, not a claimed target.
