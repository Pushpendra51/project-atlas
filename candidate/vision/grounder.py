"""Asynchronous semantic grounding adapter (OpenAI-compatible vision chat API)."""
import os, json, base64, threading, time
from pathlib import Path
import cv2
import requests

class AsyncGrounder:
    def __init__(self, prompt, mock_box=None, interval=1.5):
        self.prompt = prompt
        self.mock_box = mock_box
        self.interval = interval
        self.lock = threading.Lock()
        self.latest = None
        self.updated_at = 0.0
        self.error = None
        self.stop_event = threading.Event()
        self.thread = None
        self.api_url = os.getenv("VISION_API_URL", "").strip()
        self.api_key = os.getenv("VISION_API_KEY", "").strip()
        self.model = os.getenv("VISION_MODEL", "").strip()

    def start(self):
        self.thread = threading.Thread(target=self._worker, daemon=True)
        self.thread.start()
        return self

    def stop(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=0.2)

    def get(self):
        with self.lock:
            return self.latest, (time.time() - self.updated_at) * 1000 if self.updated_at else -1

    def _worker(self):
        while not self.stop_event.is_set():
            # Mock mode is deterministic and useful for offline verification.
            if self.mock_box:
                with self.lock:
                    self.latest = {"bbox_norm": self.mock_box, "confidence": 0.9}
                    self.updated_at = time.time()
                self.stop_event.wait(self.interval)
                continue
            # A real API request needs a frame. runner supplies periodic snapshots.
            self.stop_event.wait(0.25)

    def submit_frame(self, frame):
        if not (self.api_url and self.api_key and self.model):
            return
        if not hasattr(self, "_request_lock"):
            self._request_lock = threading.Lock()
        if not self._request_lock.acquire(blocking=False):
            return
        threading.Thread(target=self._request, args=(frame.copy(),), daemon=True).start()

    def _request(self, frame):
        try:
            ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if not ok:
                return
            image = base64.b64encode(encoded.tobytes()).decode("ascii")
            prompt = (
                "Locate the object described below in this image. Return ONLY JSON: "
                '{"bbox_norm":[x,y,w,h],"confidence":0.0}. '
                "Coordinates are normalized 0..1 relative to image width/height. "
                "If absent return {\"bbox_norm\":null,\"confidence\":0}. "
                "Description: " + self.prompt
            )
            payload = {"model": self.model, "temperature": 0,
                       "messages": [{"role": "user", "content": [
                           {"type": "text", "text": prompt},
                           {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + image}}
                       ]}]}
            r = requests.post(self.api_url, headers={"Authorization": "Bearer " + self.api_key},
                              json=payload, timeout=20)
            r.raise_for_status()
            content = r.json()["choices"][0]["message"]["content"]
            start, end = content.find("{"), content.rfind("}")
            obj = json.loads(content[start:end+1])
            box = obj.get("bbox_norm")
            if box and len(box) == 4:
                box = [max(0, min(1, float(v))) for v in box]
                obj["bbox_norm"] = box
            with self.lock:
                self.latest = obj
                self.updated_at = time.time()
                self.error = None
        except Exception as e:
            self.error = str(e)
        finally:
            self._request_lock.release()
