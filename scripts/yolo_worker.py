
import zmq
import cv2
import numpy as np
import torch
import time

MODEL_PATH = "/home/kutay/catkin_ws/src/kutay_swarm/scripts/heli_best.pt"
CONF_TH = 0.20
IOU_TH = 0.45
DEVICE = "cuda" if torch.cuda.is_available() else "cpu"

ZMQ_BIND = "tcp://127.0.0.1:5555"


def main():
    print(f"[YOLO_WORKER] starting... device={DEVICE}")
    print(f"[YOLO_WORKER] model={MODEL_PATH} conf={CONF_TH} iou={IOU_TH}")

    model = torch.hub.load("ultralytics/yolov5", "custom", path=MODEL_PATH, trust_repo=True)
    model.to(DEVICE)
    model.conf = CONF_TH
    model.iou = IOU_TH

    ctx = zmq.Context()
    sock = ctx.socket(zmq.REP)
    sock.bind(ZMQ_BIND)
    print(f"[YOLO_WORKER] ZMQ bound: {ZMQ_BIND}")
    print("[YOLO_WORKER] READY")

    while True:
        try:
            payload = sock.recv()
            np_arr = np.frombuffer(payload, dtype=np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if frame is None:
                sock.send_json({"ok": False, "error": "decode_fail", "detections": []})
                continue

            results = model(frame, size=640)
            df = results.pandas().xyxy[0]

            detections = []
            for _, row in df.iterrows():
                conf = float(row["confidence"])
                if conf < CONF_TH:
                    continue

                det = {
                    "target_name": "helicopter",
                    "conf": conf,
                    "bbox": {
                        "x1": int(row["xmin"]),
                        "y1": int(row["ymin"]),
                        "x2": int(row["xmax"]),
                        "y2": int(row["ymax"]),
                    }
                }
                detections.append(det)

            if detections:
                best = max(detections, key=lambda d: d["conf"])
                print(f"[YOLO_WORKER] DETECT helicopter conf={best['conf']:.2f} bbox={best['bbox']}")

            sock.send_json({"ok": True, "detections": detections})

        except KeyboardInterrupt:
            break
        except Exception as e:
            try:
                sock.send_json({"ok": False, "error": str(e), "detections": []})
            except Exception:
                pass
            time.sleep(0.05)

    sock.close()
    ctx.term()


if __name__ == "__main__":
    main()

