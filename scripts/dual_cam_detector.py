import json
import time
from dataclasses import dataclass
from typing import Optional, Dict, Tuple

import rospy
from std_msgs.msg import String
from sensor_msgs.msg import Image

import cv2
from cv_bridge import CvBridge

import torch

@dataclass
class Det:
    target_name: str
    conf: float
    bbox: Tuple[int, int, int, int]  # x1,y1,x2,y2
    stamp: float

class DualCamDetector:
    def __init__(self):
        rospy.init_node("dual_cam_detector", anonymous=False)

        self.front_topic = rospy.get_param("~front_topic", "/webcam/image_raw")
        self.down_topic = rospy.get_param("~down_topic", "/down_cam/image_raw")
        self.model_path = rospy.get_param("~model_path", "/home/kutay/catkin_ws/src/kutay_swarm/scripts/heli_best.pt")
        self.conf_th = float(rospy.get_param("~conf_th", 0.60))
        self.confirm_n = int(rospy.get_param("~confirm_n", 2))  # consecutive frames

        self.allowed_targets = None  # None = class adına bakma, conf yeter


        self.pub = rospy.Publisher("/swarm/detection_event", String, queue_size=20)

        self.bridge = CvBridge()
        self.last_confirm: Dict[str, Dict[str, int]] = {
            "front": {},
            "down": {},
        }

        rospy.loginfo(f"[dual_cam_detector] Loading YOLOv5 model: {self.model_path}")
        self.model = torch.hub.load("ultralytics/yolov5", "custom", path=self.model_path, trust_repo=True)
        self.model.conf = 0.25  # keep low; we gate with conf_th
        self.model.iou = 0.45

        self.latest_front: Optional[Image] = None
        self.latest_down: Optional[Image] = None

        rospy.Subscriber(self.front_topic, Image, self.on_front, queue_size=1, buff_size=2**24)
        rospy.Subscriber(self.down_topic, Image, self.on_down, queue_size=1, buff_size=2**24)

        self.timer = rospy.Timer(rospy.Duration(0.05), self.tick)  # 20 Hz

    def on_front(self, msg: Image):
        self.latest_front = msg

    def on_down(self, msg: Image):
        self.latest_down = msg

    def _infer(self, img_bgr) -> Optional[Det]:
        img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
        results = self.model(img_rgb, size=640)
        df = results.pandas().xyxy[0]
        if df is None or df.empty:
            return None

        df = df.sort_values("confidence", ascending=False)
        for _, row in df.iterrows():
            name = str(row["name"])
            conf = float(row["confidence"])
            if conf >= self.conf_th and (self.allowed_targets is None or name in self.allowed_targets):

                x1, y1, x2, y2 = int(row["xmin"]), int(row["ymin"]), int(row["xmax"]), int(row["ymax"])
                return Det(target_name=name, conf=conf, bbox=(x1, y1, x2, y2), stamp=time.time())
        return None

    def _update_confirm(self, cam: str, det: Optional[Det]) -> Optional[Det]:
        if det is None:
            return None

        t = det.target_name
        cur = self.last_confirm[cam].get(t, 0) + 1
        self.last_confirm[cam][t] = cur

        for other in list(self.last_confirm[cam].keys()):
            if other != t:
                self.last_confirm[cam][other] = 0

        if cur >= self.confirm_n:
            return det
        return None

    def tick(self, _evt):
        candidates = []

        if self.latest_front is not None:
            try:
                img = self.bridge.imgmsg_to_cv2(self.latest_front, desired_encoding="bgr8")
                det = self._infer(img)
                det2 = self._update_confirm("front", det)
                if det2:
                    candidates.append(("front", det2))
            except Exception as e:
                rospy.logwarn_throttle(2.0, f"[dual_cam_detector] front infer error: {e}")

        if self.latest_down is not None:
            try:
                img = self.bridge.imgmsg_to_cv2(self.latest_down, desired_encoding="bgr8")
                det = self._infer(img)
                det2 = self._update_confirm("down", det)
                if det2:
                    candidates.append(("down", det2))
            except Exception as e:
                rospy.logwarn_throttle(2.0, f"[dual_cam_detector] down infer error: {e}")

        if not candidates:
            return

        cam_id, det = sorted(candidates, key=lambda x: x[1].stamp)[0]

        payload = {
            "target_name": det.target_name,
            "conf": det.conf,
            "camera_id": cam_id,
            "bbox": {"x1": det.bbox[0], "y1": det.bbox[1], "x2": det.bbox[2], "y2": det.bbox[3]},
            "stamp": det.stamp,
        }
        self.pub.publish(String(data=json.dumps(payload)))
        rospy.loginfo(f"[dual_cam_detector] CONFIRMED {det.target_name} conf={det.conf:.2f} cam={cam_id}")

        self.last_confirm["front"].clear()
        self.last_confirm["down"].clear()

if __name__ == "__main__":
    DualCamDetector()
    rospy.spin()

