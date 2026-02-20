
import json
import cv2
import rospy
import torch
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge


class YoloDebugROS:
    """
    - /webcam/image_raw (veya verdiğin topic) dinler
    - YOLO ile tespit yapar
    - BBox çizilmiş görüntüyü /yolo/debug_image yayınlar
    - Detections JSON'u /yolo/debug_detections yayınlar
    - En önemlisi: tespit olunca /swarm/detection_event yayınlar (orchestrator tetikler)
    """

    def __init__(self):
        rospy.init_node("yolo_debug_ros", anonymous=False)

        self.image_topic = rospy.get_param("~image_topic", "/webcam/image_raw")
        self.model_path = rospy.get_param(
            "~model_path",
            "/home/kutay/catkin_ws/src/kutay_swarm/scripts/heli_best.pt"
        )
        self.conf_th = float(rospy.get_param("~conf_th", 0.20))
        self.iou_th = float(rospy.get_param("~iou_th", 0.45))
        self.imgsz = int(rospy.get_param("~imgsz", 640))
        self.publish_every_n = int(rospy.get_param("~publish_every_n", 1))  # 1 = her frame

        self.bridge = CvBridge()
        self.last_frame = None
        self.frame_count = 0

        rospy.loginfo(f"[yolo_debug_ros] loading model: {self.model_path}")
        self.model = torch.hub.load("ultralytics/yolov5", "custom", path=self.model_path, trust_repo=True)
        self.model.conf = self.conf_th
        self.model.iou = self.iou_th
        rospy.loginfo(f"[yolo_debug_ros] model loaded. names={self.model.names}")

        self.pub_img = rospy.Publisher("/yolo/debug_image", Image, queue_size=1)
        self.pub_det = rospy.Publisher("/yolo/debug_detections", String, queue_size=10)
        self.pub_swarm = rospy.Publisher("/swarm/detection_event", String, queue_size=50)

        rospy.Subscriber(self.image_topic, Image, self.cb, queue_size=1, buff_size=2**24)

        rospy.loginfo(f"[yolo_debug_ros] listening: {self.image_topic}")
        rospy.loginfo("[yolo_debug_ros] publishing: /yolo/debug_image, /yolo/debug_detections, /swarm/detection_event")

    def cb(self, msg: Image):
        try:
            self.last_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            rospy.logwarn(f"[yolo_debug_ros] cv_bridge error: {e}")

        self.frame_count += 1
        if self.publish_every_n > 1 and (self.frame_count % self.publish_every_n != 0):
            return

        if self.last_frame is None:
            return

        frame = self.last_frame.copy()

        res = self.model(frame, size=self.imgsz)
        df = res.pandas().xyxy[0]  # columns: xmin,ymin,xmax,ymax,confidence,class,name

        dets = []
        best = None
        best_conf = -1.0

        for _, r in df.iterrows():
            conf = float(r["confidence"])
            if conf < self.conf_th:
                continue

            name = str(r["name"])
            x1, y1, x2, y2 = int(r["xmin"]), int(r["ymin"]), int(r["xmax"]), int(r["ymax"])

            det = {"name": name, "conf": conf, "bbox": {"x1": x1, "y1": y1, "x2": x2, "y2": y2}}
            dets.append(det)

            if conf > best_conf:
                best_conf = conf
                best = det

            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(
                frame, f"{name} {conf:.2f}", (x1, max(0, y1 - 7)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2
            )

        self.pub_det.publish(String(data=json.dumps({
            "image_topic": self.image_topic,
            "model_path": self.model_path,
            "conf_th": self.conf_th,
            "count": len(dets),
            "detections": dets[:10]
        })))

        try:
            self.pub_img.publish(self.bridge.cv2_to_imgmsg(frame, encoding="bgr8"))
        except Exception as e:
            rospy.logwarn(f"[yolo_debug_ros] publish image error: {e}")

        if best is not None:
            event = {
                "target_name": "helicopter",
                "conf": float(best["conf"]),
                "bbox": best["bbox"],
                "stamp": float(rospy.Time.now().to_sec())
            }
            self.pub_swarm.publish(String(data=json.dumps(event)))
            rospy.loginfo(f"[yolo_debug_ros] DETECT helicopter conf={event['conf']:.2f} bbox={event['bbox']}")


if __name__ == "__main__":
    YoloDebugROS()
    rospy.spin()

