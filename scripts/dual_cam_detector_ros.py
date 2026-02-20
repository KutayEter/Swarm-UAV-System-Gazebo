
import json
import time
import zmq
import cv2
import rospy
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class DualCamDetectorROS:
    """
    - /webcam/image_raw ve /down_cam/image_raw dinler
    - frame'i yolo_worker'a (ZMQ) yollar
    - tespit varsa /swarm/detection_event basar
    """

    def __init__(self):
        rospy.init_node("dual_cam_detector_ros", anonymous=False)

        self.webcam_topic = rospy.get_param("~webcam_topic", "/webcam/image_raw")
        self.downcam_topic = rospy.get_param("~downcam_topic", "/down_cam/image_raw")

        self.confirm_n = int(rospy.get_param("~confirm_n", 1))
        self.min_conf = float(rospy.get_param("~min_conf", 0.20))
        self.zmq_addr = rospy.get_param("~zmq_addr", "tcp://127.0.0.1:5555")

        self.bridge = CvBridge()
        self.last_web = None
        self.last_down = None

        self.hit_count = 0
        self.last_pub_t = 0.0

        self.event_pub = rospy.Publisher("/swarm/detection_event", String, queue_size=50)

        rospy.Subscriber(self.webcam_topic, Image, self.on_web, queue_size=1, buff_size=2**24)
        rospy.Subscriber(self.downcam_topic, Image, self.on_down, queue_size=1, buff_size=2**24)

        self.ctx = zmq.Context()
        self.sock = self.ctx.socket(zmq.REQ)
        self.sock.connect(self.zmq_addr)

        rospy.loginfo(f"[dual_cam_detector_ros] ZMQ connect: {self.zmq_addr}")
        rospy.loginfo(f"[dual_cam_detector_ros] topics: {self.webcam_topic} + {self.downcam_topic}")
        rospy.loginfo(f"[dual_cam_detector_ros] confirm_n={self.confirm_n} min_conf={self.min_conf}")

        rospy.Timer(rospy.Duration(0.1), self.tick)  # 10 Hz
        rospy.spin()

    def on_web(self, msg):
        self.last_web = msg

    def on_down(self, msg):
        self.last_down = msg

    def tick(self, _evt):
        msg = self.last_web or self.last_down
        if msg is None:
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return

        ok, jpg = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if not ok:
            return

        try:
            self.sock.send(jpg.tobytes())
            resp = self.sock.recv_json()
        except Exception as e:
            rospy.logwarn(f"[dual_cam_detector_ros] ZMQ error: {e}")
            return

        if not resp.get("ok", False):
            self.hit_count = 0
            return

        dets = resp.get("detections", [])
        if not dets:
            self.hit_count = 0
            return

        best = max(dets, key=lambda d: float(d.get("conf", 0.0)))
        conf = float(best.get("conf", 0.0))
        if conf < self.min_conf:
            self.hit_count = 0
            return

        self.hit_count += 1

        if self.hit_count >= self.confirm_n:
            now = time.time()
            if now - self.last_pub_t >= 0.5:  # cooldown
                event = {
                    "target_name": "helicopter",
                    "conf": conf,
                    "bbox": best.get("bbox", {}),
                    "stamp": now
                }
                self.event_pub.publish(String(data=json.dumps(event)))
                rospy.loginfo(f"[dual_cam_detector_ros] CONFIRMED helicopter conf={conf:.2f}")
                self.last_pub_t = now


if __name__ == "__main__":
    DualCamDetectorROS()

