import rospy
import json
import sys
from std_msgs.msg import String

"""
Publishes a fake detection to /swarm/detection_event for testing the orchestrator.
Usage: rosrun <pkg> publish_test_detection.py [conf]
If run standalone: python3 publish_test_detection.py 0.9
"""

def main():
    rospy.init_node('publish_test_detection', anonymous=True)
    pub = rospy.Publisher('/swarm/detection_event', String, queue_size=10)
    rospy.sleep(0.5)
    conf = 0.9
    if len(sys.argv) > 1:
        try:
            conf = float(sys.argv[1])
        except Exception:
            pass

    payload = {
        'target_name': 'helicopter',
        'conf': conf,
        'bbox': {'x1':0,'y1':0,'x2':10,'y2':10},
        'stamp': rospy.Time.now().to_sec()
    }
    rospy.loginfo(f"Publishing test detection: {payload}")
    pub.publish(String(data=json.dumps(payload)))

if __name__ == '__main__':
    main()
