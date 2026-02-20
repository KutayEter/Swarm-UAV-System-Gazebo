
import json
import time
import threading

import rospy
from std_msgs.msg import String
from pymavlink import mavutil


class DroneAgent:
    def __init__(self):
        rospy.init_node("drone_agent", anonymous=True)

        self.drone_name = rospy.get_param("~drone_name", "iris2")
        self.mavlink_uri = rospy.get_param("~mavlink_uri", "udp:127.0.0.1:14560")
        self.takeoff_alt = float(rospy.get_param("~takeoff_alt", 15.0))

        self.gps_wait_timeout = float(rospy.get_param("~gps_wait_timeout", 20.0))
        self.arm_timeout = float(rospy.get_param("~arm_timeout", 30.0))

        self.goto_rate_hz = float(rospy.get_param("~goto_rate_hz", 10.0))
        self.land_reach_tol_m = float(rospy.get_param("~land_reach_tol_m", 15.0))
        self.land_trigger_alt_m = float(rospy.get_param("~land_trigger_alt_m", 3.0))

        self.status_pub = rospy.Publisher("/swarm/status", String, queue_size=20)
        self.cmd_sub = rospy.Subscriber("/swarm/command", String, self.on_cmd, queue_size=50)

        self.master = None
        self.ready = False

        self.mode = "IDLE"        # IDLE | NAVIGATE | LANDING | HOLD
        self.target_gps = None    # (lat,lon,alt)
        self.land_target = None   # (lat,lon,approach_alt, hold_after)

        self.lat = 0
        self.lon = 0
        self.alt = 0.0

        threading.Thread(target=self.mavlink_loop, daemon=True).start()

        self.nav_timer = rospy.Timer(rospy.Duration(1.0 / max(self.goto_rate_hz, 1.0)), self.nav_tick)
        self.status_timer = rospy.Timer(rospy.Duration(1.0), self.status_tick)

        rospy.loginfo(f"[{self.drone_name}] AJAN BASLATILDI | uri={self.mavlink_uri}")
        rospy.spin()

    def mavlink_loop(self):
        self._connect()
        self._request_message_interval(mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5.0)
        self._wait_position(timeout_s=self.gps_wait_timeout)
        self._set_mode_guided()

        if not self._arm(timeout_s=self.arm_timeout):
            rospy.logerr(f"[{self.drone_name}] ARM BASARISIZ -> cikiyorum.")
            return

        self._takeoff(self.takeoff_alt)
        self.ready = True
        rospy.loginfo(f"[{self.drone_name}] READY (havada).")

        while not rospy.is_shutdown():
            try:
                msg = self.master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=0.2)
                if msg:
                    self.lat = msg.lat
                    self.lon = msg.lon
                    self.alt = msg.relative_alt / 1000.0
            except Exception:
                time.sleep(0.1)

            time.sleep(0.01)

    def _connect(self):
        while not rospy.is_shutdown():
            try:
                self.master = mavutil.mavlink_connection(self.mavlink_uri, autoreconnect=True)
                hb = self.master.wait_heartbeat(timeout=10)
                sysid = hb.get_srcSystem()
                compid = hb.get_srcComponent()
                self.master.target_system = sysid
                self.master.target_component = compid
                rospy.loginfo(f"[{self.drone_name}] Baglandi! sysid={sysid} compid={compid} uri={self.mavlink_uri}")
                return
            except Exception as e:
                rospy.logwarn(f"[{self.drone_name}] Baglanamadi ({self.mavlink_uri}): {e}")
                time.sleep(1)

    def _request_message_interval(self, msg_id: int, hz: float):
        try:
            interval_us = int(1_000_000 / max(hz, 0.1))
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                interval_us,
                0, 0, 0, 0, 0
            )
        except Exception as e:
            rospy.logwarn(f"[{self.drone_name}] MSG_INTERVAL ayarlanamadi: {e}")

    def _wait_position(self, timeout_s: float):
        t0 = time.time()
        while not rospy.is_shutdown() and (time.time() - t0) < timeout_s:
            try:
                msg = self.master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=1)
                if msg:
                    self.lat = msg.lat
                    self.lon = msg.lon
                    self.alt = msg.relative_alt / 1000.0
                    if self.lat != 0 and self.lon != 0:
                        return
            except Exception:
                pass
        rospy.logwarn(f"[{self.drone_name}] Konum gelmedi (timeout). Devam ediyorum.")

    def _set_mode_guided(self):
        for _ in range(25):
            if rospy.is_shutdown():
                return
            try:
                self.master.set_mode_apm("GUIDED")
            except Exception:
                pass
            try:
                self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            except Exception:
                pass
            if self.master.flightmode == "GUIDED":
                return
            time.sleep(0.2)

    def _arm(self, timeout_s: float) -> bool:
        t0 = time.time()
        while not rospy.is_shutdown() and (time.time() - t0) < timeout_s:
            try:
                self.master.arducopter_arm()
            except Exception:
                pass

            st = None
            try:
                st = self.master.recv_match(type="STATUSTEXT", blocking=False)
            except Exception:
                st = None

            if st:
                txt = st.text.decode(errors="ignore") if isinstance(st.text, (bytes, bytearray)) else str(st.text)
                if ("PreArm" in txt) or ("EKF" in txt) or ("GPS" in txt):
                    rospy.logwarn(f"[{self.drone_name}] {txt}")

            try:
                if self.master.motors_armed():
                    return True
            except Exception:
                pass

            time.sleep(0.3)

        return False

    def _takeoff(self, alt_m: float):
        time.sleep(1)
        for _ in range(10):
            try:
                self.master.mav.command_long_send(
                    self.master.target_system,
                    self.master.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    0, 0, 0, 0, 0, 0, 0, alt_m
                )
            except Exception:
                pass
            time.sleep(0.3)

    def on_cmd(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get("drone") != self.drone_name:
                return

            rospy.loginfo(f"[{self.drone_name}] CMD ALINDI: type={data.get('type')} alt={data.get('alt','-')}")

            cmd_type = data.get("type")

            if cmd_type == "GOTO":
                self.mode = "NAVIGATE"
                self.target_gps = (
                    float(data.get("lat")),
                    float(data.get("lon")),
                    float(data.get("alt", self.takeoff_alt)),
                )
                self.land_target = None

            elif cmd_type == "LAND_NEAR":
                lat = float(data.get("lat"))
                lon = float(data.get("lon"))
                approach_alt = float(data.get("alt", self.takeoff_alt))
                hold_after = bool(data.get("hold_after", True))
                self.land_target = (lat, lon, approach_alt, hold_after)
                self.target_gps = (lat, lon, approach_alt)
                self.mode = "LANDING"

            elif cmd_type == "HOLD":
                self.mode = "HOLD"
                self.target_gps = None
                self.land_target = None

        except Exception:
            pass

    def nav_tick(self, _event):
        if not self.ready or self.master is None:
            return

        if self.mode == "NAVIGATE" and self.target_gps:
            self.goto_location(*self.target_gps)

        elif self.mode == "LANDING" and self.land_target:
            lat, lon, approach_alt, hold_after = self.land_target

            if self._is_near(lat, lon, self.land_reach_tol_m):
                rospy.loginfo(f"[{self.drone_name}] Hedefe yakin, LAND baslatiliyor!")
                self._land_here(lat, lon)
                self.mode = "HOLD"
                self.target_gps = None
                self.land_target = None
            else:
                self.goto_location(lat, lon, approach_alt)

        elif self.mode == "HOLD":
            pass

    def status_tick(self, _event):
        if not self.ready:
            return
        state_msg = "READY" if self.mode in ("IDLE", "HOLD") else "BUSY"
        msg = json.dumps({
            "drone": self.drone_name,
            "state": state_msg,
            "role": self.mode,
            "lat": (self.lat / 1e7) if self.lat else 0.0,
            "lon": (self.lon / 1e7) if self.lon else 0.0,
            "alt": float(self.alt),
            "mode": self.master.flightmode if self.master else "N/A",
            "uri": self.mavlink_uri
        })
        self.status_pub.publish(String(data=msg))

    def _is_near(self, lat, lon, tol_m: float) -> bool:
        if not self.lat or not self.lon:
            return False
        cur_lat = self.lat / 1e7
        cur_lon = self.lon / 1e7
        dlat = (lat - cur_lat) * 111132.0
        dlon = (lon - cur_lon) * 111132.0
        return (dlat * dlat + dlon * dlon) ** 0.5 <= tol_m

    def _land_here(self, lat, lon):
        rospy.logwarn(f"[{self.drone_name}] LAND BASLATILIYOR lat={lat:.7f} lon={lon:.7f}")
        for _ in range(5):
            try:
                self.master.set_mode_apm("LAND")
            except Exception:
                pass
            time.sleep(0.2)

        try:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0,
                0, 0, 0, 0,
                int(lat * 1e7), int(lon * 1e7), 0
            )
        except Exception:
            pass

    def goto_location(self, lat, lon, alt):
        type_mask = 3576  # position only
        try:
            self.master.mav.set_position_target_global_int_send(
                0,
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                type_mask,
                int(lat * 1e7),
                int(lon * 1e7),
                float(alt),
                0, 0, 0,
                0, 0, 0,
                0, 0
            )
        except Exception as e:
            rospy.logwarn(f"[{self.drone_name}] goto_location hatasi: {e}")


if __name__ == "__main__":
    DroneAgent()

