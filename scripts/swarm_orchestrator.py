"""
Suru Orkestratoru v4
====================
1) Tum droneler havalanir
2) V formasyonuna gecer (lider en onde)
3) Lawnmower tarama - suru V'de birlikte gider
4) Lider helikopter tespit ederse 1 follower atar
5) Atanan follower helikopterin GERCEK koordinatlarina inis yapar
6) Kalan suru taramaya devam eder
7) Sadece lider kalana kadar tekrar

KOORDINAT DUZELTMESI:
  Gazebo X = Kuzey (latitude yonu)
  Gazebo Y = Bati  (negatif longitude yonu)
  GPS donusumu lider referans noktasi ile yapilir (dogrulanmis)
"""

import json
import math
import time

import rospy
from std_msgs.msg import String
from gazebo_msgs.msg import ModelStates


class SwarmOrchestrator:

    def __init__(self):
        rospy.init_node("swarm_orchestrator", anonymous=False)

        self.leader = rospy.get_param("~leader", "iris_demo")
        self.all_followers = rospy.get_param("~followers",
                                             ["iris2", "iris3", "iris4", "iris5", "iris6"])
        self.helis = rospy.get_param("~helis",
                                      ["h1", "h2", "h3", "h4", "h5", "h6"])

        self.x_min = float(rospy.get_param("~x_min", -100.0))
        self.x_max = float(rospy.get_param("~x_max", 400.0))
        self.y_min = float(rospy.get_param("~y_min", -250.0))
        self.y_max = float(rospy.get_param("~y_max", 250.0))
        self.strip = float(rospy.get_param("~strip", 50.0))

        self.scan_alt = float(rospy.get_param("~scan_alt", 15.0))
        self.form_alt = float(rospy.get_param("~form_alt", 15.0))

        self.approach_alt = float(rospy.get_param("~approach_alt", 12.0))
        self.approach_timeout = float(rospy.get_param("~approach_timeout", 30.0))
        self.approach_dist_ok = float(rospy.get_param("~approach_dist_ok", 15.0))
        self.pick_radius_m = float(rospy.get_param("~pick_radius_m", 600.0))

        self.assign_cooldown = float(rospy.get_param("~assign_cooldown", 8.0))
        self.last_assign_t = 0.0

        self.origin_lat = float(rospy.get_param("~origin_lat", -35.363261))
        self.origin_lon = float(rospy.get_param("~origin_lon", 149.165230))

        self.wp_hold_sec = float(rospy.get_param("~wp_hold_sec", 8.0))
        self.wp_advance_dist = float(rospy.get_param("~wp_advance_dist", 20.0))

        self.pos = {}               # Gazebo model -> (x,y,z)
        self.drone_status = {}      # drone -> dict from /swarm/status

        self.active_followers = list(self.all_followers)
        self.free_helis = set(self.helis)

        self.assign = {}

        self.wps = self._make_lawnmower()
        self.wp_i = 0
        self.last_wp_switch = time.time()

        self.last_form_pub = 0.0
        self.form_update_sec = float(rospy.get_param("~form_update_sec", 1.5))

        self.cmd_pub = rospy.Publisher("/swarm/command", String, queue_size=200)
        rospy.Subscriber("/gazebo/model_states", ModelStates,
                         self.on_model_states, queue_size=1)
        rospy.Subscriber("/swarm/detection_event", String,
                         self.on_detection, queue_size=50)
        rospy.Subscriber("/swarm/status", String,
                         self.on_status, queue_size=50)

        rospy.Timer(rospy.Duration(0.5), self.loop)

        rospy.logwarn("=" * 60)
        rospy.logwarn("[ORCH] v4 HAZIR — koordinat duzeltmesi aktif")
        rospy.logwarn("[ORCH] leader=%s  followers=%s", self.leader, self.all_followers)
        rospy.logwarn("[ORCH] helis=%s", list(self.free_helis))
        rospy.logwarn("[ORCH] WP=%d  alan=%.0f x %.0f m", len(self.wps),
                      self.x_max - self.x_min, self.y_max - self.y_min)
        rospy.logwarn("=" * 60)


    def on_model_states(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            self.pos[name] = (pose.position.x, pose.position.y, pose.position.z)

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
            d = data.get("drone")
            if d:
                self.drone_status[d] = data
        except Exception:
            pass


    def _xy(self, name):
        p = self.pos.get(name)
        if p:
            return p[0], p[1]
        return None

    def _wp_to_gps(self, x, y):
        """WP koordinati (Gazebo) -> GPS. Leader tarama icin."""
        lat = self.origin_lat + (y / 111132.0)
        lon = self.origin_lon + (x / (111132.0 * math.cos(math.radians(self.origin_lat))))
        return lat, lon

    def _gaz_to_gps(self, gaz_x, gaz_y):
        """
        Gazebo (x,y) -> GPS. Lider referans noktasi ile.
        Dogrulanmis eksen eslesmesi:
          Gazebo X ~ Kuzey (lat)
          Gazebo Y ~ Bati  (neg lon)
        """
        ref = self._xy(self.leader)
        st = self.drone_status.get(self.leader, {})
        rlat = float(st.get("lat", 0))
        rlon = float(st.get("lon", 0))

        if not ref or rlat == 0 or rlon == 0:
            rospy.logwarn_throttle(5.0, "[ORCH] Lider GPS yok, fallback _wp_to_gps")
            return self._wp_to_gps(gaz_x, gaz_y)

        dx = gaz_x - ref[0]
        dy = gaz_y - ref[1]

        lat = rlat + (dx / 111132.0)
        lon = rlon - (dy / (111132.0 * math.cos(math.radians(rlat))))
        return lat, lon


    def _send_goto_gps(self, drone, lat, lon, alt):
        cmd = {"type": "GOTO", "drone": drone, "lat": lat, "lon": lon, "alt": alt}
        self.cmd_pub.publish(String(data=json.dumps(cmd)))

    def _send_leader_wp(self, x, y, alt):
        """Leader WP navigasyonu (eski formul, self-consistent)."""
        lat, lon = self._wp_to_gps(x, y)
        self._send_goto_gps(self.leader, lat, lon, alt)

    def _send_land_near_gps(self, drone, lat, lon, alt):
        cmd = {
            "type": "LAND_NEAR", "drone": drone,
            "lat": lat, "lon": lon, "alt": alt, "hold_after": True,
        }
        rospy.logwarn("[ORCH] LAND_NEAR %s -> (%.7f, %.7f, %.1fm)", drone, lat, lon, alt)
        self.cmd_pub.publish(String(data=json.dumps(cmd)))


    def on_detection(self, msg):
        try:
            data = json.loads(msg.data)
        except Exception:
            return

        if data.get("target_name") != "helicopter":
            return
        conf = float(data.get("conf", 0.0))
        if conf < 0.30:
            return

        now = time.time()
        if (now - self.last_assign_t) < self.assign_cooldown:
            return
        if not self.active_followers:
            rospy.logwarn_throttle(15.0, "[ORCH] Tum followerlar atandi, sadece lider kaldi!")
            return
        if not self.free_helis:
            return

        lxy = self._xy(self.leader)
        if not lxy:
            return

        best_h = None
        best_d = 1e9
        for h in list(self.free_helis):
            hxy = self._xy(h)
            if not hxy:
                continue
            d = math.hypot(lxy[0] - hxy[0], lxy[1] - hxy[1])
            if d < best_d:
                best_d = d
                best_h = h

        if best_h is None or best_d > self.pick_radius_m:
            return

        heli_gaz = self._xy(best_h)
        heli_lat, heli_lon = self._gaz_to_gps(heli_gaz[0], heli_gaz[1])

        escort = self.active_followers.pop(0)
        self.free_helis.discard(best_h)

        self.assign[best_h] = {
            "drone": escort,
            "phase": 0,
            "t": now,
            "land_sent": False,
            "heli_lat": heli_lat,
            "heli_lon": heli_lon,
            "heli_name": best_h,
        }
        self.last_assign_t = now

        rospy.logwarn("=" * 55)
        rospy.logwarn("[ORCH] ESCORT ATANDI: %s -> %s", escort, best_h)
        rospy.logwarn("[ORCH]   conf=%.2f  gaz_dist=%.1fm", conf, best_d)
        rospy.logwarn("[ORCH]   heli GPS=(%.7f, %.7f)", heli_lat, heli_lon)
        rospy.logwarn("[ORCH]   heli Gaz=(%.1f, %.1f)", heli_gaz[0], heli_gaz[1])
        rospy.logwarn("[ORCH]   kalan follower: %s", self.active_followers)
        rospy.logwarn("=" * 55)


    def loop(self, _evt):
        now = time.time()

        leader_st = self.drone_status.get(self.leader, {})
        llat = float(leader_st.get("lat", 0))
        llon = float(leader_st.get("lon", 0))
        if llat == 0 or llon == 0:
            return  # henuz GPS yok

        leader_gaz = self._xy(self.leader)
        if not leader_gaz:
            return

        if self.wps:
            tx, ty, ta = self.wps[self.wp_i]

            dist_wp = math.hypot(leader_gaz[0] - tx, leader_gaz[1] - ty) if leader_gaz else 999
            elapsed_wp = now - self.last_wp_switch

            if elapsed_wp > self.wp_hold_sec:
                if dist_wp < self.wp_advance_dist or elapsed_wp > self.wp_hold_sec * 4:
                    old = self.wp_i
                    self.wp_i = (self.wp_i + 1) % len(self.wps)
                    self.last_wp_switch = now
                    ntx, nty, _ = self.wps[self.wp_i]
                    rospy.loginfo("[ORCH] WP %d->%d  hedef=(%.0f,%.0f)", old, self.wp_i, ntx, nty)

            tx, ty, ta = self.wps[self.wp_i]
            self._send_leader_wp(tx, ty, ta)

            if (now - self.last_form_pub) >= self.form_update_sec:
                self.last_form_pub = now

                wp_lat, wp_lon = self._wp_to_gps(tx, ty)
                dlat_m = (wp_lat - llat) * 111132.0
                dlon_m = (wp_lon - llon) * 111132.0 * math.cos(math.radians(llat))
                dist_h = math.hypot(dlat_m, dlon_m)

                if dist_h > 2.0:
                    heading = math.atan2(dlon_m, dlat_m)
                else:
                    heading = 0.0  # cok yakinsa kuzey varsay

                cos_h = math.cos(heading)
                sin_h = math.sin(heading)

                v_slots = [
                    (-20,  12),   # arka-sag yakin
                    (-20, -12),   # arka-sol yakin
                    (-35,  22),   # arka-sag uzak
                    (-35, -22),   # arka-sol uzak
                    (-50,   0),   # arka-orta
                ]

                assigned_set = {st["drone"] for st in self.assign.values()}

                slot_i = 0
                for drone in self.all_followers:
                    if drone in assigned_set:
                        continue
                    if drone not in self.active_followers:
                        continue

                    if slot_i < len(v_slots):
                        fwd, right = v_slots[slot_i]
                    else:
                        fwd = -20 - slot_i * 10
                        right = 10 if slot_i % 2 == 0 else -10
                    slot_i += 1

                    north_off = fwd * cos_h - right * sin_h
                    east_off  = fwd * sin_h + right * cos_h

                    flat = llat + north_off / 111132.0
                    flon = llon + east_off / (111132.0 * math.cos(math.radians(llat)))

                    self._send_goto_gps(drone, flat, flon, self.form_alt)

        for heli, st in list(self.assign.items()):
            drone = st["drone"]
            phase = st["phase"]
            elapsed = now - st["t"]

            hxy = self._xy(heli)
            if hxy:
                new_lat, new_lon = self._gaz_to_gps(hxy[0], hxy[1])
                st["heli_lat"] = new_lat
                st["heli_lon"] = new_lon

            h_lat = st["heli_lat"]
            h_lon = st["heli_lon"]

            if phase == 0:
                self._send_goto_gps(drone, h_lat, h_lon, self.approach_alt)

                dxy = self._xy(drone)
                close = False
                if dxy and hxy:
                    dist = math.hypot(dxy[0] - hxy[0], dxy[1] - hxy[1])
                    close = dist < self.approach_dist_ok
                    if int(elapsed) % 4 == 0 and elapsed > 1:
                        rospy.loginfo("[ORCH] %s->%s yaklasma dist=%.1fm", drone, heli, dist)

                if close or elapsed > self.approach_timeout:
                    st["phase"] = 1
                    st["t"] = now
                    rospy.logwarn("[ORCH] %s -> INIS ASAMASI heli=%s", drone, heli)

            elif phase == 1:
                if not st["land_sent"]:
                    self._send_land_near_gps(drone, h_lat, h_lon, self.approach_alt)
                    st["land_sent"] = True

                ds = self.drone_status.get(drone, {})
                dalt = float(ds.get("alt", 999))
                dmode = str(ds.get("mode", ""))

                if dmode == "LAND" or dalt < 1.0:
                    st["phase"] = 2
                    st["t"] = now
                    rospy.logwarn("[ORCH] %s INDI! heli=%s alt=%.1fm", drone, heli, dalt)
                elif elapsed > 90.0:
                    st["phase"] = 2
                    st["t"] = now
                    rospy.logwarn("[ORCH] %s inis timeout heli=%s", drone, heli)



    def _make_lawnmower(self):
        wps = []
        y = self.y_min
        direction = 1
        while y <= self.y_max + 1e-6:
            if direction == 1:
                wps.append((self.x_min, y, self.scan_alt))
                wps.append((self.x_max, y, self.scan_alt))
            else:
                wps.append((self.x_max, y, self.scan_alt))
                wps.append((self.x_min, y, self.scan_alt))
            y += self.strip
            direction *= -1
        return wps


if __name__ == "__main__":
    SwarmOrchestrator()
    rospy.spin()
