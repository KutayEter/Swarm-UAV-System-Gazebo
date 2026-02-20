#!/bin/bash

# ROS Ana sunucusunun adresi
export ROS_MASTER_URI=http://localhost:11311

# SENİN BELİRTTİĞİN YENİ DOSYA YOLU
SCRIPT_DIR="/home/kutay/catkin_ws/src/kutay_swarm/scripts"

echo "=== 1. TEMİZLİK YAPILIYOR ==="
killall -9 roscore 2>/dev/null
killall -9 gzserver 2>/dev/null
killall -9 gzclient 2>/dev/null
killall -9 python 2>/dev/null
killall -9 python3 2>/dev/null
killall -9 sim_vehicle.py 2>/dev/null
killall -9 rqt_image_view 2>/dev/null

# Scriptlerin çalıştırılabilir olduğundan emin olalım
chmod +x "$SCRIPT_DIR"/*.py

sleep 3

echo "=== 2. ROSCORE BAŞLATILIYOR ==="
gnome-terminal --title="ROSCORE" -- bash -c "source /opt/ros/noetic/setup.bash; roscore; exec bash"

sleep 5

echo "=== 3. GAZEBO (ROS PLUGIN İLE) ==="
# Dünya dosyanın yeri (Burası hala eski yerindeyse elleme, yoksa burayı da güncelle)
gnome-terminal --title="GAZEBO" -- bash -c "source /opt/ros/noetic/setup.bash; gazebo --verbose /home/kutay/worlds/kutay_runway_swarm_base.world -s libgazebo_ros_api_plugin.so -s libgazebo_ros_factory.so; exec bash"

sleep 8

echo "=== 4. SITL SİMÜLASYONU (6 DRONE) ==="
# SITL başlatıcı genelde masaüstünde durur, oradan çağırıyoruz
gnome-terminal --title="SITL_CLUSTER" -- bash -c "cd ~/Masaüstü/SÜRÜ\ İHA/; chmod +x start_sitl_6.sh; ./start_sitl_6.sh; exec bash"

echo " "
echo "⏳⏳⏳ ARDUPILOT EKF ISINIYOR... (100 SANİYE) ⏳⏳⏳"
for i in {100..1}; do
    echo -ne "Kalan Sure: $i saniye \r"
    sleep 1
done
echo " "
echo "✅ SİSTEMLER ATEŞLENİYOR..."

echo "=== 5. KAMERA İZLEME (RQT) ==="
gnome-terminal --title="KAMERA" -- bash -c "source /opt/ros/noetic/setup.bash; rqt_image_view; exec bash"

sleep 3

echo "=== 6. YOLO WORKER (AI) ==="
# Sanal ortamı aktif et, numpy düzelt ve scripti YENİ YOLUNDAN çalıştır
gnome-terminal --title="YOLO_WORKER" -- bash -c "source ~/yolov5-env/bin/activate; pip install 'numpy<2'; python3 \"$SCRIPT_DIR/yolo_worker.py\"; exec bash"

sleep 5

echo "=== 7. DUAL CAM DETECTOR ==="
gnome-terminal --title="DETECTOR" -- bash -c "source /opt/ros/noetic/setup.bash; python3 \"$SCRIPT_DIR/dual_cam_detector_ros.py\"; exec bash"

sleep 3

echo "=== 8. SÜRÜ KOMUTANI (ORCHESTRATOR) ==="
gnome-terminal --title="KOMUTAN" -- bash -c "source /opt/ros/noetic/setup.bash; python3 \"$SCRIPT_DIR/swarm_orchestrator.py\"; exec bash"

sleep 5

echo "=== 9. DRONE PİLOTLARI (AGENTS) ==="
# Lider
gnome-terminal --title="LIDER" -- bash -c "source /opt/ros/noetic/setup.bash; python3 \"$SCRIPT_DIR/drone_agent.py\" _drone_name:=iris_demo _mavlink_uri:=udp:127.0.0.1:14550; exec bash"

sleep 2

# Takipçiler
gnome-terminal --title="IRIS2" -- bash -c "source /opt/ros/noetic/setup.bash; python3 \"$SCRIPT_DIR/drone_agent.py\" _drone_name:=iris2 _mavlink_uri:=udp:127.0.0.1:14560; exec bash"
gnome-terminal --title="IRIS3" -- bash -c "source /opt/ros/noetic/setup.bash; python3 \"$SCRIPT_DIR/drone_agent.py\" _drone_name:=iris3 _mavlink_uri:=udp:127.0.0.1:14570; exec bash"
gnome-terminal --title="IRIS4" -- bash -c "source /opt/ros/noetic/setup.bash; python3 \"$SCRIPT_DIR/drone_agent.py\" _drone_name:=iris4 _mavlink_uri:=udp:127.0.0.1:14580; exec bash"
gnome-terminal --title="IRIS5" -- bash -c "source /opt/ros/noetic/setup.bash; python3 \"$SCRIPT_DIR/drone_agent.py\" _drone_name:=iris5 _mavlink_uri:=udp:127.0.0.1:14590; exec bash"
gnome-terminal --title="IRIS6" -- bash -c "source /opt/ros/noetic/setup.bash; python3 \"$SCRIPT_DIR/drone_agent.py\" _drone_name:=iris6 _mavlink_uri:=udp:127.0.0.1:14600; exec bash"

echo "=== BAŞLATMA TAMAMLANDI ==="
