Kutay Swarm UAV System

ROS + Gazebo + ArduPilot SITL + YOLO tabanlı sürü İHA simülasyon sistemi.

Bu proje, Gazebo ortamında çalışan çoklu İHA’ların (swarm) gerçek zamanlı görüntü işleme ile hedef tespiti yapmasını ve merkezi orkestrasyon sistemi ile koordine edilmesini sağlar.

Özellikler

Çoklu İHA simülasyonu (ArduPilot SITL)

ROS tabanlı haberleşme altyapısı

YOLO tabanlı gerçek zamanlı hedef tespiti

ZeroMQ ile ayrık inference worker mimarisi

Swarm Orchestrator ile merkezi görev kontrolü

Gazebo ModelStates entegrasyonu

Dual kamera destekli detection pipeline

Sistem Mimarisi

Gazebo → ROS Camera Topics → YOLO Worker → Detection Node → Swarm Orchestrator → Drone Agents

Sistem iki ana bölümden oluşur:

Görüntü işleme katmanı
Kamera verisi alınır, YOLO modeli ile hedef tespiti yapılır ve sonuçlar ROS topic’leri üzerinden yayınlanır.

Sürü kontrol katmanı
Swarm Orchestrator gelen tespit verilerine göre drone agent’lara komut üretir ve çoklu İHA koordinasyonu sağlar.

Proje Yapısı

kutay_swarm/

scripts/
ROS node’ları (drone_agent, swarm_orchestrator, yolo_worker vb.)

models/
heli_best.pt (YOLO model ağırlığı)

CMakeLists.txt

package.xml

requirements.txt

.gitignore

Gereksinimler

Sistem:

Ubuntu 20.04

ROS Noetic

Gazebo

ArduPilot SITL

Python Paketleri:

pip install -r requirements.txt

Kurulum

Bu paketi bir catkin workspace içine klonlayın:

cd ~/catkin_ws/src
git clone https://github.com/KULLANICI_ADIN/kutay_swarm.git

cd ..
catkin_make
source devel/setup.bash

Çalıştırma

roscore başlat:

roscore

ArduPilot SITL instance’larını başlat.

Gazebo simülasyon ortamını başlat.

Node’ları çalıştır:

rosrun kutay_swarm yolo_worker.py
rosrun kutay_swarm dual_cam_detector_ros.py
rosrun kutay_swarm swarm_orchestrator.py
rosrun kutay_swarm drone_agent.py

Model

Kullanılan model: heli_best.pt

YOLO tabanlı özel eğitilmiş hedef tespit modeli.
Model dosyası proje içinde models/ klasöründe yer almaktadır.

Kullanılan Teknolojiler

ROS (rospy)

Gazebo

ArduPilot SITL

PyMAVLink

PyTorch

OpenCV

ZeroMQ

Geliştirici

Kutay Eter
Management Information Systems Student
Autonomous Systems & AI Research

Not

Bu proje simülasyon ortamında geliştirilmiştir. Gerçek uçuş sistemlerinde kullanılmadan önce ek güvenlik ve test süreçlerinden geçirilmelidir.
