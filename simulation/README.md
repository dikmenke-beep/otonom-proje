# Simülasyon (Gazebo + TurtleBot3 + Nav2)

Gerçek robottan önce navigasyon zincirini (SLAM + Nav2 + davranış ağacı) Gazebo'da TurtleBot3 Burger ile denedik.

| Klasör / dosya | Ne var |
|---|---|
| `dynamic_v2/` | **Son sürüm dinamik engel demosu.** Hareket eden sütunlar (3, 4, 7) olan dünya, Nav2 ayarları, yeniden planlama BT'si, görev betiği. `./run.sh` (hareketli), `./run.sh --static` (sabit), `./run.sh --nogui` |
| `navigation_diagnostics/phase15j/` | Statik dünyada çok hedefli görev (final demo); `start_final_demo.sh` ile çalışır |
| `navigation_diagnostics/dynamic_demo/` | Dinamik engel çalışmasının ara aşamaları (phase4a … phase4e20) ve kanıt raporları |
| `navigation_diagnostics/phase8*/`, `phase9*/` | Erken navigasyon testleri, ölçüm ve analiz betikleri |
| `tb3_nav2_trial/` | İlk TurtleBot3 + Nav2 denemesi |
| `slam_config.yaml`, `turtlebot3_world_optimized.launch.py` | SLAM ayarı ve dünya launch dosyası |
| `run_mock.py` | Donanımsız motor köprüsü denemesi |

## Kurulum ve çalıştırma

Ubuntu 24.04 + ROS 2 Jazzy kurulu bir makinede:

```bash
git clone https://github.com/dikmenke-beep/otonom-proje.git
cd otonom-proje/simulation
bash kurulum.sh                 # apt paketleri + gereken dosyaları ev klasörüne kopyalar
source /opt/ros/jazzy/setup.bash
./dynamic_v2/run.sh             # hareketli sütunlar
./dynamic_v2/run.sh --static    # sabit sütunlar (karşılaştırma)
```

`kurulum.sh` şunları kurar: `turtlebot3_gazebo`, `ros_gz` (Gazebo Harmonic), `navigation2`, `nav2_bringup`,
`slam_toolbox`, `rviz2`, ayrıca analiz betikleri için `numpy`, `scipy`, `protobuf`, `gz-transport` Python bağları.
Demo betikleri `~/slam_config.yaml` ve `~/navigation_diagnostics/phase15j/mission.py` yollarını beklediği için
bunları da ev klasörüne kopyalar (var olan dosyaların üzerine yazmaz).

**Not:** `phase15j/run.py` ve `start_final_demo.sh` geliştirme sırasındaki doğrulama kapılarını
(`project.sha256`, `offline-passed.ready`, `phase14c/offline-checks.txt`) arıyor; bunlar depoda yok, bu yüzden
o iki betik olduğu gibi çalışmaz. Çalıştırılacak demo `dynamic_v2/run.sh`'tir; `phase*` klasörleri ara aşamaların
kodu ve kanıt raporları olarak arşivdedir.
