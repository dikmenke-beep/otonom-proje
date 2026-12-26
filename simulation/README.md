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

Gereken: ROS 2 Jazzy, Gazebo (gz sim), `turtlebot3_gazebo`, `nav2_bringup`, `slam_toolbox`.
