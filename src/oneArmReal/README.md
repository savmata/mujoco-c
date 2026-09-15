# Readme for anything interbotix arm related

## Known Problems

### Gazebo Classic Crash

When trying to launch the arm with a gazebo classic simulation (as intended by interbotix, see: <https://docs.trossenrobotics.com/interbotix_xsarms_docs/ros2_packages/simulation_configuration.html>)
the launch may fail. This is due to the gazebo setup not being sourced. If this happens, try this in your workspace: 

`. /usr/share/gazebo/setup.sh`

### Python Version mismatch

ROS2 galactic geochelone (the ros2 version required by the interbotix python-ros API) requires python version 3.8 (Source: <https://docs.ros.org/en/kilted/Releases/Release-Galactic-Geochelone.html#supported-platforms>). Currently no easy fix for this.

Problem aktuell: ROS2 galactic verlangt python 3.8. Interbotix ROS2 interface verlangt ROS2 galactic ODER humble (humble verlangt ubuntu linux 22.04. Humble hawksbill jedoch funktionert aber mit python 3.10.4 <https://docs.ros.org/en/kilted/Releases/Release-Humble-Hawksbill.html#supported-platforms> . Wechsel zu ubuntu 22.04 und ROS2 humble könnte aufwendig sein, möglicherweise neue fehler aufbringen, jedoch aber das python mismatch problem lösen, da ros2 humble und lingua franca mit python 3.10 laufen. Das würde theoretisch den workaround obsolet machen. Ubuntu auf dem jetson ist jedoch abhängig von dem jetpack(L4T r35.1 / JetPack 5.x). Kein einfaches upgrade, sondern ein kompletter reflash mit festplatten wipe -> aufwändig) (aktuell r35 -> r36.5.2 ,NVIDIA Jetson Linux 36.5.2 <https://developer.nvidia.com/embedded/jetson-linux-r3652>)

### TODO

- Visualisierung logik ebene wie die unterschiedlichen controller interagierren bzw. kontrollflussablauf visualisieren (LF Diagramme als baseline könnten hilfreich sein. Dazu friederikes RealRobots controller als vergleich nehmen.)
- Dazu noch eine visualisierung der cpu ausführungsebene

