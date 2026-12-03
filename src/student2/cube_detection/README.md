# Cube Detection – ROS 2

Student 2s YOLO-Erkennung ist als ROS-2-Paket mit Kamera- und Bilddatei-Eingabe integriert.

- Gewichte: src/student2/cube_detector_best.pt; werden beim Build ins Paket installiert.
- Standardmodell über den Paketpfad; kein fest codierter Workspace-Name.
- Ohne GUI nutzbar; Vorschau optional mit show_image:=true.
- Ausgaben: camera/image_raw und vision/detections. Die Steuerung erhält nach der Kalibrierung
  typisierte PickTargetArray-Nachrichten.
- Erkennungen enthalten Pixelbox, Modellklasse, Konfidenz und den Zeitstempel des Eingabebilds.
- Kamera und Inference laufen derzeit in einem gemeinsamen Node; keine Roboteranbindung.
- Gespeicherte Bilder werden wiederholt als Testeingabe verarbeitet.

Einrichtung, Tests, Parameter und der gemeinsame Start mit Student 3:
[PC-Integration](../../../docs/PC_INTEGRATION.md).

Einzelstart nach Einrichtung und Build:

    source /opt/ros/jazzy/setup.bash
    source .venv/bin/activate
    source install/setup.bash
    ros2 launch cube_detection cube_detection.launch.py image_path:=/absoluter/pfad/bild.jpg

Der Einzelstart verwendet ohne zusätzliche Namespace-Zuweisung relative Topics direkt unter /.
Der gemeinsame Launch team_pc.launch.py weist /pc_demo zu.

Die PC-Prüfungen mit Leerbild und kontrollierten Resultaten belegen die Integration.
Erkennungsqualität und Kamerabetrieb auf dem Pi bleiben mit realen Würfeln zu testen.
