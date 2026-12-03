# Codeübersicht des gemeinsamen Tests

Die Links führen zum gepflegten Code dieser Arbeitskopie. Für die unveränderliche
Codeversion pc-test-2026-10-27 siehe den ZIP-/Commit-Link in README.md.

| Baustein | Quellcode | Aufgabe |
|---|---|---|
| Gemeinsamer Start | [team_pc.launch.py](../../src/student1/project_bringup/launch/team_pc.launch.py) | Normaler UR5e-Hardware-Pick-and-Place mit Dashboard; optionaler Mock-Backend-Modus für Integrationstests |
| Erkennung | [detector_node.py](../../src/student2/cube_detection/cube_detection/detector_node.py) | YOLO auf Kamera/Bilddatei, ROS-Bilder und 2D-Boxen; Kalibrierung erzeugt PickTargets |
| Erkennungsstart | [cube_detection.launch.py](../../src/student2/cube_detection/launch/cube_detection.launch.py) | Modellpfad, Kamera, Bilddatei und Anzeige als Parameter |
| Team-Modell | [cube_detector_best.pt](../../src/student2/cube_detector_best.pt) | Bestehende, unveränderte YOLO-Gewichte von Student 2 |
| State Machine | [state_machine_node.py](../../src/student3/project_control/state_machine_node.py) | Suche, Bewegungs-/Greiferablauf, Zeitlimits und Status |
| Zustandslogik | [states.py](../../src/student3/project_control/states.py) | Zustände und erlaubte Übergänge |
| Dashboard | [dashboard_node.py](../../src/student3/project_control/dashboard_node.py) | START, STOP, RESET und Statusanzeige |
| Normaler Bewegungsadapter | [robot_motion_node.py](../../src/student4/project_motion/project_motion/robot_motion_node.py) | Verbindet Zustandsmaschine und reale UR5e-/Greifer-Actions; Mock-Backend bleibt für Integrationstests verfügbar |
| Neuer PC-Test | [pc_integration_smoke.py](../../tests/pc_integration_smoke.py) | Modell-/ROS-Prüfung, kontrollierte Erkennungen, vollständige Zyklen und Fehlerfälle |
| Bisheriger typisierter Test | [integration_smoke.py](../../tests/integration_smoke.py) | Separater Mock-Test mit Greifzielen und Actions |
| Vision-Einrichtung | [setup_vision.sh](../../scripts/setup_vision.sh) | Eigene Python-Umgebung und getestete Bibliotheksversionen |
| Python-Versionen | [requirements-vision.txt](../../requirements-vision.txt) | Vision-Abhängigkeiten |

## Herkunft der Beiträge

- Student 2: Modell und ursprünglicher ROS-Erkennungs-Node.
- Student 3: State Machine, Dashboard und Mock-Roboter.
- Philipp / gemeinsame Integration: Startkonfiguration, Bilddatei-Modus, Modellinstallation,
  ROS-Bild-/Boxausgaben, abschaltbare Mock-Erkennung, Tests und Dokumentation.

Die bestehenden Modellgewichte und die Zustandsübergänge wurden beibehalten.
Die genaue Änderung ist im [Pull Request #2](https://github.com/philippsuss1234/robotik-ros2/pull/2) sichtbar.
