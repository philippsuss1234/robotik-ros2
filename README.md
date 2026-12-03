# Robotikprojekt mit ROS 2 Jazzy

Gemeinsames Studienprojekt für vier Studenten: kameragestütztes Pick-and-Place mit einem UR5.
Dieses private Repository enthält Quellcode, Startskripte, Schnittstellen und Projektdokumentation.

## Präsentationsstand vom 25. November 2026

Der Quellcode entspricht dem letzten Commit auf dem Raspberry Pi vom 25. November, 18:02 Uhr (`0e9fdf7`). Der vollständige automatische Pick-and-Place-Zyklus am realen UR5e ist im Labor nicht gelungen. Die Ursache für den gesamten Ablauf ist offen.

- **Kamera und Ablaufsteuerung:** Die [Pi-Tests vom 2. November](docs/PI_TEST_2026-11-02.md) zeigen einen Durchlauf mit echtem Würfel bis `FINISHED` und einen Durchlauf ohne Würfel bis `E002`. Die [beiden Videos und Messdaten](docs/pi-demo-2026-11-02/) verwenden simulierte Bewegungs- und Greiferrückmeldungen.
- **Student 4:** [project_motion](src/student4/project_motion/) verwendet fünf farbige Referenzpunkte, um Bildpositionen auf Roboter-X/Y abzubilden, und enthält die MoveIt-Planung. [project_hardware](src/student4/project_hardware/) enthält die Adapter für UR5e und Robotiq 2F-85. Die [Folien von Student 4](docs/Student4_Praesentationsfolien.pptx) sind auf den 26. November datiert und ergänzen den Code vom Vortag.
- **Laborbefund:** Mehrere Starts am 25. November scheiterten zunächst an der fehlenden roboterspezifischen Kinematikdatei. Um 18:15 Uhr beendete das Kalibrierwerkzeug seinen Lauf erfolgreich. Die [Originaldatei vom Pi](docs/labor/ur5e/ur5e_kinematics.yaml) gehört zu diesem Laborarm. Der Hardware-Launch erwartet sie lokal unter `~/.config/robotik_ros2/ur5e_kinematics.yaml`. Sie beschreibt die Armkinematik. Die optische Kalibrierung der Tischplatte ist ein eigener Schritt.
- **Nachprüfung am 3. Dezember:** Auf dem Pi bestanden 50 Softwaretests aus `project_control`, `project_motion` und `project_hardware`. Dabei wurde kein Bewegungsauftrag an den Laborroboter gesendet.

## Aufgabenverteilung

| Zuständigkeit | Aufgaben | Pakete / Bereiche |
|---|---|---|
| Student 1 – Philipp | Linux/ROS, Git, Netzwerkvorbereitung, Kameraanbindung, Schnittstellen, Integration und Tests | `project_bringup`, `project_interfaces`, `scripts/`, `tests/`, `docs/` |
| Student 2 | Würfelerkennung und Modell | `cube_detection`; `project_vision` als eigener Mock |
| Student 3 | Ablaufsteuerung und Bedienoberfläche | `project_control` |
| Student 4 | Kalibrierung, Koordinatenumrechnung, Bewegung und Greifer | `project_motion` und `project_hardware` |

`cube_detection` liegt unter `src/student2/cube_detection/`, `project_control` unter
`src/student3/`. Die sieben ROS-Pakete bleiben gemeinsam unter `src/`; es gibt keine
zweite Quellcodekopie im Testordner.

## Kamera-Demo mit simuliertem Roboter starten

Der Team-Launch wählt standardmäßig echte Hardware. Für die Kamera-Demo mit simuliertem Arm und Greifer wird der Modus ausdrücklich gesetzt. Auf dem eingerichteten Pi im grafischen Ubuntu-Terminal:

```bash
cd ~/robotik_ws
export ROS_DOMAIN_ID=0
bash integration/pc-test/start_demo.sh use_hardware:=false camera_index:=0 show_image:=true
```

Das Startskript lädt ROS, die Projekt-venv und den Build. Es startet Kamera, Erkennung,
Zustandsmaschine, Dashboard und simulierte Bewegung im Namespace `/pc_demo`.
Der Ordnername `pc-test` bezeichnet den gemeinsamen Einstieg; er funktioniert auch auf dem Pi.
Den Launch nur einmal starten.

START beginnt den Zyklus, RESET setzt nach FINISHED, STOPPED oder ERROR auf IDLE zurück.
Ohne Würfel ist `E002` nach ungefähr zehn Sekunden das erwartete Ergebnis.
STOP ist der Software-Stopp der Simulation. Strg+C im Startterminal beendet den Aufbau.

Für einen neuen Workspace oder einen erneuten Build zuerst der
[Einrichtung für Vision und Integration](docs/PC_INTEGRATION.md#einrichtung-auf-dem-pc) folgen.
Diese Umgebung ist auf Ubuntu 24.04 unter WSL 2 und auf dem Pi ARM64 geprüft.
Mit Projekt-venv bauen:

```bash
source /opt/ros/jazzy/setup.bash
.venv/bin/python -m colcon build --symlink-install
```

## Tests und Schnittstellen

```bash
cd ~/robotik_ws
bash scripts/test_pc.sh
# Optional mit Oberfläche:
bash scripts/test_pc.sh --dashboard
```

Der automatische Test führt das echte Modell auf einem Leerbild aus. Positive Erkennungen
werden anschließend kontrolliert im Testprozess vorgegeben. Er prüft Nachrichtenfluss
und Ablauf; die echten Kameraversuche sind separat im Pi-Testbericht dokumentiert.

- [Kamera-/Detektor-Topics, Einrichtung und Testbefehle](docs/PC_INTEGRATION.md)
- [Projektarchitektur: Live-Demo und typisierter Mock](docs/ARCHITEKTUR.md)
- [Typisierte Schnittstellen V1 und Mock-Action-Test](docs/SCHNITTSTELLEN_V1.md)
- [Fester PC-Teststand vom 27. Oktober mit ZIP-Download](integration/pc-test/README.md)
- [PC-Testergebnisse vom 27. Oktober](docs/TESTERGEBNISSE_PC_2026-10-27.md)

## Weitere Dokumentation

- [Entwicklungsumgebung und erster ROS-Funktionstest](docs/EINRICHTUNG.md)
- [Raspberry Pi: Installation, SSH und Projektstart](docs/RASPBERRY_PI.md)
- [Zusammenarbeit mit Git und GitHub](docs/ZUSAMMENARBEIT.md)
- [Schnittstellen der Ablaufsteuerung](src/student3/CONTROL_INTERFACE.md)
- [Pixelkoordinaten für Student 4](src/student2/PIXEL_COORDINATES.md)

`build/`, `install/`, `log/`, `.venv/` und lokale Aufnahmen unter `data/` werden nicht
in Git aufgenommen. Präsentationsvideos bleiben lokal; ihre Dateinamen und Inhalte
sind im Projektstand dokumentiert.
