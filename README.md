# Robotikprojekt mit ROS 2 Jazzy

Gemeinsames Studienprojekt für vier Studenten: kameraunterstütztes Pick-and-Place mit einem UR-Roboter.
Dieses Repository enthält Quellcode, Konfigurationen und Projektdokumentation.

## Entwicklungsumgebung

- Ubuntu 24.04 (auf Philipps PC unter WSL 2)
- ROS 2 Jazzy Desktop
- Python / C++, Git, colcon und rosdep

Der Raspberry Pi 5 (8 GB) ist eingerichtet. Kamera-/Roboteranbindung und Greifer werden mit dem Labor abgestimmt.

## Aufgabenverteilung

| Zuständigkeit | Aufgaben | Vorgesehene ROS-Pakete |
|---|---|---|
| Student 1 – Philipp | Systemarchitektur, ROS, Git, Netzwerk, Kameraanbindung und Integration | `project_bringup`, `project_interfaces` |
| Student 2 | Bilderkennung | `cube_detection`; `project_vision` als Mock |
| Student 3 | Ablaufsteuerung und Bedienoberfläche | `project_control` |
| Student 4 | Koordinatenumrechnung und Bewegungsanbindung | `project_motion` |

`project_control` liegt unter `src/student3/`, `cube_detection` unter `src/student2/cube_detection/`. Die übrigen Pakete enthalten die gemeinsame Integration und den typisierten Mock-Aufbau.

## Ordner

- `src/`: ROS-2-Pakete und Quellcode
- `docs/`: Architektur, Einrichtung, Schnittstellen und Testergebnisse
- `.github/`: Vorlage für Pull Requests

Die generierten Ordner `build/`, `install/` und `log/` werden nicht in Git aufgenommen.

## Einstieg

Im Ubuntu-24.04-Terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/robotik_ws
```

Auf Philipps PC ist dieser Ordner bereits vorbereitet. Andere Teammitglieder klonen das gemeinsame GitHub-Repository in ihren eigenen Workspace.

Sobald eigene ROS-Pakete vorhanden sind:

```bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
```

## Student 3: Mock-Ablauf testen

Im grafischen ROS-2-Jazzy-Terminal im Projekt-Workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/robotik_ws
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch project_control mock_demo.launch.py
```

Das Dashboard oeffnet sich zusammen mit State Machine und simuliertem Roboter im isolierten Namespace `/mock`. START sollte den simulierten Ablauf bis `FINISHED` durchlaufen. Dieser Launch ist nur fuer Mock-Tests, nicht fuer den Anschluss oder Sicherheitstest am echten Roboter.

Die Zustandslogik laesst sich auch ohne ROS-Laufzeit testen:

```bash
PYTHONPATH=src/student3 python3 -m unittest discover -s src/student3/test -v
```

Details und offene Schnittstellen: [Control-Schnittstellenentwurf](src/student3/CONTROL_INTERFACE.md).

## Dokumentation

- [Projektaufbau und offene Punkte](docs/ARCHITEKTUR.md)
- [Schnittstellenentwurf fuer Student 3](src/student3/CONTROL_INTERFACE.md)
- [Zusammenarbeit mit Git und GitHub](docs/ZUSAMMENARBEIT.md)
- [Einrichtung und erste Funktionstests](docs/EINRICHTUNG.md)

## Aktueller Stand

ROS 2 Jazzy ist auf Philipps PC installiert. Ein C++-Talker und ein Python-Listener haben erfolgreich Nachrichten ausgetauscht.
Das gemeinsame GitHub-Repository ist [philippsuss1234/robotik-ros2](https://github.com/philippsuss1234/robotik-ros2) und ist privat. Teamzugriff und Git-Arbeitsablauf sind in `docs/ZUSAMMENARBEIT.md` beschrieben.

## Gemeinsame Schnittstellen und Testbetrieb

Die Pakete fuer Kamera, Erkennung, Kalibrierung und Actions sind als Testgeruest vorbereitet.
Der vorhandene Code von Student 3 wird ueber einen Mock-Adapter eingebunden.

- [Schnittstellen V1 und gemeinsamer Test](docs/SCHNITTSTELLEN_V1.md)
- [Raspberry Pi 5 einrichten](docs/RASPBERRY_PI.md)

```bash
source /opt/ros/jazzy/setup.bash
cd ~/robotik_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch project_bringup team_mock.launch.py
```

Das Beispiel verwendet synthetische Kamerabilder, feste Testposen und Mock-Action-Server.
Der Raspberry Pi 5 ist mit Ubuntu 24.04 und ROS 2 Jazzy eingerichtet; echte Kalibrierung und Hardwareanbindung folgen.

## PC-Integration mit der aktuellen Würfelerkennung

**Gemeinsamer Test-Einstieg mit Codeübersicht, Testbefehlen und ZIP-Download:**
[integration/pc-test](integration/pc-test/README.md).

Die Beiträge der Studenten sind für einen gemeinsamen Test mit simulierter Bewegung verbunden.
Der neue Start unterstützt gespeicherte Bilder und eine Webcam.
Einrichtung und Start: [PC_INTEGRATION.md](docs/PC_INTEGRATION.md).

Nach der Einrichtung prüft `bash scripts/test_pc.sh` den Aufbau ohne Kamera.
Mit `--dashboard` zeigt derselbe Test die Oberfläche während des automatisierten Ablaufs.
Die positiven Erkennungen dieses Tests sind kontrollierte Testdaten und kein Genauigkeitsnachweis.
Ergebnisse: [PC-Test vom 27. Oktober](docs/TESTERGEBNISSE_PC_2026-10-27.md).

## Raspberry Pi: Livekamera geprüft am 2. November 2026

Der gemeinsame Aufbau wurde auf dem Raspberry Pi 5 mit CPU-PyTorch gebaut und getestet.
Ein echter Würfel löste den vollständigen simulierten Zyklus aus; die leere Szene führte
wie erwartet zum Suchzeitlimit. Installation, Messwerte und nächste Schritte:
[PI_TEST_2026-11-02.md](docs/PI_TEST_2026-11-02.md).
