# Robotikprojekt mit ROS 2 Jazzy

Gemeinsames Studienprojekt für vier Studenten: kameragestütztes Pick-and-Place mit einem UR5.
Dieses private Repository enthält Quellcode, Startskripte, Schnittstellen und Projektdokumentation.

## Aktueller Stand – 4. November 2026

Der Raspberry Pi 5 läuft mit Ubuntu 24.04.5 ARM64 und ROS 2 Jazzy. Am **2. November 2026**
wurde der gemeinsame Aufbau mit echter Logitech-C270-Kamera und echter YOLO-Erkennung geprüft.
Ein Würfel löste den Ablauf bis `FINISHED` aus. Ohne Würfel führte das Suchzeitlimit zum
erwarteten Fehler `E002`. STOP und RESET sind geprüft und in den Demoaufnahmen dokumentiert.

**In den Demos sind Bewegung und Greifer simuliert.** Eine planare Vierpunktkalibrierung
der Kamera ist
implementiert, aber am realen Aufbau noch nicht validiert; kalibrierte Greifposen und echte
Roboterbewegung sind noch nicht integriert. Für den Robotiq 2F-85 ist ein optionaler,
standardmäßig nicht gestarteter URCap-Action-Server im isolierten Hardware-Launch vorhanden.
Die Objekterkennung stammt von Student 2, Zustandsmaschine und
Bedienoberfläche von Student 3; Student 1 übernimmt Infrastruktur und gemeinsame Integration.

- [Projektstand, Beitrag von Student 1 und nächste Aufgaben](docs/PROJEKTSTAND_2026-11-04.md)
- [Pi-Testbericht mit Messwerten und Grenzen](docs/PI_TEST_2026-11-02.md)
- [Demonstrationsvideos für den 5. November](docs/PROJEKTSTAND_2026-11-04.md#demonstrationsvideos)

## Aufgabenverteilung

| Zuständigkeit | Aufgaben | Pakete / Bereiche |
|---|---|---|
| Student 1 – Philipp | Linux/ROS, Git, Netzwerkvorbereitung, Kameraanbindung, Schnittstellen, Integration und Tests | `project_bringup`, `project_interfaces`, `scripts/`, `tests/`, `docs/` |
| Student 2 | Würfelerkennung und Modell | `cube_detection`; `project_vision` als eigener Mock |
| Student 3 | Ablaufsteuerung und Bedienoberfläche | `project_control` |
| Student 4 | Kalibrierung, Koordinatenumrechnung, Bewegung und Greifer | `project_motion` enthält bisher den gemeinsamen Mock-Aufbau |

`cube_detection` liegt unter `src/student2/cube_detection/`, `project_control` unter
`src/student3/`. Die sechs ROS-Pakete bleiben gemeinsam unter `src/`; es gibt keine
zweite Quellcodekopie im Testordner.

## Gemeinsame Kamera-Demo starten

Auf dem eingerichteten Pi im grafischen Ubuntu-Terminal:

```bash
cd ~/robotik_ws
export ROS_DOMAIN_ID=0
bash integration/pc-test/start_demo.sh camera_index:=0 show_image:=true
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
