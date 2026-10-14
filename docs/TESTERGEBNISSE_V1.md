# Tests des Schnittstellenentwurfs V1

Durchgeführt am 14. Oktober 2026 auf Philipps PC mit Ubuntu 24.04 / WSL 2 und auf dem
Raspberry Pi 5 (8 GB, ARM64), jeweils mit Ubuntu 24.04 und ROS 2 Jazzy.

| Prüfung | Ergebnis |
|---|---|
| rosdep-Abhängigkeiten | Alle auflösbar und vorhanden |
| colcon build --symlink-install | Fünf ROS-Pakete erfolgreich gebaut, auch auf ARM64 |
| Bestehende Zustandslogik von Student 3 | Vier Tests auf dem PC bestanden |
| Ungültiger Launch-Parameter `dashboard:=true~` | Vor dem Start der Nodes abgelehnt; keine Hintergrundprozesse verbleiben |
| Synthetisches Bild → Detection2DArray → PickTargetArray | Erfolgreich; Quellzeitstempel erhalten |
| Bestehende Ablaufsteuerung mit typisierten Actions | Zyklus endet in FINISHED |
| Software-Stopp während einer Mock-Bewegung | Zustand bleibt STOPPED; verspätete Ergebnisse starten den Ablauf nicht neu |
| Realer Frame an Mock-Motion-Server | Auftrag abgelehnt |
| Action-Feedback und Cancel-Anfrage | Feedback empfangen; Abbruch mit CANCELED und passendem Fehlercode quittiert |

Die sechs Integrationstests bestehen auf dem PC und auf dem Pi.
Das Skript `tests/integration_smoke.py` startet und beendet den gemeinsamen Mock-Launch selbst.
Es verwendet temporär eine lokale ROS-Domain 86; diese Einstellung verändert nicht die normale Entwicklungsumgebung.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 tests/integration_smoke.py
```

SSH vom PC zum Pi ist geprüft. Zusätzlich wurde der sichtbare Dashboard-Aufbau nach dem
Entfernen alter Mock-Prozesse mit genau einer Instanz pro Node bis FINISHED getestet und
anschließend auf IDLE zurückgesetzt.

Noch nicht durch diese Tests nachgewiesen: ROS-DDS-Kommunikation zwischen PC und Pi,
echte Kamera, KI-Erkennung, Kalibrierung, Greifer, echte Roboterbewegungen oder Sicherheit der Anlage.
