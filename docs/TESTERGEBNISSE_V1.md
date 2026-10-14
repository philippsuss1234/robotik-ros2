# Tests des Schnittstellenentwurfs V1

Durchgeführt am 14. Oktober 2026 auf Philipps PC mit Ubuntu 24.04 / WSL 2 und ROS 2 Jazzy.

| Prüfung | Ergebnis |
|---|---|
| `rosdep install --from-paths src --ignore-src --rosdistro jazzy -y` | Alle Abhängigkeiten auflösbar und vorhanden |
| `colcon build --symlink-install` | Fünf ROS-Pakete erfolgreich gebaut |
| Bestehende Zustandslogik von Student 3 | Vier Tests bestanden |
| Synthetisches Bild → Detection2DArray → PickTargetArray | Erfolgreich; Quellzeitstempel erhalten |
| Bestehende Ablaufsteuerung mit typisierten Actions | Zyklus endet in `FINISHED` |
| Software-Stopp während einer Mock-Bewegung | Zustand bleibt `STOPPED`; verspätete Ergebnisse starten den Ablauf nicht neu |
| Realer Frame an Mock-Motion-Server | Auftrag abgelehnt |
| Action-Feedback und Cancel-Anfrage | Feedback empfangen; Abbruch mit `CANCELED` und passendem Fehlercode quittiert |

Das Skript `tests/integration_smoke.py` startet und beendet den gemeinsamen Mock-Launch selbst.
Es verwendet temporär eine lokale ROS-Domain 86; diese Einstellung verändert nicht die normale Entwicklungsumgebung.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 tests/integration_smoke.py
```

Noch nicht durch diese Tests nachgewiesen: Pi-Installation und ARM64-Build, PC-Pi-Netzwerk,
echte Kamera, KI-Erkennung, Kalibrierung, Greifer, echte Roboterbewegungen oder Sicherheit der Anlage.
