# Entwicklungsumgebung und Tests

Dokumentationsstand: 4. November 2026. Erste PC-Einrichtung am 7. Oktober;
Pi-/Kameranachweis vom 2. November: [Pi-Testbericht](PI_TEST_2026-11-02.md).

## Eingerichtete Systeme

- Philipps PC: Windows mit WSL 2, Projektumgebung Ubuntu 24.04 und ROS 2 Jazzy Desktop einschließlich RViz.
- Raspberry Pi 5, 8 GB: Ubuntu 24.04.5 ARM64 und ROS 2 Jazzy; SSH-Zugriff vom PC eingerichtet.
- Git, colcon und rosdep für gemeinsamen Quellcode, Builds und Abhängigkeiten.
- Separate Projekt-venv mit Zugriff auf die systemweiten ROS-Module und CPU-PyTorch für die Erkennung.

Ubuntu 26.04 ist zusätzlich auf dem PC vorhanden; dieses Robotikprojekt verwendet Ubuntu 24.04.
Die Einrichtung und der Build der Vision-Pakete sind in [PC_INTEGRATION.md](PC_INTEGRATION.md)
beschrieben. Auf dem Pi gelten zusätzlich die Hinweise in [RASPBERRY_PI.md](RASPBERRY_PI.md).

## Erster ROS-Funktionstest

Im Ubuntu-24.04-Terminal:

```bash
source /opt/ros/jazzy/setup.bash
echo "$ROS_DISTRO"
ros2 run demo_nodes_cpp talker
```

In einem zweiten Terminal nach Laden derselben ROS-Umgebung:

```bash
ros2 run demo_nodes_py listener
```

Erwartet: `jazzy` als Distribution und empfangene Hello-World-Nachrichten.
Dieser Austausch zwischen C++-Talker und Python-Listener wurde auf Philipps PC erfolgreich geprüft.
Beenden mit Strg+C in beiden Terminals.

## Inzwischen ebenfalls geprüft

Alle sechs Projektpakete wurden auf dem Pi gebaut. Die automatisierten Mock-/Integrationstests
und der gemeinsame Livekamera-Aufbau sind geprüft; Details und Grenzen stehen im Pi-Testbericht.
Der gemeinsame Start erfolgt über `integration/pc-test/start_demo.sh`.

Noch offen bleiben die Einrichtung auf allen weiteren Teamrechnern, DDS-Nachrichtenaustausch
zwischen PC und Pi im Labornetz, Kalibrierung sowie echte Roboter-/Greiferanbindung.
