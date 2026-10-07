# Entwicklungsumgebung und Tests

## Philipps PC

Stand: 7. Oktober 2026.

- Windows mit WSL 2
- Projektumgebung: Ubuntu 24.04
- ROS 2 Jazzy Desktop einschließlich RViz
- Git, colcon und rosdep installiert
- Jazzy wird in neuen Ubuntu-24.04-Bash-Terminals automatisch geladen
- `rosdep` wurde initialisiert und der Jazzy-Cache aktualisiert

Ubuntu 26.04 ist zusätzlich vorhanden; das Robotikprojekt verwendet Ubuntu 24.04.

## ROS überprüfen

```bash
echo "$ROS_DISTRO"
```

Erwartet: `jazzy`.

In einem Ubuntu-24.04-Terminal:

```bash
ros2 run demo_nodes_cpp talker
```

In einem zweiten Ubuntu-24.04-Terminal:

```bash
ros2 run demo_nodes_py listener
```

Erwartet: Der Listener meldet empfangene `Hello World`-Nachrichten. Beenden mit Strg+C in beiden Terminals.
Dieser Test wurde auf Philipps PC erfolgreich durchgeführt.

## Noch zu prüfen

- Einrichtung auf den Rechnern der drei anderen Studenten
- Betriebssystem und ROS-Version des Raspberry Pi
- Nachrichtenaustausch zwischen den Geräten im Labornetz
- Kameratreiber und Kamerabilder
- Roboteranbindung und gemeinsame Startdateien
