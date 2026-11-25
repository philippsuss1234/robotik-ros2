# Raspberry Pi 5 einrichten

Hardware: Raspberry Pi 5, 8 GB RAM, leere 32-GB-microSD-Karte.
Aktualisiert am 4. November 2026. Ubuntu Desktop 24.04.5 ARM64 und ROS 2 Jazzy sind installiert.
Am 2. November wurden die CPU-Vision-Umgebung, die automatischen Tests und die echte
Logitech-C270-Kamera mit YOLO geprüft. Der Hardware-Launch ist inzwischen in den
gemeinsamen Start integriert; ein realer Roboterzyklus auf dem Pi wurde jedoch nicht
getestet. [Pi-Testbericht](PI_TEST_2026-11-02.md).

## Betriebssystem

Ubuntu Desktop 24.04, ARM64, als **preinstalled-desktop-arm64+raspi.img.xz**.
Kein PC-AMD64-Abbild und kein allgemeines ARM-Installations-ISO verwenden.
Das Abbild wird mit dem offiziellen Raspberry Pi Imager geschrieben und zurückgelesen.
Danach die Karte in den ausgeschalteten Pi stecken und den Pi mit Monitor, Tastatur und Netzwerk starten.
Im Ubuntu-Einrichtungsdialog einen persönlichen Benutzer und ein eigenes Passwort festlegen.

## Softwareinstallation

Nachdem Ubuntu gestartet ist, kann `scripts/setup_pi.sh` aus diesem Repository die
ROS-2-Jazzy-Desktop-Umgebung, Git, colcon, rosdep und den SSH-Server einrichten.
Das Skript akzeptiert nur Ubuntu 24.04 auf einem Raspberry Pi 5 mit ARM64.
Die Installation auf dem Pi ist erst nach erfolgreichem Lauf und Funktionstest bestätigt.

```bash
bash scripts/setup_pi.sh
```

Das Projekt bleibt im privaten GitHub-Repository. Zugangsdaten des PCs werden nicht auf den Pi kopiert.
Zum Klonen über GitHub benötigt der jeweilige Nutzer seinen eigenen GitHub-Zugang;
alternativ kann der vorbereitete Quellcode vom PC über die Speicherkarte oder SSH übertragen werden.

## Verbindung zum PC

```bash
cat /proc/device-tree/model
cat /etc/os-release
uname -m
hostname -I
whoami
```

Erwartet: Raspberry Pi 5, Ubuntu 24.04 und `aarch64`.
Nach Einrichtung des SSH-Servers ist der Zugriff vom PC mit `ssh BENUTZER@PI_IP` möglich.
Benutzer, IP-Adresse und installierte Kamera werden im Team dokumentiert.
IP-Adressen können sich nach einem Neustart ändern; im Labor gegebenenfalls eine DHCP-Reservierung vereinbaren.

## Prüfschritte nach einer Neuinstallation

1. Jazzy-Talker und Listener auf dem Pi.
2. Talker auf dem Pi und Listener auf dem PC; gleiche Domain-ID und passendes Netzwerk.
3. Gemeinsames Projekt bauen und den Hardware-Launch zunächst ohne Roboter mit
   `use_hardware:=false` testen.
4. Tatsächlichen Kameratreiber auswählen und Testbilder übertragen.

Pi-Installation, Netzwerkverbindung, Kamera und Roboterfreigabe sind getrennte Prüfschritte.

## Gemeinsamer Start mit echter Kamera

Vor dem ersten Hardwarestart muss die UR5e-Kinematik von genau diesem
Robotercontroller ausgelesen werden. Im Pi-Desktop-Terminal:

```bash
cd ~/robotik_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
mkdir -p "$HOME/.config/robotik_ros2"
ros2 launch ur_calibration calibration_correction.launch.py \
  robot_ip:=DEINE_UR5E_IP \
  target_filename:="$HOME/.config/robotik_ros2/ur5e_kinematics.yaml"
```

Das liest die Kalibrierung aus, bewegt den Roboter aber nicht. Falls der
anschließende Hardwarestart weiterhin eine Abweichung der UR-Kinematik meldet,
nicht auf START drücken.

Nach der Vision-Einrichtung aus [PC_INTEGRATION.md](PC_INTEGRATION.md) im Pi-Desktop-Terminal:

```bash
cd ~/robotik_ws
export ROS_DOMAIN_ID=0
bash integration/pc-test/start_demo.sh robot_ip:=<UR5E_CONTROLLER_IP> camera_index:=0 show_image:=true
```

Das Skript startet den gemeinsamen Hardware-Launch. `robot_ip` ist die IP-Adresse des
UR5e-Controllers, nicht die des Pi; ohne sie startet der Hardwaremodus nicht. Nur der
Detektor öffnet die Kamera. Ohne die zuvor extrahierte Kinematikdatei startet der
Hardwaremodus ebenfalls nicht. Nach erfolgreicher Kalibrierung fährt der Roboter erst,
wenn im Dashboard START gedrückt wird. Der Pi muss dafür mit dem UR5e-Netz verbunden
sein, und Roboter, URCap-Greifer, TCP, Arbeitszelle sowie Kollisionsszene müssen
betriebsbereit und vor Ort geprüft sein. Ein echter Bewegungszyklus auf dem Pi wurde
nicht validiert.

## Verbindung und separater Mock-Test

Benutzer: `roboterprojekt`; Rechnername: `roboterprojekt-desktop`.
Die im Heimnetz am 14. Oktober 2026 ermittelte IP-Adresse ist `192.168.178.101`;
sie ist nicht als feste Laboradresse vereinbart.

Dieser separate Launch ist ausschließlich für einen simulierten Test im Terminal auf
dem Pi; START bewegt dabei nicht den physischen Roboter:

```bash
cd ~/robotik_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch project_bringup team_mock.launch.py dashboard:=true
```

Den gemeinsamen Aufbau nur einmal starten. Im Dashboard löst START einen simulierten
Pick-and-Place-Zyklus aus. Nach FINISHED setzt RESET auf IDLE zurück.
Strg+C im zugehörigen Terminal beendet den Aufbau.

### Bereits behobene Startprobleme

- Die microSD gehört direkt in den Kartensteckplatz des Pi. Beim Start über den
  USB-Kartenleser blockierte die Stromversorgungsprüfung des Bootloaders.
- Ein versehentliches `dashboard:=true~` ließ beim ursprünglichen Launch nach einem
  Abbruch bereits gestartete Mock-Nodes zurück. Der Launch prüft jetzt den Wert vor
  dem Start der Nodes. Erlaubt sind `true`, `false`, `1` und `0`.
- Doppelte Motion-Server führten zu `action goal rejected` und E005. Die alten
  Mock-Prozesse wurden gezielt beendet; anschließend war der vollständige Zyklus erfolgreich.

Der `team_mock`-Launch verwendet synthetische Daten. Für den Hardwarebetrieb den
gemeinsamen Start mit `robot_ip:=<UR5E_CONTROLLER_IP>` aus dem vorherigen Abschnitt
verwenden. Für einen Simulationstest mit echter Kamera kann derselbe gemeinsame Start
mit `use_hardware:=false` aufgerufen werden.

## Vision und echte Kamera auf dem Pi

Am 2. November 2026 wurden die separate CPU-Umgebung, der Build aller sechs Pakete,
die automatischen Tests und ein echter Kamerazyklus auf diesem Pi geprüft.
Details, Bedienung und Messgrenzen: [PI_TEST_2026-11-02.md](PI_TEST_2026-11-02.md).
