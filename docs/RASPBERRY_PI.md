# Raspberry Pi 5 einrichten

Hardware: Raspberry Pi 5, 8 GB RAM, leere 32-GB-microSD-Karte.
Aktualisiert am 4. November 2026. Ubuntu Desktop 24.04.5 ARM64 und ROS 2 Jazzy sind installiert.
Am 2. November wurden alle sechs Projektpakete mit der CPU-Vision-Umgebung gebaut und
die automatischen Tests sowie die echte Logitech-C270-Kamera mit YOLO geprüft.
SSH vom PC, der positive Zyklus und das Suchzeitlimit ohne Würfel sind dokumentiert.
Bewegung und Greifer bleiben simuliert. [Pi-Testbericht](PI_TEST_2026-11-02.md).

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
3. Gemeinsames Projekt bauen und den Mock-Launch testen.
4. Tatsächlichen Kameratreiber auswählen und Testbilder übertragen.

Pi-Installation, Netzwerkverbindung, Kamera und Roboterfreigabe sind getrennte Prüfschritte.

## Gemeinsamer Start mit echter Kamera

Nach der Vision-Einrichtung aus [PC_INTEGRATION.md](PC_INTEGRATION.md) im Pi-Desktop-Terminal:

```bash
cd ~/robotik_ws
export ROS_DOMAIN_ID=0
bash integration/pc-test/start_demo.sh camera_index:=0 show_image:=true
```

Nur der Detektor öffnet die Kamera. Der Launch verbindet die Erkennung mit Dashboard,
Zustandsmaschine und simulierter Bewegung unter `/pc_demo`. Ohne Würfel ist E002 nach
dem Suchzeitlimit das erwartete Verhalten. Kamera/Erkennung sind real; Kalibrierung und
echte Bewegungs-/Greiferanbindung stehen aus.

## Verbindung und separater Mock-Test

Benutzer: `roboterprojekt`; Rechnername: `roboterprojekt-desktop`.
Die im Heimnetz am 14. Oktober 2026 ermittelte IP-Adresse ist `192.168.178.101`;
sie ist nicht als feste Laboradresse vereinbart.

Im Terminal auf dem Pi:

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

Der oben beschriebene `team_mock`-Launch verwendet synthetische Daten. Für die inzwischen
geprüfte echte Kamera und KI den gemeinsamen Kamera-Start verwenden. Kalibrierung und
echte Roboter-/Greiferhardware sind weiterhin nicht integriert.

## Vision und echte Kamera auf dem Pi

Am 2. November 2026 wurden die separate CPU-Umgebung, der Build aller sechs Pakete,
die automatischen Tests und ein echter Kamerazyklus auf diesem Pi geprüft.
Details, Bedienung und Messgrenzen: [PI_TEST_2026-11-02.md](PI_TEST_2026-11-02.md).
