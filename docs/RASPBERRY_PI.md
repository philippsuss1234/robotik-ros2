# Raspberry Pi 5 einrichten

Hardware: Raspberry Pi 5, 8 GB RAM, leere 32-GB-microSD-Karte.
Auf dem Foto vom 14. Oktober 2026 wurde der Bootloader gezeigt; ein Betriebssystem startete noch nicht.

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

## Danach prüfen

1. Jazzy-Talker und Listener auf dem Pi.
2. Talker auf dem Pi und Listener auf dem PC; gleiche Domain-ID und passendes Netzwerk.
3. Gemeinsames Projekt bauen und den Mock-Launch testen.
4. Tatsächlichen Kameratreiber auswählen und Testbilder übertragen.

Pi-Installation, Netzwerkverbindung, Kamera und Roboterfreigabe sind getrennte Prüfschritte.
