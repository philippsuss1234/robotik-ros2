# Projektstand und Präsentation – 4. November 2026

Dokumentationsstand für die Präsentation am Donnerstag, **5. November 2026**.
Die hier zusammengefassten Hardware- und Kameratests wurden am **2. November** ausgeführt;
das Datum dieser Übersicht bezeichnet keinen erneuten Hardwaretest.

## Ergebnis des gemeinsamen Aufbaus

| Bestandteil | Nachgewiesener Stand |
|---|---|
| Raspberry Pi 5, 8 GB | Ubuntu 24.04.5 ARM64, ROS 2 Jazzy, SSH-Fernzugriff eingerichtet |
| Vision-Umgebung | Separate Projekt-venv mit CPU-PyTorch; alle sechs ROS-Pakete gebaut |
| Kamera und Erkennung | Reale Logitech C270, 640 × 480; Team-YOLO-Modell erkennt einen echten Würfel |
| Gemeinsamer Ablauf | Erkennung und Zustandsmaschine verbunden; Zyklus erreicht FINISHED |
| Fehlerfall | Leere reale Szene liefert NOT_FOUND und nach dem Suchzeitlimit E002 |
| Bedienung | START, Software-STOP und RESET geprüft |
| Bewegung / Greifer | Simulierte Rückmeldungen; keine echte Roboterbewegung |
| Kalibrierung / Greifpose | Noch offen; Erkennungsboxen liegen in Pixeln vor |

Der vollständige Nachweis mit Testversionen, Stichproben und Grenzen steht im
[Pi-Testbericht](PI_TEST_2026-11-02.md). Rund 86 % Konfidenz bei einer einzelnen Erkennung
sind keine allgemeine Erkennungsgenauigkeit. Die kurze Laufzeitmessung mit etwa 3,5 Hz
ist keine garantierte Bildrate.

## Beitrag von Student 1 – Philipp

- Raspberry Pi mit Linux und ROS 2 Jazzy eingerichtet; SSH-Zugriff vom PC vorbereitet.
- GitHub-Repository, gemeinsamen Quellcodeaufbau und Dokumentation für das Team angelegt.
- Python-/ROS-Umgebung, CPU-Abhängigkeiten und wiederholbare Installations-/Startskripte vorbereitet.
- Gemeinsame ROS-Schnittstellen, Nachrichten und Mock-Action-Aufbauten als Arbeitsgrundlage implementiert.
- Würfelerkennung von Student 2 mit Zustandsmaschine und Dashboard von Student 3 integriert.
- Den Aufbau zunächst am PC mit Leerbild und kontrollierten Testdaten geprüft.
- Auf dem Pi mit echter USB-Kamera den positiven Zyklus, die leere Szene und RESET geprüft;
  Software-STOP zusätzlich im aufgezeichneten Durchlauf demonstriert.
- Testergebnisse dokumentiert, Arbeitsstände gesichert und zwei Präsentationsvideos erstellt.

Das Erkennungsmodell ist der Beitrag von Student 2; Zustandsmaschine und Bedienoberfläche
sind der Beitrag von Student 3. Der Integrationsaufbau ersetzt nicht die noch ausstehende
Kalibrierung und echte Bewegungsanbindung aus dem Aufgabenbereich von Student 4.

## Demonstrationsvideos

Beide MP4-Dateien liegen auf Philipps PC unter **`E:\Downloads\Robotik-Praesentation`**.
Kopien liegen auf dem Pi unter `~/Videos/Robotik/`. Die Videos selbst sind nicht Bestandteil
dieses Git-Repositories; diese Tabelle beschreibt die lokalen Präsentationsdateien.

| Datei | Länge | Gezeigter Ablauf |
|---|---|---|
| `Roboterarm_Demo_2026-11-02.mp4` | 19,2 s | Reale Würfelerkennung, START bis FINISHED, RESET, erneuter START mit STOPPED, RESET |
| `Roboterarm_Demo_Ohne_Wuerfel_2026-11-02.mp4` | 20,45 s | Reale leere Szene, SEARCH_OBJECT, ERROR mit E002, RESET auf IDLE |

Format: 1280 × 720, H.264, ohne Ton. Beide Videos sind Bildschirmaufnahmen vom Pi.
Dashboard und Kamerafenster wurden für die Darstellung nebeneinander angeordnet.
Kamera und Erkennung sind real; Bewegung und Greifer sind simuliert.
Die vollständigen erfolgreichen WebM-Aufnahmen und Ereignisprotokolle liegen ebenfalls
im lokalen PC-Ordner; beim Video ohne Würfel trägt das erfolgreiche Original `Take2` im Namen.

## Kurzer Sprechtext für Student 1

> Meine Aufgabe war die Einrichtung und Integration des Gesamtsystems. Dafür habe ich
> den Raspberry Pi mit Ubuntu und ROS 2 vorbereitet sowie die gemeinsame Entwicklungsumgebung
> und das GitHub-Repository aufgebaut. Anschließend habe ich die Würfelerkennung und die
> Zustandsmaschine der anderen Teammitglieder verbunden. Den Aufbau haben wir zuerst am PC
> und danach mit der echten Kamera auf dem Pi getestet. Mit Würfel läuft der Ablauf erfolgreich
> durch; ohne Würfel erscheint nach dem Suchzeitlimit der vorgesehene Fehler. Auch STOP und
> RESET sind geprüft. Die Softwareintegration funktioniert; die echte Roboterbewegung und
> der Greifer müssen als Nächstes angebunden werden.

## Nächste gemeinsame Schritte

1. Student 4 übernimmt die Pixelboxen aus `/pc_demo/vision/detections`
   (`vision_msgs/msg/Detection2DArray`). Details: [Pixelkoordinaten](../src/student2/PIXEL_COORDINATES.md).
2. Kameraauflösung und Montage festlegen; Kamerakalibrierung und Transformation in das
   tatsächliche Roboter-Basiskoordinatensystem bestimmen.
3. Die Positionsumrechnung an bekannten Tischpositionen prüfen und die TCP-Greifpose festlegen.
4. Echte Bewegungs- und Greiferanbindung mit Student 3 und dem Labor abstimmen und integrieren.
5. Philipp begleitet Build, Startkonfiguration, Schnittstellenprüfung und gemeinsame Tests.

Separat noch zu prüfen sind insbesondere allgemeine Erkennungsqualität, Wiederanlauf nach
Kameraausfall, DDS-Kommunikation zwischen PC und Pi sowie der Hardwarebetrieb.
SSH-Zugriff ist kein Nachweis für ROS-Kommunikation zwischen mehreren Rechnern.
Der Software-STOP der Demo ist kein Not-Halt der Anlage.
