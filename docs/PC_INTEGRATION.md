# PC-Vorbereitung und gemeinsamer Erkennungstest

Stand: 27. Oktober 2026. Getestet auf Ubuntu 24.04 / WSL 2, ROS 2 Jazzy, Python 3.12.
Der Raspberry Pi war bei dieser PC-Vorbereitung noch nicht verfügbar. Die anschließende
ARM64- und Livekamera-Prüfung ist in [PI_TEST_2026-11-02.md](PI_TEST_2026-11-02.md) dokumentiert.

## Was zusammengeführt wurde

- Der aktuelle main-Stand mit Student 2s cube_detection und Student 3s Steuerung.
- Der vorbereitete Schnittstellen-/Mock-Aufbau aus codex/team-interfaces-v1.
- Ein neuer gemeinsamer Launch team_pc.launch.py im Namespace /pc_demo.
- Kamera oder gespeicherte Bilddatei als Eingabe. Ein Bild wird für ROS-Tests wiederholt eingelesen/veröffentlicht.
- Kamera und YOLO laufen derzeit im selben Node; nur dieser Prozess öffnet das Kameragerät.
- Bewegungen und Greifer werden ausschließlich durch project_control/mock_robot simuliert.
  Dessen eigene erfundene Objekterkennung ist in diesem Launch ausgeschaltet.
- Der Kalibrier-Node wandelt 2D-Boxen in typisierte `PickTargetArray`-Nachrichten um;
  die Zustandsmaschine wartet bei leeren Targets bis zum Suchzeitlimit.
- Der doppelte detector_node.py-Einstieg verweist auf die gepflegte Paketimplementierung.

Der Modellpfad stammt aus dem installierten ROS-Paket. Der Quellordner darf beliebig heißen.
Das vorhandene Modell wird beim Build aus src/student2/cube_detection/models/cube_detector_best.pt installiert;
die Gewichte wurden nicht verändert. Das Kameragerät und ein abweichender Modellpfad sind Parameter.

## Einrichtung auf dem PC

Diese Befehle gehören in **Ubuntu-24.04**, nicht in PowerShell oder Ubuntu 26.04.

    cd ~/robotik_ws
    sudo apt install python3-venv
    source /opt/ros/jazzy/setup.bash
    rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
    bash scripts/setup_vision.sh
    .venv/bin/python -m colcon build --symlink-install
    source install/setup.bash

Die Python-Umgebung verwendet --system-site-packages, damit die systemweit installierten
ROS-Module verfügbar bleiben. Die ROS-Einstiegsprogramme werden mit dem Python dieser
Umgebung gebaut; bloßes Aktivieren einer venv nach einem System-Python-Build reicht nicht.
.venv und generierte Build-Dateien sind von Git/colcon ausgeschlossen.

Die getesteten Hauptversionen sind:

| Komponente | PC-Version |
|---|---|
| Ultralytics | 8.4.179, passend zur Versionsangabe im Team-Modell |
| PyTorch | 2.9.0+cpu |
| torchvision | 0.24.0+cpu |
| NumPy | 1.26.4 |
| OpenCV | 4.11.0.86 |

Die hier genannten Vision-Versionen sind inzwischen auch auf ARM64 geprüft; siehe den Pi-Testbericht vom 2. November.
Die CPU-Wheels für den PC belegen einschließlich Umgebung mehrere hundert MB.

## Tests ohne Kamera oder gespeichertes Würfelfoto

    cd ~/robotik_ws
    bash scripts/test_pc.sh

Optional zeigt dieser automatisierte Test das Dashboard und schließt es danach wieder:

    bash scripts/test_pc.sh --dashboard

Der Test erzeugt ein temporäres weißes Bild, lädt das echte Team-Modell und prüft dessen
Inference und ROS-Ausgaben. Für positive Erkennungen ersetzt er anschließend die
Inference-Antwort ausschließlich innerhalb des Testprozesses durch kontrollierte Ergebnisse.
Damit werden Bild-/Nachrichtenumwandlung und Ablauf geprüft, keine Erkennungsgenauigkeit.

Geprüft werden:

1. Ungültige Dashboard-/Anzeigewerte und fehlende Bilddatei: Abbruch ohne verwaiste Nodes.
2. Echter gemeinsamer Launch mit installiertem Modell und Bildpfad mit Leerzeichen.
3. Echtes Team-Modell verarbeitet ein Leerbild und veröffentlicht ROS-Nachrichten.
4. Leere Erkennungen lösen trotz simulierter Roboterfreigabe keine erfundene Erkennung aus.
5. Zu niedrige Konfidenz wird verworfen; fehlendes Objekt führt zum Suchzeitlimit E002.
6. Kontrollierte YOLO-Box wird korrekt in Pixelkoordinaten und ein typisiertes PickTarget umgesetzt.
7. Zwei vollständige Zyklen bis FINISHED mit RESET dazwischen.
8. Software-STOP bleibt wirksam; RESET stellt IDLE wieder her.
9. Mit --dashboard: Die Oberfläche läuft im gleichen ROS-Namespace.

Der PC-Test nutzt Domain 87 und lokale Discovery; der bisherige typisierte Mock-Test nutzt
Domain 86. Testprozesse und temporäre Bilder werden auch bei Fehlern aufgeräumt.
Die Tests ändern keine dauerhaften Domain-/Netzwerkeinstellungen.

## Später ein echtes Foto oder die Webcam verwenden

Mit eigenem Würfelfoto (Pfad ersetzen):

    bash scripts/start_pc_demo.sh image_path:=/absoluter/pfad/wuerfel.jpg

Mit angeschlossener Webcam:

    bash scripts/start_pc_demo.sh camera_index:=0 show_image:=true

Das Skript öffnet das Dashboard und beschränkt ROS-Discovery für diesen Prozess auf LOCALHOST.
Bei Bedarf kann dashboard:=false als weiteres Argument angegeben werden.
START fordert den Zyklus an; FINISHED -> RESET bereitet den nächsten vor.
Strg+C im zugehörigen Terminal beendet den gesamten Aufbau. Den Launch nur einmal starten.
Beendet sich der Detektor, werden auch die übrigen Demo-Prozesse beendet.

Wichtige Argumente:

| Argument | Standard | Bedeutung |
|---|---|---|
| image_path | leer | Leer: Webcam; sonst Bilddatei als wiederholte Testquelle |
| model_path | installiertes Team-Modell | Absoluter alternativer Modellpfad |
| camera_index | 0 | OpenCV-Kameragerät |
| confidence_threshold | 0.70 | Mindestkonfidenz der Erkennung |
| frame_period | 0.2 | Gewünschte Timerperiode; keine garantierte Bildrate |
| device | cpu | Inference-Gerät |
| show_image | false | OpenCV-Vorschau; benötigt grafische Sitzung |
| dashboard | false im Launch, true im Startskript | Tk-Oberfläche |
| detector | true | false nur für externe Testdaten; kein Ersatz für die Erkennung |

## Tatsächliche Schnittstellen dieses Aufbaus

Alle Namen sind hier mit /pc_demo präfigiert.

| Topic | Typ | Verwendung |
|---|---|---|
| camera/image_raw | sensor_msgs/msg/Image | bgr8-Kamerabild bzw. wiedergegebenes Bild; Sensor-Data-QoS |
| vision/detections | vision_msgs/msg/Detection2DArray | Pixelboxen für den Kalibrier-Node |
| camera/camera_info | sensor_msgs/msg/CameraInfo | Optionaler Kameraprincipalpunkt für die Kalibrierung |
| pick_targets | project_interfaces/msg/PickTargetArray | Typisierte Greifziele für die Zustandsmaschine |
| system_state | std_msgs/msg/String | Zustand für Dashboard |
| error_status | std_msgs/msg/String | Fehlercode/-beschreibung |
| stop_confirmed | std_msgs/msg/Bool | Stillstandsbestätigung von Bewegungs- und Greiferadapter |

Bild und 2D-Erkennungen erhalten denselben Aufnahme-/Wiedergabezeitstempel und
camera_optical_frame. Box-Mittelpunkt und -Größe sind Pixel. Eine leere Detection2DArray
steht für keine Erkennung. Objekt-IDs gelten nur innerhalb einer Aufnahme; Tracking ist nicht implementiert.
Das aktuelle Modell enthält die Klasse Cube (ID 0); Klassennamen stammen aus dem Modell. Die Übergabe an die Steuerung verwendet den höchsten
gültigen Score und behält dessen Präzision bei.

Die Kamera-zu-Roboter-Umrechnung ist weiterhin nur ein vereinfachter Mock und keine
Hardwarekalibrierung. Ohne CameraInfo wird die Bildmitte aus der tatsächlichen Bildgröße
bestimmt. Bewegungs- und Greiferstatus im PC-Launch bleiben simuliert.
Der simulierte Ready-Heartbeat besagt nur, dass das Simulationsprogramm läuft.

## Ursprüngliche Pi-Checkliste und noch offene Prüfungen

Diese Checkliste entstand bei der PC-Vorbereitung am 27. Oktober. Installation, Build,
USB-Kamera, echter Erkennungszyklus, leere Szene und eine kurze Laufzeitmessung wurden
inzwischen auf dem Pi ausgeführt. Die Ergebnisse stehen im [Pi-Testbericht](PI_TEST_2026-11-02.md).
Kameraausfall während eines Zyklus, Kalibrierung, Hardware und DDS zwischen PC und Pi
sind weiterhin separat zu prüfen. Die folgende Liste beschreibt die ursprüngliche Reihenfolge:

- Eigenen Pi-Stand/Änderungen sichern; bestätigten Integrationsbranch holen.
- ROS-Abhängigkeiten und Vision-venv auf ARM64 installieren, alle sechs Pakete neu bauen.
  Die PC-venv nicht auf den Pi kopieren.
- Webcam verbinden, verfügbares Gerät feststellen und Erkennung zunächst einzeln testen.
- Kontrollieren, ob 2D-Boxen und die daraus erzeugten PickTargets zur tatsächlichen Szene passen.
- Danach den gemeinsamen Launch starten und mit Dashboard einen echten Erkennungszyklus
  mit simulierter Bewegung bis FINISHED prüfen.
- Leere Szene, niedrige Konfidenz, Kameraausfall, STOP und RESET prüfen.
- Tatsächliche Bildrate und Aufnahme-bis-Erkennung-Latenz messen; die Timerperiode ist kein Messergebnis.
- Für Student 4 Kameraauflösung, Montage, Kalibrierung und Koordinatentransformation gemeinsam festlegen.
- Falls PC und Pi gemeinsam arbeiten sollen: DDS-Verbindung, Domain-ID und Uhrensynchronisation
  separat prüfen. Der lokale PC-Test weist diese Verbindung nicht nach.

Die PC-Tests allein weisen keine Kameraqualität oder Pi-Leistung nach. Für die inzwischen
ausgeführten realen Pi-Tests gilt der separate Testbericht; allgemeine Erkennungsqualität,
kalibrierte Greifpose und Hardwarebetrieb sind auch damit noch nicht nachgewiesen.

## Beteiligte für den nächsten gemeinsamen Test

| Person | Vorbereitung / Prüfung |
|---|---|
| Philipp | Build, Startkonfiguration, Kameragerät, Integrationstest und Ergebnisprotokoll |
| Student 2 | Erkennungsqualität mit echten Würfeln prüfen; Modellklasse und Schwellwert bestätigen |
| Student 3 | PickTarget-Verarbeitung, Dashboard, Zeitlimits und Verhalten bei STOP/RESET gemeinsam prüfen |
| Student 4 | Pixelboxen/Frame übernehmen; benötigte Kamera-Kalibrierung und Greifpose definieren |
