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
- Der gemeinsame Start verwendet standardmäßig den UR5e und den realen Greifer.
  `use_hardware:=false` schaltet für Simulationen und Integrationstests auf
  `project_control/mock_robot`; dessen erfundene Objekterkennung bleibt ausgeschaltet.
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

Der automatisierte Test startet ausdrücklich `use_hardware:=false`; er darf nicht mit
angeschlossener Hardware-Steuerung ausgeführt werden. Er erzeugt ein temporäres weißes Bild mit synthetischen RGB-Farbmarkierungen, lädt das
echte Team-Modell und prüft dessen Inference und ROS-Ausgaben sowie die affine Fünfpunktkalibrierung.
Für positive Erkennungen ersetzt er anschließend die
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

## Hardware-Dashboard starten

Vor dem ersten Hardwarestart muss die UR5e-Kinematik direkt von genau diesem
Robotercontroller ausgelesen werden. Das verhindert, dass UR-Treiber und MoveIt
mit der ungenauen Standardkinematik planen:

    mkdir -p "$HOME/.config/robotik_ros2"
    ros2 launch ur_calibration calibration_correction.launch.py robot_ip:=DEINE_UR5E_IP target_filename:="$HOME/.config/robotik_ros2/ur5e_kinematics.yaml"

Der Befehl liest die Kalibrierung aus, erteilt aber keinen Bewegungsbefehl. Beim
anschließenden Hardwarestart darf die UR-Warnung über abweichende Kinematik nicht
mehr erscheinen. Andernfalls nicht auf START drücken und erst die Kalibrierdatei
prüfen.

Ein normaler Hardwarestart mit Webcam und Dashboard (IP ersetzen):

    bash scripts/start_pc_demo.sh robot_ip:=DEINE_UR5E_IP

Mit einem Bild als Eingabe, weiterhin im normalen Hardwaremodus:

    bash scripts/start_pc_demo.sh robot_ip:=DEINE_UR5E_IP image_path:=/absoluter/pfad/wuerfel.jpg

Für eine Simulation ohne Hardware (z. B. Entwicklung/Integrationstests):

    bash scripts/start_pc_demo.sh use_hardware:=false

Das Startskript öffnet das Dashboard und beschränkt ROS-Discovery für diesen Prozess
auf LOCALHOST. Der Hardwaremodus ist Standard; ohne `robot_ip` bricht der Start ab.
Ohne die oben extrahierte Kalibrierdatei wird der Hardwarestart ebenfalls abgebrochen.
Nach erfolgreicher Kalibrierung führt START den normalen Pick-and-Place-Zyklus aus;
FINISHED -> RESET bereitet den nächsten vor.
Strg+C im zugehörigen Terminal beendet den gesamten Aufbau. Den Launch nur einmal starten.
Beendet sich der Detektor, werden auch die übrigen Demo-Prozesse beendet.
Die Bewegung beginnt nur nach Betätigung von START. Prüfe vor jedem Start die freie
Arbeitszelle und die Erreichbarkeit des Not-Halts. STOP ist kein Not-Halt.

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
| use_hardware | true | false nur für Simulation und automatisierte Integrationstests |
| workspace_x_min/max, workspace_y_min/max | -0.060/0.265, 0.200/0.660 | Grenzen der Target-Ausgabe in Metern; vor realer Nutzung festlegen |
| work_surface_z | -0.095 | Höhe der Arbeitsfläche im `base_link`, Meter |
| grasp_height | 0.02 | Greifpose über der Arbeitsfläche, Meter |
| marker_<farbe>_x_mm/y_mm | Werte siehe Tabelle unten | Gemessene X/Y-Koordinaten der Markierung im Roboterframe, Millimeter |
| marker_<farbe>_r/g/b | Werte siehe Tabelle unten | Gemessener RGB-Wert der jeweiligen Farbfläche (0–255) |
| marker_rgb_tolerance | 20 | Zulässige Abweichung je RGB-Kanal; hält die Farbbereiche getrennt |
| marker_min_area_px | 25 | Mindestfläche einer Farbkomponente im Bild |

## Tatsächliche Schnittstellen dieses Aufbaus

Alle Namen sind hier mit /pc_demo präfigiert.

| Topic | Typ | Verwendung |
|---|---|---|
| camera/image_raw | sensor_msgs/msg/Image | bgr8-Kamerabild bzw. wiedergegebenes Bild; Sensor-Data-QoS |
| vision/detections | vision_msgs/msg/Detection2DArray | Pixelboxen für den Kalibrier-Node |
| camera/camera_info | sensor_msgs/msg/CameraInfo | Kamerainformation; wird für die planare affine Fünfpunktabbildung nicht verwendet |
| pick_targets | project_interfaces/msg/PickTargetArray | Typisierte Greifziele für die Zustandsmaschine |
| system_state | std_msgs/msg/String | Zustand für Dashboard |
| error_status | std_msgs/msg/String | Fehlercode/-beschreibung |
| stop_confirmed | std_msgs/msg/Bool | Stillstandsbestätigung von Bewegungs- und Greiferadapter |

Bild und 2D-Erkennungen erhalten denselben Aufnahme-/Wiedergabezeitstempel und
camera_optical_frame. Box-Mittelpunkt und -Größe sind Pixel. Eine leere Detection2DArray
steht für keine Erkennung. Objekt-IDs gelten nur innerhalb einer Aufnahme; Tracking ist nicht implementiert.
Das aktuelle Modell enthält die Klasse Cube (ID 0); Klassennamen stammen aus dem Modell. Die Übergabe an die Steuerung verwendet den höchsten
gültigen Score und behält dessen Präzision bei.

Beim Start des Dashboards fordert der Dashboard-Node genau eine Kalibrierung an. Der
Kalibrier-Node sucht daraufhin im Kamerabild automatisch die roten, grünen, blauen,
türkisen und gelben Farbfelder. Für jedes Feld wird eine RGB-Box mit ±20 je Kanal
verwendet. Sobald alle fünf sichtbar sind, berechnet er daraus eine affine planare
Pixel-zu-Roboter-Abbildung mit allen fünf Korrespondenzen. Bis dahin veröffentlicht er keine Greifziele. Nach erfolgreicher
Kalibrierung wird sie nicht bei weiteren Bildern neu berechnet. Ein Neustart des Dashboards
fordert eine neue Kalibrierung an; beim gemeinsamen PC-Launch wird das Gesamtsystem beim
Schließen des Dashboards beendet und muss dafür erneut gestartet werden. Ohne Dashboard
(zum Beispiel `dashboard:=false`) erfolgt keine automatische Kalibrierung. Der ROS-Service
`calibrate_camera` kann die Kalibrierung ausdrücklich erneut anfordern.
Der Kalibrierstatus wird im Dashboard separat angezeigt. Die Würfelerkennung meldet
`BEREIT`, solange ein aktueller Bereitschafts-Heartbeat vorliegt und die letzte
Bildverarbeitung erfolgreich war; Kamerafehler, Inferencefehler oder ein veralteter
Heartbeat erscheinen als nicht bereit.

Die Koordinaten der Farbfelder sind in Millimetern im `base_link` angegeben und werden
intern in Meter umgerechnet. Die RGB-Werte sind am Kamerabild gemessene Referenzwerte.
Koordinaten und RGB-Werte lassen sich über `marker_<farbe>_x_mm`,
`marker_<farbe>_y_mm` und `marker_<farbe>_r/g/b` setzen:

| Farbfeld | X (mm) | Y (mm) | RGB |
|---|---:|---:|---|
| rot | -3.2 | 631 | (175, 75, 50) |
| grün | 170.9 | 417.3 | (120, 150, 60) |
| blau | 76.3 | 631 | (65, 85, 150) |
| türkis | 115.21 | 631 | (110, 190, 215) |
| gelb | 199.2 | 631 | (200, 200, 90) |

Die Arbeitsfläche liegt im `base_link` bei `Z = -0.095 m` (−95 mm). PickTargets erhalten
standardmäßig `Z = work_surface_z + grasp_height = -0.075 m`, also 20 mm über der Fläche.
Beide Werte sind über die Launch-Argumente `work_surface_z` und `grasp_height` in Metern
anpassbar.

Für jede Farbkomponente müssen alle drei RGB-Kanäle innerhalb des jeweiligen
Referenzwerts ± `marker_rgb_tolerance` liegen. Bei abweichender Beleuchtung können die
RGB-Referenzwerte, die Toleranz und `marker_min_area_px` als Launch-Argumente angepasst
werden; für Änderungen muss der Kalibrierknoten neu gestartet werden.
Nach erfolgreicher Kalibrierung gibt der Node die 3×3-Matrix für Pixel → `base_link`
im Log aus. Sie bildet Punkte auf der kalibrierten Arbeitsebene auf X/Y in Metern ab;
sie ist keine allgemeine 3D-Kamerakalibrierung und kompensiert keine Linsenverzeichnung.

Die affine Abbildung gilt nur für die Ebene der Platte; Objekte müssen auf derselben Ebene
liegen. Sie bildet Translation, Drehung, Skalierung und Scherung ab, aber keine perspektivische
Abbildung oder Linsenverzeichnung. Sie ist daher nur für eine passende Kameraperspektive
geeignet und ersetzt keine intrinsische Kamerakalibrierung. Die Fit-Abweichung an jedem der
fünf Referenzpunkte wird im Kalibrier-Log ausgegeben.
Die Arbeitsraumprüfung bleibt aktiv. Vor realer Nutzung müssen die Arbeitsraumgrenzen vom
Betreiber festgelegt und geprüft werden. Der PC-Launch verwendet `base_link` als Frame,
Bewegung und Greifer bleiben simuliert.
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
