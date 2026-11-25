# Projektaufbau

Stand: 4. November 2026. Der integrierte Kamerabetrieb wurde am 2. November auf dem Pi geprüft.

## Tatsächlich laufende Kamera-Demo

Logitech C270 → `cube_detection` mit YOLO → Erkennung → `project_control` → simulierte Bewegung/Greifer.
Das Dashboard zeigt Zustände und Fehler an und bietet START, STOP und RESET.

Der gemeinsame Launch `team_pc.launch.py` läuft standardmäßig mit simuliertem Roboter im
Namespace `/pc_demo`. Für den realen Einzeltest kann ausdrücklich
`hardware_single_test:=true robot_ip:=...` gesetzt werden; dann ersetzt der Hardware-
Einzeltest den Mock-Aufbau und startet sein eigenes Dashboard.
Kamera und Inference verwenden denselben Node; nur dieser öffnet das Kameragerät.
Die 2D-Boxen werden vom Kalibrier-Node in typisierte `PickTargetArray`-Nachrichten
umgewandelt und von der Zustandsmaschine verwendet. Eine parallele FOUND/NOT_FOUND-
String-Schnittstelle wird dafür nicht verwendet.

| Verbindung | Topic / Dienst | Typ / Bedeutung |
|---|---|---|
| Kamera → Beobachter | `/pc_demo/camera/image_raw` | `sensor_msgs/msg/Image`, bgr8 |
| Erkennung → Student 4 | `/pc_demo/vision/detections` | `vision_msgs/msg/Detection2DArray`, Pixelboxen, Klasse und Score |
| Erkennung → Kalibrierung | `/pc_demo/vision/detections` | `vision_msgs/msg/Detection2DArray`, Pixelboxen |
| Kalibrierung → Zustandsmaschine | `/pc_demo/pick_targets` | `project_interfaces/msg/PickTargetArray`, Mock-Pose und Metadaten |
| Zustandsmaschine → Dashboard | `/pc_demo/system_state`, `/pc_demo/error_status`, `/pc_demo/process_message` | `std_msgs/msg/String` |
| Bedienung → Zustandsmaschine | `/pc_demo/start_cycle`, `/pc_demo/stop_cycle`, `/pc_demo/reset_cycle` | `std_srvs/srv/Trigger` |

Frames, Zeitstempel und QoS: [PC_INTEGRATION.md](PC_INTEGRATION.md).
Beim PC-Launch fordert das Dashboard einmal beim Start eine planare affine
Fünfpunktabbildung aus den RGB-Farbmarkierungen der Kalibrierplatte an; weitere Kamerabilder lösen keine
Neukalibrierung aus. Intrinsische Kameraparameter, TCP und echte Greifposen sind damit
weiterhin nicht kalibriert.
Der simulierte Ready-Heartbeat bestätigt nur das laufende Simulationsprogramm.

## Verantwortungsbereiche

1. Philipp: Linux/ROS, Git, Netzwerkvorbereitung, Startkonfiguration, Kameraintegration, Schnittstellen und Tests.
2. Student 2: Erkennungsmodell und Würfelerkennung.
3. Student 3: Zustandsautomat und Bedienoberfläche.
4. Student 4: Kalibrierung, Umrechnung in Roboterkoordinaten sowie Bewegungs-/Greiferanbindung.

## Eigener typisierter Mock-Aufbau

`team_mock.launch.py` ist ein separater Test unter `/mock_v1` mit synthetischen Bildern,
Mock-Kalibrierung und Mock-Action-Servern. Die Zustandsmaschine nutzt `PickTargetArray`;
`RobotMotionNode` und der Greiferadapter verbinden ihre Befehle mit `MoveToPose` und
`SetGripper`. Die Livekamera-Demo nutzt weiterhin simulierte Bewegungs- und Greiferstatus.

Vertrag, Einheiten und Mock-Testbefehle: [SCHNITTSTELLEN_V1.md](SCHNITTSTELLEN_V1.md).
Die festen Testposen sind keine Kamera-zu-Roboter-Kalibrierung.

## UR5e-Planung ohne Hardware

`project_motion ur5e_moveit_mock.launch.py` startet das UR5e-Modell und MoveIt 2 mit
`use_mock_hardware:=true`. Damit lassen sich IK und Bewegungsplanung offline untersuchen;
dieser Launch verbindet sich nicht mit einem realen Roboter und simuliert keine vollständige
Physik. Er enthält noch nicht die projektspezifische Trajektorien-Sicherheitsprüfung.

Für die Verbindung einer Zielpose mit einer MoveIt-Planung:

```bash
ros2 launch project_motion ur5e_vision_planner_mock.launch.py
```

Der `vision_motion_planner` hört in `/pc_demo` auf `pick_targets` und `motion_command`.
Bei `MOVE_TO_OBJECT` plant er mit `MoveGroupSequence` sieben Armzielstufen:
Vorgriff, Greifen, Anheben, Vor-Ablage, Ablage, Rückzug und Home. Die Ablagepose,
Anfahrhöhe und Home-Gelenkstellung sind Konfiguration; fehlen sie oder liegen Wegpunkte
außerhalb des Arbeitsraums, wird die Planung abgelehnt. Die Arbeitsraumgrenzen sind ein
planerisches Begrenzungsfeld, noch keine Hindernis-/Tischgeometrie. MoveIt darf diese
Stufen zu einer durchgehenden Armtrajektorie zusammenfassen. Die Mock-Launchwerte,
einschließlich der erweiterten Pose-Toleranzen und Planungszeit, dienen nur dem
Funktionstest. Auch das Mock-Workspace-Feld ist erweitert, damit die simulierte Home-Pose
innerhalb des Suchraums liegt. Keine dieser Werte ist für die reale Arbeitszelle validiert.

Die Planung läuft mit `plan_only`; MoveIt stellt die Trajektorien zur Anzeige bereit.
Es gibt keine Ausführung und keinen Erfolg an die Zustandsmaschine. Greiferaktionen,
Gripper-Collision-Geometry und der projektspezifische Singularitäts-/Trajektorienfilter
fehlen weiterhin. Der Mock-Launch verwendet ausdrücklich synthetische Ablage-/Home-Werte
und akzeptiert Mock-Targets; diese Werte dürfen nicht für Hardware übernommen werden.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch project_motion ur5e_moveit_mock.launch.py
```

## Isolierter UR5e-Hardwareadapter

`src/student4/project_hardware/` enthält einen getrennten Bewegungs-Action-Server für
`MoveToPose`. Er wird von keinem Team-Launch gestartet und kommuniziert nur über den
Action-Vertrag aus `project_interfaces`. Der Aktionsname lautet
`/hardware/motion/move_to_pose`; die bestehende Steuerung ist noch nicht darauf remappt.
Der Greifer-Action-Server ist ebenso getrennt und wird nur über `enable_gripper:=true`
gestartet.

Der sichere Offline-Start:

```bash
ros2 launch project_hardware ur5e_hardware.launch.py
```

Verbindung zum realen Treiber und Bewegungsfreigabe sind nach Betreiberbestätigung
standardmäßig aktiv. Eine gültige `robot_ip` muss beim Hardwarestart angegeben werden.
Die Kollisionsgeometrie wurde vom Betreiber am realen Aufbau geprüft und bestätigt;
deshalb ist auch diese Freigabe voreingestellt.
Die in `config/ur5e_safety.yaml`
eingetragenen Arbeitsraumgrenzen (X −0,060…0,265 m, Y 0,200…0,660 m,
Z −0,095…0,200 m) wurden vom Betreiber als passend für den realen Roboter bestätigt,
hier aber nicht am Aufbau verifiziert. Vor jedem Bewegungsauftrag fügt der Motion-Server
eine horizontale Kollisionsfläche bei Z = −0,095 m in `base_link` in MoveIt ein und
lehnt Ziele ab, deren Toleranzbereich diese Fläche berührt. Die Fläche bildet den Tisch
als unendlich in X/Y ab; Lage und Achse wurden vor Ort bestätigt. Sie bildet keine
Tischkanten oder sonstigen Zellenhindernisse ab. Der Kameraständer wird zusätzlich als
Zylinder mit 10 mm Durchmesser bei X = 0,3235 m, Y = 0,508 m und Z = −0,095…0,570 m
modelliert. Er liegt außerhalb der TCP-X-Grenze, bleibt aber als mögliches Hindernis für
Roboterarmelemente in der Szene. Der 10-mm-Halter ist mit einem vertikalen Abschnitt bis
Z = 0,645 m und einem X-parallelen Abschnitt bei Y = 0,508 m zur Kamera modelliert.
Das Kameragehäuse ist zusätzlich als achsparalleler Würfel mit 100 mm Kantenlänge bei
X = 0,112 m, Y = 0,555 m, Z = 0,645 m modelliert. Der Sockel ist laut Betreiber in den
Tisch integriert. Die bestätigte Kollisionsszene bildet keine Tischkanten oder sonstigen
nicht modellierten Zellenhindernisse ab. Die Geschwindigkeitsskalierung ist auf höchstens
10 %, die Beschleunigungsskalierung weiterhin auf höchstens 5 % begrenzt.
Das sind Software-Sperren, kein Sicherheits- oder Not-Halt-System. Die Kollisionsgeometrie
und die übrigen Sicherheitsbedingungen wurden vom Betreiber bestätigt; die Freigaben
sind dauerhaft als aktiv konfiguriert. Der offizielle Treiber erfordert außerdem das
External-Control-URCap und einen
passenden Remote-Control-/Controller-Aufbau auf dem Teach-Pendant.

Der optionale Action-Server `robotiq_2f85_urcap_server`
verwendet jetzt den URCap-TCP-Endpunkt auf Port 63352 und den bestehenden
`project_interfaces/SetGripper`-Vertrag. Er ist in `ur5e_hardware.launch.py` nur mit
`enable_hardware:=true enable_gripper:=true` aktiv; der Greifer bleibt standardmäßig aus.
Der Treiber aus dem verlinkten `robotiq-ros`-Repository arbeitet stattdessen als
`ros2_control`-Treiber über Modbus RTU und ist ein separater Hardwarepfad.
Die Mock-Demos behalten ihren simulierten Greifer. Der Adapter aktiviert den Greifer nicht
selbst und setzt einen bereits aktiven Robotiq-Greifer sowie ein laufendes URCap-Programm
voraus. Die angegebene PolyScope-/Controller-Version ist noch nicht mit dem installierten
Robotiq-URCap am Roboter validiert; dessen genaue Version muss vor einem Hardwaretest
festgehalten werden.

Der optionale Hardwarestart (nicht für Demos; reale Hardware) lautet:

```bash
ros2 launch project_hardware ur5e_hardware.launch.py \
  enable_hardware:=true enable_gripper:=true robot_ip:=192.0.2.1
```

`192.0.2.1` ist eine Dokumentationsadresse und muss durch die Controller-IP ersetzt werden.
Der Action-Server liegt dann unter `/hardware/gripper/set_state` (oder unter dem
Namen aus `gripper_action_name`). Der Robotiq muss bereits am Teach-Pendant aktiviert
sein; der URCap-Befehlspfad benötigt ein laufendes URCap-Programm. Die Softwareangaben
für den UR5e sind Baseline 12.12.718, PolyScope 74.20.309, Controller 71.7.49,
Firmware 43.10.113 und Platform 0.1.1. Die URCap-Version selbst ist noch nicht
bekannt und die Kombination ist nicht am Gerät getestet.

Für den UR5e-Hardwarestack wird die offizielle `robotiq_description`-Geometrie in
die URDF eingebunden. Der zusätzliche feste MoveIt-Link `tool_tcp` liegt laut
Betreiberangabe 179 mm auf der lokalen −Z-Achse des Flansches; seine Achsen sind
im Modell parallel zu den Flanschachsen. Planungsgruppe, Motion-Server und
Vision-Planer verwenden diesen Link als Ziel. Das Robotiq-Modell
ist um 180° um X gedreht, damit seine Finger in Richtung −Z zeigen. Diese
Montageorientierung ist eine Modellannahme und muss am realen Aufbau geprüft werden.
Die Gripper-`ros2_control`-Schnittstelle ist absichtlich nicht in den UR-Treiber
eingebunden. Stattdessen liest der URCap-Action-Server bei `enable_gripper:=true`
den gemessenen `POS`-Wert und veröffentlicht das linke Knöchelgelenk periodisch als
partielle `sensor_msgs/JointState`-Nachricht auf `/joint_states`. MoveIt und der
`robot_state_publisher` können damit die Gelenkstellung und deren Mimic-Links
aktualisieren. Die Skalierung folgt der Robotiq-Treiberkonvention: Rohwerte 3…230
entsprechen 0…0,7929 rad; Werte außerhalb des nutzbaren Wegs werden begrenzt.
Bis diese Rückmeldung, TCP, Ausrichtung und Kollisionsszene vor Ort validiert sind,
bleiben sämtliche Bewegungsfreigaben geschlossen.

Der direkte `urscript_interface/script_command`-Weg wird nicht verwendet: Der UR-Treiber
dokumentiert, dass dadurch das laufende External-Control-Programm stoppt.

## Isolierter Würfel-Positionsversuch

`project_motion ur5e_cube_position_test.launch.py` startet Kameraerkennung,
Marker-Kalibrierung, den Hardwareadapter und einen separaten manuellen Testclient.
Zusätzlich startet der Launch standardmäßig das Dashboard (`launch_dashboard:=true`).
Der Pick-and-Place-Automat wird nicht gestartet; der Launch erzwingt
`enable_gripper:=false`. Die Hardware-, Bewegungs-, Sicherheits- und
Kollisionsmodellfreigaben sind nach Betreiberbestätigung standardmäßig aktiv;
zum Start ist weiterhin eine gültige `robot_ip` erforderlich.
Auch nach einer erfolgreichen Kalibrierung fährt der Roboter nicht automatisch los:
der Dashboard-Einzeltestbutton wird erst bei abgeschlossener Kalibrierung,
aktueller Vision-Rückmeldung, verfügbarem Test-Service und sichtbarer
`/hardware/motion/move_to_pose`-Action aktiviert. Vor der Anforderung erscheint
eine Bestätigungsabfrage; der Testclient prüft anschließend frische Erkennung,
Arbeitsraum und Hardwarefreigaben erneut.

```bash
ros2 launch project_motion ur5e_cube_position_test.launch.py \
  robot_ip:=DEINE_UR5E_IP
ros2 topic echo /calibration_status
ros2 topic echo /pick_targets
ros2 topic echo /cube_position_test_status
```

Der Dashboard-Button löst denselben `/move_to_cube_test`-Service wie ein manueller
ROS-Aufruf aus. Während der Anfahrt schaltet der Dashboard-STOP auf
`/stop_cube_test`; das bleibt ein Software-Abbruch und ersetzt keinen Not-Halt.
Für Terminals ohne grafisches Display kann das Dashboard mit
`launch_dashboard:=false` deaktiviert und der Service manuell aufgerufen werden.

Das Ziel liegt standardmäßig 10 cm über der errechneten Greifpose. Die Greifpose
selbst setzt ihre Höhe aus `work_surface_z` und `grasp_height` zusammen; die
planare affine Kalibrierung bestimmt nur X/Y, nicht die Höhe. Der TCP soll daher
über dem Würfel halten, nicht zugreifen. `/stop_cube_test` fordert einen
ROS-Softwareabbruch an und ersetzt keinen Not-Halt.

Roboter, Werkzeug/TCP und Zelle wurden vom Betreiber geprüft; Tischfläche und Kamerahalter
sind nach den bestätigten Maßen modelliert. Weitere Zellenhindernisse sind nicht enthalten. Die
Launch-Argumente `enable_hardware`, `enable_motion`, `safety_setup_confirmed` und
`planning_scene_confirmed` stehen aufgrund der Betreiberbestätigungen standardmäßig
auf `true`. Der Roboter fährt dadurch nicht automatisch los: Die Anfahrt erfordert
weiterhin eine aktuelle Kalibrierung und Erkennung sowie die bewusste Bestätigung
über den Dashboard-Einzeltestbutton. Diese dauerhaften Softwarefreigaben ersetzen
keine erneute Kontrolle, dass die Zelle frei und der Not-Halt erreichbar ist.

## Nächster Ausbau für den echten Roboter

Kamera → Erkennung → kalibrierte Positionsberechnung → Ablaufsteuerung → echte Bewegung und Greifer.

Offen sind insbesondere die Prüfung der Fünfpunktkalibrierung am realen Aufbau, Roboterframe
und TCP, validierte Greifposen, Ablage/Home und die gemeinsame Erprobung im Labor.
Falls PC und Pi gemeinsam ROS-Nodes ausführen sollen, wird deren DDS-Verbindung separat geprüft.
Der vorhandene SSH-Zugriff und lokale Tests weisen diese Netzwerkkommunikation nicht nach.

[Aktueller Projektstand und Aufgaben](PROJEKTSTAND_2026-11-04.md) ·
[Pi-Testbericht](PI_TEST_2026-11-02.md)
