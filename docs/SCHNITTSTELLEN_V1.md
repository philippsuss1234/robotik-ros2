# Gemeinsame Schnittstellen V1

Stand: 14. Oktober 2026. Implementierter Arbeitsentwurf für die vier Aufgabenbereiche.
Änderungen an Namen, Nachrichtentypen und Einheiten werden gemeinsam in diesem Dokument vereinbart.

**Einordnung am 4. November 2026:** Dieses Dokument beschreibt den typisierten Mock-Vertrag
unter `/mock_v1`. Der Livekamera-Aufbau läuft getrennt unter `/pc_demo` mit `cube_detection`,
Kalibrier-Node und typisierten `PickTargetArray`-Nachrichten an Student 3.
Er verwendet keine validierte Hardwarekalibrierung. Seine tatsächlichen Schnittstellen stehen in
[PC_INTEGRATION.md](PC_INTEGRATION.md), die Testergebnisse in [PI_TEST_2026-11-02.md](PI_TEST_2026-11-02.md).
Objekt-IDs des aktuellen Detektors gelten pro Bild; ein bildübergreifendes Tracking ist nicht implementiert.

## Aufgaben und Datenfluss

| Bereich | Eingabe | Ausgabe | Startpunkt im Code |
|---|---|---|---|
| Student 1: Kamera und Infrastruktur | Kameratreiber | `camera/image_raw`, `camera/camera_info` | `src/student1/project_bringup/` |
| Student 2: Bilderkennung | Kamerabild | `vision/detections` | `src/student2/project_vision/` |
| Student 4: Kalibrierung | Erkennung, Kalibrierung, TF | `pick_targets` | `src/student4/project_motion/` |
| Student 3: Ablauf und Oberfläche | Greifziele, Betriebsstatus | Bewegungs-/Greiferaufträge | vorhandenes `src/student3/` |
| Student 4: Ausführung | Bewegungs-/Greiferaufträge | Feedback, Ergebnis und Betriebsstatus | `src/student4/project_motion/` |

Kamera → Erkennung → Kalibrierung → Ablaufsteuerung → Bewegungs-/Greiferanbindung.

## Topics

Alle Namen sind relativ. Im gemeinsamen Test-Launch haben sie den Präfix `/mock_v1/`.
Für das spätere Laborsystem wird der Namespace `/robotik/` vorgeschlagen; die Umstellung erfolgt gemeinsam.

| Name | ROS-Typ | Sender → Empfänger | QoS |
|---|---|---|---|
| `camera/image_raw` | `sensor_msgs/msg/Image` | Student 1 → 2 | Sensor-Data-Profil: best effort, volatile, depth 5 |
| `camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Student 1 → 2 + 4 | reliable, transient local, depth 1 |
| `vision/detections` | `vision_msgs/msg/Detection2DArray` | Student 2 → 4 | reliable, volatile, depth 10 |
| `pick_targets` | `project_interfaces/msg/PickTargetArray` | Student 4 → 3 | reliable, volatile, depth 10 |
| `robot_ready` | `std_msgs/msg/Bool` | Student 4 → 3 | reliable, volatile, depth 10; alle 0,5 s |
| `system_state` | `std_msgs/msg/String` | Student 3 → Oberfläche | reliable, transient local, depth 1 |
| `error_status` | `std_msgs/msg/String` | Student 3 → Oberfläche | reliable, transient local, depth 1 |
| `process_message` | `std_msgs/msg/String` | Student 3 → Oberfläche | reliable, transient local, depth 1 |

Ein Sensor-Data-Subscriber kann einen reliable Bild-Publisher ebenfalls empfangen.
Zeitstempel von Bild, CameraInfo und Erkennung beziehen sich auf die gleiche Aufnahme.
`robot_ready` ist kein Verbindungsnachweis: Student 4 muss die tatsächlichen Betriebsbedingungen definieren.
Die vorhandene Steuerung verwirft einen Heartbeat nach 1,5 Sekunden und behandelt seinen Verlust während eines Zyklus als Fehler.

## Bildkoordinaten und Greifziele

Student 2 veröffentlicht je Aufnahme eine `Detection2DArray`, auch bei leerer Liste.
Die `header`-Felder der Array-Nachricht und jeder Detection werden aus dem Eingabebild übernommen.
`bbox.center.position.x/y` und `bbox.size_x/y` sind Pixel, `bbox.center.theta` ist Radiant.
`results[].hypothesis.class_id` ist eine vereinbarte Klassenbezeichnung; `score` liegt zwischen 0 und 1.
`Detection2D.id` identifiziert das Objekt möglichst über aufeinanderfolgende Bilder hinweg.
Ein 2D-Rahmen enthält noch keine kalibrierte Greifpose.

Student 4 erzeugt `PickTargetArray`. Die Bildmitte wird aus `CameraInfo` gelesen, wenn sie
zur aktuellen Bildgröße passt; andernfalls verwendet der Mock die Hälfte von Bildbreite und
-höhe. Die lineare Umrechnung bleibt ein Testwert, keine Hardwarekalibrierung:

- `header.stamp`: Aufnahmezeit des Quellbilds; nicht durch die Bearbeitungszeit ersetzen.
- `header.frame_id`: Koordinatensystem aller Greifposen.
- `is_mock`: Testdaten sind `true`; reale Daten müssen ausdrücklich `false` setzen.
- `targets[].detection_id`, `class_id`, `confidence`: Herkunft und Qualität.
- `targets[].grasp_pose`: TCP-Greifpose im MoveIt-Link `tool_tcp`, in Metern und mit normiertem Quaternion.
- Pose-Header und Array-Header haben denselben Frame und Zeitstempel.

Reale Frames: Kamera `camera_optical_frame` (x rechts, y nach unten, z vorwärts), Roboterframe vorläufig `base_link`.
Student 4 prüft diese Namen anhand des tatsächlichen UR-Treibers und liefert die kalibrierte TF-Beziehung.
`base` und `base_link` dürfen beim UR nicht stillschweigend als gleich behandelt werden.
Der PC-Launch berechnet eine affine planare Abbildung aus fünf RGB-Plattenmarkierungen mit
bekannten `base_link`-Koordinaten. Perspektivische Abbildung und Linsenverzeichnung werden
damit nicht kompensiert; Prüfung am realen Aufbau, Kamerahalterung und TCP-Definition bleiben
offen.

Im Beispiel werden ausschließlich `camera_mock_optical_frame` und `mock_base_link` verwendet.
Die feste Beispielpose ist keine Pixel-zu-Roboter-Kalibrierung.

## Actions: Bewegung und Greifer

| Name | Typ | Verantwortlich |
|---|---|---|
| `motion/move_to_pose` | `project_interfaces/action/MoveToPose` | Client Student 3, Server Student 4 |
| `gripper/set_state` | `project_interfaces/action/SetGripper` | Client Student 3, Server Student 4 |

`MoveToPose`: Zielpose mit Frame, `detection_id`, `velocity_scaling` in (0, 1] und `mock_mode`.
Student 4 bestimmt anhand der Pose einen zulässigen Pfad und übernimmt die Ausführung.
Die Testwerte für Ablage und Home sind Platzhalter und werden nicht an echte Hardware gesendet.
`SetGripper`: `OPEN=0`, `CLOSE=1`, `force_fraction` in `[0,1]` und `mock_mode`.
Für den Robotiq 2F-85 gibt es einen optionalen Hardware-Action-Server, der über das
Robotiq-URCap-TCP-Protokoll (Port 63352) mit der Steuerung kommuniziert. Er nimmt nur
`mock_mode=false` an und aktiviert den Greifer nicht selbst. Die Demos behalten weiterhin
ihren Mock-Greifer; `control_mock_bridge` verwendet standardmäßig weiterhin
`mock_mode=true`. Für eine spätere reale Einbindung kann der Parameter ausdrücklich auf
`false` gesetzt und der Action-Name auf den Hardware-Server remappt werden.
Wenn Hardware und Greifer aktiviert sind und der URCap aktiv sowie fehlerfrei ist,
veröffentlicht der Server die gemessene Fingerstellung unabhängig von einem Auftrag als
`robotiq_85_left_knuckle_joint` auf `/joint_states`; bei fehlender Rückmeldung wird
kein neuer Gelenkwert publiziert und der Fehler protokolliert.

Beide Actions liefern Fortschritt von 0 bis 1 und eine lesbare Phase.
Erfolg erfordert den Action-Status `SUCCEEDED`, `success=true` und `error_code=OK`.
Ein Abbruch wird über die ROS-Action-Cancel-Anfrage angefordert und muss vom Server quittiert werden.
Jeder Auftrag besitzt automatisch eine ROS-Goal-UUID; Ergebnisse werden dem zugehörigen Auftrag zugeordnet.

Student 4 implementiert vor echter Ausführung Frame-/Poseprüfung, Arbeitsraum, Kollisionen,
Singularitäten, Geschwindigkeit und Greifergrenzen sowie das abgestimmte Testverfahren.
Der Mock-Server nimmt nur Mock-Aufträge an und hat keinen UR-Treiber oder Netzwerkzugang zum Roboter.

## Dienste und Zustände der vorhandenen Steuerung

`start_cycle`, `stop_cycle`, `reset_cycle`: `std_srvs/srv/Trigger`.
Die Antwort quittiert Start/Stopp/Reset; sie ist keine Bestätigung eines vollständigen Greifvorgangs.
Zustände: `IDLE`, `SEARCH_OBJECT`, `MOVE_TO_OBJECT`, `GRIP_OBJECT`, `MOVE_TO_TARGET`,
`RELEASE_OBJECT`, `RETURN_HOME`, `FINISHED`, `STOPPED`, `ERROR`.

Die Zustandsmaschine verwendet typisierte Greifziele; `RobotMotionNode` übersetzt die Bewegungs-
Befehle in `MoveToPose`, und `control_mock_bridge` übersetzt Greiferbefehle in `SetGripper`.
Beide Adapter ignorieren verspätete Ergebnisse nach STOP und veröffentlichen separate
Stillstandsquittierungen. Neue Ziele sind höchstens 2 Sekunden alt; mehr als 0,1 Sekunden in der
Zukunft wird verworfen. Die Mindestkonfidenz beträgt im Beispiel 0,70.

STOP fordert den Abbruch von Bewegung und Greifer an. RESET aus `STOPPED` oder `ERROR` bleibt
gesperrt, bis beide Adapter `motion_stopped` beziehungsweise `gripper_stopped` bestätigen;
`robot_ready` ersetzt diese Quittierung nicht.

Der Adapter ist ausschließlich für den Mock-Test. Ein Software-Stopp ersetzt keinen Not-Halt.

## Sofort gemeinsam testen

Im Ubuntu-24.04-Terminal:

```bash
cd ~/robotik_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch project_bringup team_mock.launch.py
```

Im zweiten Terminal nach Laden beider `setup.bash`-Dateien:

```bash
ros2 topic list
ros2 interface show project_interfaces/msg/PickTargetArray
ros2 service call /mock_v1/start_cycle std_srvs/srv/Trigger '{}'
ros2 topic echo /mock_v1/system_state
```

Der gemeinsame Test durchläuft Erkennung, Bewegung und Greifen mit synthetischen Daten bis `FINISHED`.
Optional: `ros2 launch project_bringup team_mock.launch.py dashboard:=true` startet auch die vorhandene Oberfläche.
Der Launch startet keinen echten Roboter. Den bestehenden `mock_robot` nicht zusätzlich im gleichen Namespace starten.

## Netzwerk und offene Absprachen

Alle Entwickler verwenden ROS 2 Jazzy. PC und Pi erhalten dieselbe `ROS_DOMAIN_ID`,
zunächst 42, vorbehaltlich der Vergabe im Labor. Andere Gruppen brauchen andere IDs.
Die tatsächliche Verbindung zwischen WSL, Pi und Labornetz wird nach dem Pi-Start separat geprüft.
Ein lokaler Mock-Test beweist noch keinen Datenaustausch über das Netzwerk.

Noch mit den Studenten abzustimmen: Klassenliste, Kamera/Greifer, Frames, Greifpose/Anfahrpfad,
Ablage und Home, Latenz-/Konfidenzgrenzen, Sicherheitsfreigabe und Hardware-Reset.

## Nachweis

Der PC-Build und die Integrationstests sind in [TESTERGEBNISSE_V1.md](TESTERGEBNISSE_V1.md) dokumentiert.

## Ergänzung vom 27. Oktober 2026

Der aktuelle `cube_detection`-Node veröffentlicht `camera/image_raw` und
`vision/detections` mit dem echten/virtuellen Aufnahmezeitstempel. Der Kalibrier-Node erzeugt
daraus `pick_targets`; der PC-Launch verwendet `/pc_demo`, simuliert Bewegung/Greifer und
erzeugt keine validierten Hardwareposen.
Siehe [PC_INTEGRATION.md](PC_INTEGRATION.md).
Die festen Greifposen und typisierten Mock-Actions des bisherigen `/mock_v1`-Tests
bleiben ein eigener Testaufbau und werden nicht mit den Kameraergebnissen vermischt.
