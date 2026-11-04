# Projektaufbau

Stand: 4. November 2026. Der integrierte Kamerabetrieb wurde am 2. November auf dem Pi geprüft.

## Tatsächlich laufende Kamera-Demo

Logitech C270 → `cube_detection` mit YOLO → Erkennung → `project_control` → simulierte Bewegung/Greifer.
Das Dashboard zeigt Zustände und Fehler an und bietet START, STOP und RESET.

Der gemeinsame Launch `team_pc.launch.py` läuft auf PC und Pi im Namespace `/pc_demo`.
Kamera und Inference verwenden denselben Node; nur dieser öffnet das Kameragerät.
Student 2s Erkennung veröffentlicht sowohl 2D-Boxen für die weitere Verarbeitung als auch
den bestehenden FOUND/NOT_FOUND-String für Student 3s Steuerung.
Die eigene erfundene Erkennung des Bewegungs-Mocks ist in diesem Launch abgeschaltet.

| Verbindung | Topic / Dienst | Typ / Bedeutung |
|---|---|---|
| Kamera → Beobachter | `/pc_demo/camera/image_raw` | `sensor_msgs/msg/Image`, bgr8 |
| Erkennung → Student 4 | `/pc_demo/vision/detections` | `vision_msgs/msg/Detection2DArray`, Pixelboxen, Klasse und Score |
| Erkennung → Zustandsmaschine | `/pc_demo/detected_object` | `std_msgs/msg/String`, FOUND oder NOT_FOUND |
| Zustandsmaschine → Dashboard | `/pc_demo/system_state`, `/pc_demo/error_status`, `/pc_demo/process_message` | `std_msgs/msg/String` |
| Bedienung → Zustandsmaschine | `/pc_demo/start_cycle`, `/pc_demo/stop_cycle`, `/pc_demo/reset_cycle` | `std_srvs/srv/Trigger` |

Frames, Zeitstempel und QoS: [PC_INTEGRATION.md](PC_INTEGRATION.md).
Es werden noch keine kalibrierten Greifposen oder echten Kamera-Kalibrierungsmatrizen erzeugt.
Der simulierte Ready-Heartbeat bestätigt nur das laufende Simulationsprogramm.

## Verantwortungsbereiche

1. Philipp: Linux/ROS, Git, Netzwerkvorbereitung, Startkonfiguration, Kameraintegration, Schnittstellen und Tests.
2. Student 2: Erkennungsmodell und Würfelerkennung.
3. Student 3: Zustandsautomat und Bedienoberfläche.
4. Student 4: Kalibrierung, Umrechnung in Roboterkoordinaten sowie Bewegungs-/Greiferanbindung.

## Eigener typisierter Mock-Aufbau

`team_mock.launch.py` ist ein separater Test unter `/mock_v1` mit synthetischen Bildern,
festen Testposen und Mock-Action-Servern. Der Adapter verbindet die vorhandene String-Steuerung
mit `PickTargetArray`, `MoveToPose` und `SetGripper`.
Dieser Aufbau prüft den vorbereiteten Schnittstellenvertrag; die Livekamera-Demo verwendet
diese typisierten Bewegungs-Actions bisher nicht.

Vertrag, Einheiten und Mock-Testbefehle: [SCHNITTSTELLEN_V1.md](SCHNITTSTELLEN_V1.md).
Die festen Testposen sind keine Kamera-zu-Roboter-Kalibrierung.

## Nächster Ausbau für den echten Roboter

Kamera → Erkennung → kalibrierte Positionsberechnung → Ablaufsteuerung → echte Bewegung und Greifer.

Offen sind insbesondere Kamerakalibrierung, Roboterframe und TCP, validierte Greifposen,
Ablage/Home, tatsächliche Hardware-Rückmeldungen und die gemeinsame Erprobung im Labor.
Falls PC und Pi gemeinsam ROS-Nodes ausführen sollen, wird deren DDS-Verbindung separat geprüft.
Der vorhandene SSH-Zugriff und lokale Tests weisen diese Netzwerkkommunikation nicht nach.

[Aktueller Projektstand und Aufgaben](PROJEKTSTAND_2026-11-04.md) ·
[Pi-Testbericht](PI_TEST_2026-11-02.md)
