# Schnittstellenvertrag `project_control`

Status: Arbeitsentwurf fuer Mock-Tests. Vor Hardwarebetrieb muessen Student 2 und 4 die markierten Punkte bestaetigen und die Demo-Strings durch typisierte ROS-Nachrichten beziehungsweise Actions ersetzen.

Paket-Maintainer und Lizenz in `src/student3/package.xml` sind noch Projekt-Platzhalter und muessen vor einer Veroeffentlichung festgelegt werden.

## Demo-Topics

Alle Namen sind relativ und folgen dem ROS-Namespace des Nodes. Im Mock-Launch liegen sie unter `/mock/`; ohne Namespace beispielsweise unter `/`.

| Topic | Typ | Richtung | Inhalt | Verantwortung |
|---|---|---|---|---|
| `vision/detections` | `vision_msgs/Detection2DArray` | Erkennung → Kalibrierung | Pixelboxen, Klasse, Konfidenz und Bildzeitstempel | Student 2 |
| `pick_targets` | `project_interfaces/PickTargetArray` | Kalibrierung → Zustandsmaschine/Bewegungsadapter | Pose, Frame, ID, Klasse, Konfidenz und Quellzeitstempel | Student 4 |
| `robot_ready` | `std_msgs/Bool` | Roboteranbindung → Steuerung/Dashboard | Heartbeat; `true` nur bei sicherer Befehlsbereitschaft | 🟦 Student 4: reale Betriebs-/Freigabebedingungen definieren |
| `motion_command` | `std_msgs/String` | Steuerung → Roboteranbindung | `MOVE_TO_OBJECT`, `MOVE_TO_TARGET`, `RETURN_HOME`, `STOP` | 🟦 Student 4: durch Bewegungs-Action mit Ziel, Abbruch und Ergebnis ersetzen |
| `motion_status` | `std_msgs/String` | Roboteranbindung → Steuerung | `SUCCEEDED` oder `FAILED: ...` | 🟦 Student 4: Actions-Ergebnis statt freiem Text verwenden |
| `motion_stopped` | `std_msgs/Bool` | Bewegungsadapter → Steuerung | `true` erst nach terminalem Action-Ergebnis oder wenn keine Bewegung aktiv war | Student 4 |
| `gripper_command` | `std_msgs/String` | Steuerung → Greifer | `OPEN`, `CLOSE`, `STOP` | 🟦 Student 4: durch Greifer-Action/Schnittstelle ersetzen |
| `gripper_status` | `std_msgs/String` | Greifer → Steuerung | `SUCCEEDED` oder `FAILED: ...` | 🟦 Student 4: typisiertes Ergebnis verwenden |
| `gripper_stopped` | `std_msgs/Bool` | Greiferadapter → Steuerung | `true` nach bestätigtem Abschluss/Abbruch | Student 4 |
| `system_state` | `std_msgs/String` | Steuerung → Dashboard | Zustand aus `State` | Student 3 |
| `error_status` | `std_msgs/String` | Steuerung → Dashboard | leer oder Fehlercode und Beschreibung | Student 3 |
| `process_message` | `std_msgs/String` | Steuerung → Dashboard | lesbare Ablaufmeldung | Student 3 |
| `stop_confirmed` | `std_msgs/Bool` | Steuerung → Dashboard | `true`, wenn Bewegung und Greifer Stillstand bestätigt haben | Student 3 |

Die drei Dashboard-Services heissen `start_cycle`, `stop_cycle` und `reset_cycle`; im Prototyp verwenden sie `std_srvs/Trigger`.

## Verbindliche Punkte vor echter Hardware

- **Student 2 + 4:** Objekt-ID/Klasse, Pose, Einheiten, `frame_id`, Zeitstempel, Konfidenz und Umgang mit veralteten Erkennungen festlegen. Die aktuelle Pose-Transformation ist weiterhin ein Mock und kann keinen echten Roboter steuern.
- **Student 4:** Bewegungs- und Greifer-Actions mit Zieltyp, Erfolgs-/Fehlercodes, Abbruchquittierung und eindeutiger Goal-ID festlegen. Freie `String`-Ergebnisse haben keine Goal-ID; verspaetete Ergebnisse koennen deshalb nicht sicher einem Auftrag zugeordnet werden.
- **Student 4:** `robot_ready=true` darf nur bei bestaetigtem, sicherem Anlagenzustand gelten. Der Bool-Heartbeat muss regelmaessig, standardmaessig innerhalb von 1,5 Sekunden, eintreffen. Netzwerkverbindung allein ist keine Freigabe.
- **Student 3 + 4:** RESET aus `STOPPED` oder `ERROR` ist gesperrt, bis `motion_stopped` und `gripper_stopped` beide bestaetigt sind. `robot_ready` ersetzt diese Quittierungen nicht.
- **Alle:** Topics, Typen, QoS, ROS-Distro und Parameter in `docs/ARCHITEKTUR.md` verbindlich eintragen.

## Sicherheit

`STOP` ist ein Software-Stopp und kein Not-Halt. Weder Dashboard noch State Machine ersetzen die unabhaengige Sicherheitskette des Roboters. Den Mock-Launch niemals als Sicherheitsnachweis oder als Roboteranbindung behandeln.