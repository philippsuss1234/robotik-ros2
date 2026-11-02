# ROS-2-Schnittstelle: Bildkoordinaten der Würfelerkennung

## Aufgabe Student 2
Die YOLO-Würfelerkennung bestimmt die Position des Würfels im Kamerabild und veröffentlicht die Ergebnisse über ROS 2.

## Topic für die Positionsdaten
Topic: /vision/detections
Nachrichtentyp: vision_msgs/msg/Detection2DArray

Wichtige Felder:
- detections[].bbox.center.position.x: X-Mittelpunkt in Pixeln
- detections[].bbox.center.position.y: Y-Mittelpunkt in Pixeln
- detections[].bbox.size_x: Breite in Pixeln
- detections[].bbox.size_y: Höhe in Pixeln
- detections[].results[].hypothesis.class_id: Objektklasse
- detections[].results[].hypothesis.score: Konfidenz

Koordinatensystem: Kamera-Bildkoordinaten
Bildursprung: oben links
X-Richtung: nach rechts
Y-Richtung: nach unten
Frame-ID: camera_optical_frame

## Separates Topic für die State Machine
Topic: /detected_object
Nachrichtentyp: std_msgs/msg/String

Beispiele:
- FOUND;class=Cube;confidence=0.85
- NOT_FOUND

## Test
Die Pixelkoordinaten wurden am 28.10.2026 erfolgreich getestet.
Beim Verschieben des Würfels änderten sich die X- und Y-Werte.

Testbefehl:
ros2 topic echo /vision/detections --once

## Abgrenzung zu Student 4
Student 2 liefert die Bildkoordinaten in Pixeln.
Die Transformation in Roboter-Basiskoordinaten,
Kamerakalibrierung und Posenberechnung übernimmt Student 4.

Die Bildkoordinaten sind keine Roboterkoordinaten.

## Namespace beim gemeinsamen Start

Die obigen absoluten Namen gelten beim Einzelstart ohne Namespace.
Der gemeinsame Start über team_pc.launch.py verwendet den Namespace /pc_demo:
Pixelkoordinaten kommen dann auf /pc_demo/vision/detections an, der Steuerungs-String
auf /pc_demo/detected_object. Student 4 muss den gleichen Namespace bzw. passende Remappings verwenden.

Der gemeinsame Livekamera-Test auf dem Pi vom 2. November ist unter
[PI_TEST_2026-11-02.md](../../docs/PI_TEST_2026-11-02.md) dokumentiert.
