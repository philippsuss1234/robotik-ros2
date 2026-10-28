# Integrationstest Würfelerkennung – 28.10.2026

System: Ubuntu, ROS 2 Jazzy
Komponenten: YOLO-Würfelerkennung, State Machine, Mock-Roboter

## Test 1: Ohne Würfel
- Kamera veröffentlicht NOT_FOUND.
- State Machine wartet auf eine Würfelerkennung.
- Nach Ablauf des Zeitlimits erscheint Fehler E002.
- Ergebnis: Erfolgreich.

## Test 2: Mit Würfel
- Kamera veröffentlicht FOUND;class=Cube mit ca. 85 % Konfidenz.
- State Machine verarbeitet die Würfelerkennung.
- Simulierter Pick-and-Place-Zyklus erreicht FINISHED.
- Dashboard meldet keinen Fehler.
- Ergebnis: Erfolgreich.

## Hinweis
Der Mock-Roboter wurde mit einer Topic-Umleitung gestartet,
damit er keine künstlichen Würfelerkennungen an /detected_object sendet.

Die tatsächliche Bewegung des UR5 wurde nicht getestet.
