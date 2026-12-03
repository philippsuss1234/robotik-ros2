# Integrationstest Würfelerkennung – 28.10.2026

System: Ubuntu, ROS 2 Jazzy
Komponenten: YOLO-Würfelerkennung, State Machine, Mock-Roboter

## Test 1: Ohne Würfel
- Kamera/Erkennung veröffentlicht keine gültigen PickTargets.
- State Machine wartet auf eine Würfelerkennung.
- Nach Ablauf des Zeitlimits erscheint Fehler E002.
- Ergebnis: Erfolgreich.

## Test 2: Mit Würfel
- Erkennung veröffentlicht eine 2D-Box; Kalibrierung wandelt sie in ein PickTarget mit
  ca. 85 % Konfidenz um.
- State Machine verarbeitet das PickTarget.
- Simulierter Pick-and-Place-Zyklus erreicht FINISHED.
- Dashboard meldet keinen Fehler.
- Ergebnis: Erfolgreich.

## Hinweis
Der Mock-Roboter erzeugt keine künstlichen Erkennungen. Die FSM erhält Objektdaten nur über
das typisierte `pick_targets`-Topic.

Die tatsächliche Bewegung des UR5 wurde nicht getestet.
