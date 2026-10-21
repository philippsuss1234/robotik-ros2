# Cube Detection – ROS 2

Dieses Paket ist für die kamerabasierte Würfelerkennung im Robotikprojekt vorgesehen.

## Ziel

- Würfel mit einem trainierten YOLO-Modell erkennen.
- Bilder einer USB-Webcam verarbeiten.
- Erkannte Würfel über ein ROS-2-Topic veröffentlichen.
- Die Integration mit der bestehenden Robotersteuerung vorbereiten.

## Hardware und Software

- Raspberry Pi 5 mit 8 GB RAM
- ROS 2 Jazzy
- Logitech USB-Webcam
- Trainiertes YOLO-Modell: `cube_detector_best.pt`

## Status

Die YOLO-Erkennung wurde bereits trainiert und mit Testbildern überprüft. Der ROS-2-Knoten und die Anbindung an die bestehende Steuerung müssen noch umgesetzt und getestet werden.

**Hinweis:** Das Nachrichtenformat und die Übertragung der Würfelposition müssen vor dem Betrieb mit dem echten Roboter abgestimmt werden.
