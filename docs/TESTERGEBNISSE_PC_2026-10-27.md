# PC-Integration: Testergebnis vom 27. Oktober 2026

Umgebung: Ubuntu 24.04 / WSL 2, ROS 2 Jazzy, Python 3.12, CPU.
Alle sechs ROS-Pakete wurden gemeinsam gebaut.

## Bestätigt

- Neuer gemeinsamer Launch mit installiertem Team-Modell; Bildpfad mit Leerzeichen funktioniert.
- Echter Modelllauf auf einem erzeugten Leerbild: keine Erkennung bei der getesteten Einstellung.
- Kontrollierte positive YOLO-Antworten werden zu ROS-Pixelboxen und dem bestehenden FOUND-String.
- Der Bewegungs-Mock liefert bei deaktivierter eigener Erkennung keine künstlichen FOUND-Nachrichten.
- Zu niedrige Konfidenz wird herausgefiltert. Ohne Objekt erreicht die Steuerung E002.
- Zwei vollständige Zyklen mit Reset dazwischen enden in FINISHED.
- STOP hält den Ablauf in STOPPED; RESET stellt IDLE wieder her.
- Dashboard startet im gleichen Namespace und empfängt den Testablauf.
- Fehlerhafte Startargumente und fehlende Bilddateien hinterlassen keine Hintergrund-Nodes.
- Bisheriger typisierter Mock-Integrationstest: alle sechs Prüfungen bestanden.
- Student 3s bestehende Zustandslogik: alle vier Unit-Tests bestanden.
- rosdep bestätigt alle Systemabhängigkeiten; pip check meldet keine fehlerhaften Python-Abhängigkeiten.
- Das Vision-Installationsskript wurde erneut erfolgreich ausgeführt.

Befehle und genaue Abgrenzung der erzeugten Testdaten:
[PC_INTEGRATION.md](PC_INTEGRATION.md).

## Noch offen

Keine echten Würfelfotos verfügbar. Positive Erkennung, Trefferquote, Kamerazugriff,
ARM64-Vision-Abhängigkeiten und Laufzeit auf dem Pi sind noch nicht bestätigt.
PC-Pi-DDS, Kalibrierung und echte Roboterbewegungen sind ebenfalls nicht Bestandteil dieser Prüfung.
