# Zusammengeführter PC-Test – 27. Oktober 2026

Dieser Ordner ist der gemeinsame Einstieg für den getesteten Stand von Kamera-/YOLO-Erkennung,
State Machine, Dashboard und simulierter Bewegung.

**Teststand:** pc-test-2026-10-27
**Code-Commit:** 21daeb1d5967c005136d8697a9fce00c7693859c
**Umgebung:** Ubuntu 24.04 / WSL 2, ROS 2 Jazzy, Python 3.12.

## Den gesamten getesteten Code herunterladen

[Vollständiger Code als ZIP](https://github.com/philippsuss1234/robotik-ros2/archive/refs/tags/pc-test-2026-10-27.zip)
[Festgeschriebener Code-Stand auf GitHub](https://github.com/philippsuss1234/robotik-ros2/tree/21daeb1d5967c005136d8697a9fce00c7693859c)

Das ZIP enthält die ROS-Pakete, das unveränderte Team-Modell, Startscripte, Tests und
Dokumentation dieses Teststands. Python-Umgebung und Build-Dateien werden nach dem
Entpacken anhand der Anleitung eingerichtet; sie sind nicht im ZIP enthalten.
Für das private Repository ist die GitHub-Anmeldung mit Repository-Zugriff erforderlich.

Die neue Ordnerübersicht gehört zur Dokumentation des Teststands. Die eingefrorene
Codeversion enthält bereits die ausführliche PC-Anleitung unter docs/PC_INTEGRATION.md.

## Was funktioniert

- Der gemeinsame Launch verbindet Student 2s Erkennung mit Student 3s State Machine.
- Die Erkennung kann eine Kamera oder eine gespeicherte Bilddatei verarbeiten.
- Der Modellpfad funktioniert unabhängig vom Namen des Workspace-Ordners.
- Nur Bewegung und Greifer werden simuliert. Der Bewegungs-Mock erfindet keine Erkennung.
- Das echte Modell wurde mit einem erzeugten Leerbild ausgeführt.
- Mit kontrollierten positiven Testergebnissen laufen zwei Zyklen bis FINISHED.
- Fehlendes Objekt, zu niedrige Konfidenz, STOP und RESET werden geprüft.
- Das Dashboard ist im gemeinsamen ROS-Namespace /pc_demo eingebunden.

Alle sechs ROS-Pakete bauen. Die bisherigen sechs Integrationstests und vier
Zustandslogiktests bestehen ebenfalls. Beim ursprünglichen Teststand vom 27. Oktober
waren echte Würfelfotos und der Pi-Kamerabetrieb noch offen. Der nachfolgende Livekamera-Test
vom 2. November ist unten verlinkt; der historische Tag bleibt unverändert.

## Direkt testen

Nach der [Einrichtung](../../docs/PC_INTEGRATION.md), im Ubuntu-24.04-Terminal:

    cd ~/robotik_ws
    bash integration/pc-test/run_test.sh --dashboard

Der Test läuft automatisch; das Dashboard wird dabei geöffnet und danach geschlossen.
Ohne --dashboard funktioniert der Test ohne grafische Oberfläche.

## Mit Hardware starten

Auf einem vorbereiteten Pi/PC mit verbundener UR5e-Hardware und aktivem Robotiq-URCap:

    bash integration/pc-test/start_demo.sh robot_ip:=<UR5E_CONTROLLER_IP> camera_index:=0 show_image:=true

Die IP ist die des UR5e-Controllers. Nach erfolgreicher Kalibrierung startet die
Bewegung erst mit START im Dashboard. Der Hardwaremodus ist Standard; ohne `robot_ip`
bricht der Start ab. Vor dem ersten Zyklus Arbeitszelle, TCP, Kollisionsszene und
Not-Halt prüfen. Ein realer Hardwarelauf ist nicht Teil dieser Anleitung.

## Simulation

Für Kamera- oder Bildtests ohne Roboter:

    bash integration/pc-test/start_demo.sh use_hardware:=false camera_index:=0 show_image:=true

Im Dashboard START drücken, auf FINISHED warten und für den nächsten Zyklus RESET wählen.
Strg+C im Terminal beendet den Aufbau.

## Lokalen ZIP-Export erzeugen

In einer Git-Arbeitskopie:

    bash integration/pc-test/export_snapshot.sh

Der Export liest den festen Commit aus tested-commit.txt und erzeugt
data/exports/robotik-pc-test-2026-10-27.zip. Ein anderer Zielpfad kann als Argument
übergeben werden. Spätere Branch-Änderungen verändern diesen Export nicht.

## Wo der eigentliche Code liegt

[CODE_UEBERSICHT.md](CODE_UEBERSICHT.md) verlinkt die beteiligten Dateien nach Aufgabenbereich.
Die ROS-Pakete bleiben gemeinsam unter src/. Dadurch gibt es einen gepflegten Quellstand
und colcon findet keine doppelten Paketkopien.

- [Einrichtung, Schnittstellen und Donnerstag-Checkliste](../../docs/PC_INTEGRATION.md)
- [Testergebnisse](../../docs/TESTERGEBNISSE_PC_2026-10-27.md)
- [Gemeinsamer Pull Request](https://github.com/philippsuss1234/robotik-ros2/pull/2)

Positive Erkennungen im automatischen PC-Test sind kontrollierte Testdaten.
Der Test belegt den Nachrichtenfluss und Ablauf, keine Erkennungsgenauigkeit,
kalibrierte Greifpose oder Hardwarefreigabe.

## Ergänzung: echte Kamera auf dem Raspberry Pi

Der weiterentwickelte Aufbau wurde am 2. November 2026 direkt auf dem Pi mit Logitech C270
geprüft. Ein echter Würfel löste den simulierten Zyklus bis FINISHED aus; die leere Szene
führte zum erwarteten Suchzeitlimit.
[Pi-Testbericht und Bedienung](../../docs/PI_TEST_2026-11-02.md).

Der oben verlinkte ZIP-/Tag-Stand vom 27. Oktober bleibt als ursprünglicher PC-Test erhalten.
Für den weiterentwickelten Pi-Aufbau den aktuellen `main` verwenden.
Projektstatus, Beitrag von Student 1 und Präsentationsvideos:
[Projektstand vom 4. November](../../docs/PROJEKTSTAND_2026-11-04.md).
