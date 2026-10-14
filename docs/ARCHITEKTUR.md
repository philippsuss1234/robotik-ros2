# Projektaufbau

## Geplanter Datenfluss

Kamera → Objekterkennung → Positionsberechnung → Ablaufsteuerung → Bewegungsanbindung.
Die Bedienoberfläche zeigt Zustände und Ergebnisse an und gibt Bedienaufträge an die Ablaufsteuerung weiter.

## Verantwortungsbereiche

1. Philipp: gemeinsame Umgebung, Kamera-Node, Startkonfiguration, Git, Netzwerk und Integrationstests.
2. Student 2: Erkennung der Gegenstände aus Kamerabildern.
3. Student 3: Zustandsautomat und Bedienoberfläche.
4. Student 4: Umrechnung in Roboterkoordinaten und Bewegungsanbindung.

## Vor der Umsetzung gemeinsam festlegen

- Kamera- und Robotermodell, Greifer, Raspberry Pi und Laborvorgaben
- Ob der Computer dauerhaft mitarbeiten darf
- ROS-Version auf allen beteiligten Rechnern
- Topic-, Service- und Action-Namen und Nachrichtentypen
- Einheiten, Zeitstempel, Koordinatensysteme und Qualitätskriterien
- Rückmeldungen, Zeitlimits und Verhalten bei fehlenden oder veralteten Daten

## Dokumentation der späteren Schnittstellen

| Verbindung | Thema / Auftrag | Nachrichtentyp | Koordinatensystem / Einheit | Verantwortlich |
|---|---|---|---|---|
| Kamera → Erkennung | Noch abzustimmen | Noch abzustimmen | Noch abzustimmen | Student 1 + 2 |
| Erkennung → Positionsberechnung | Noch abzustimmen | Noch abzustimmen | Noch abzustimmen | Student 2 + 4 |
| Steuerung → Bewegung | Noch abzustimmen | Noch abzustimmen | Noch abzustimmen | Student 3 + 4 |

Student 3 hat `src/student3/` als `ament_python`-Paket `project_control` mit FSM, Dashboard und isoliertem Mock angelegt. Die dort verwendeten Topics und Textkommandos dienen nur lokalen Mock-Tests und sind keine verbindlichen Hardware-Schnittstellen. Siehe [Schnittstellenvertrag project_control](../src/student3/CONTROL_INTERFACE.md).

Die Hardware-Schnittstellen sind noch nicht verbindlich festgelegt. Paket-Maintainer und Lizenzangabe in `src/student3/package.xml` sind vor einer Veroeffentlichung ebenfalls einzutragen.

## Implementierter Schnittstellenentwurf V1

Der konkrete Vertrag mit Topic-Namen, Nachrichtentypen, Actions, QoS, Frames, Einheiten und
Verantwortlichkeiten steht in [SCHNITTSTELLEN_V1.md](SCHNITTSTELLEN_V1.md).
Der gemeinsame Mock-Launch prueft die Bausteine einschliesslich der vorhandenen Ablaufsteuerung.
Der Vertrag ist eine Arbeitsgrundlage fuer die Teamabstimmung; Hardwareparameter bleiben offen.
