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

Noch keine der vorgeschlagenen Schnittstellen ist verbindlich festgelegt.
