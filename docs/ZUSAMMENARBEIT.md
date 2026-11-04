# Zusammenarbeit mit Git und GitHub

## Gemeinsamer Zugriff

Das private GitHub-Repository ist [philippsuss1234/robotik-ros2](https://github.com/philippsuss1234/robotik-ros2).
Philipp ist zunächst der Eigentümer. Die drei anderen Studenten werden über ihre GitHub-Benutzernamen als Collaborators eingeladen.
Nach Annahme der Einladung können sie Code und Dokumentation bearbeiten und Änderungen hochladen.
Die Einladung und der tatsächliche Zugriff müssen auf GitHub geprüft werden.

## Arbeitsablauf

- `main` enthält den abgestimmten Projektstand.
- Für eine Änderung einen eigenen Branch verwenden.
- Änderungen mit nachvollziehbarer Beschreibung committen.
- Den Branch auf GitHub hochladen und einen Pull Request öffnen.
- Ein anderes Teammitglied prüft die Änderung; anschließend wird sie zusammengeführt.
- Bei geänderten Schnittstellen auch die Dokumentation aktualisieren.

Beispiel für die Arbeit an der Kameraanbindung:

```bash
git switch main
git pull --ff-only
git switch -c student1/kameraanbindung
# Code und Dokumentation bearbeiten
git add src/ docs/
git commit -m "Kameraanbindung dokumentieren"
git push -u origin student1/kameraanbindung
```

Ein Commit benötigt den richtigen Namen und die gewünschte E-Mail-Adresse des jeweiligen Autors in der persönlichen Git-Konfiguration.

## Was ins Repository gehört

Quellcode, Startdateien, versionierbare Konfigurationen, Einrichtung, Schnittstellen, Testverfahren und Ergebnisse.
Große Rohaufzeichnungen werden getrennt verwaltet; in der Dokumentation wird beschrieben, wo sie liegen.
Die beiden lokalen Demo-Videos und der aktuelle Beitrag von Student 1 sind im
[Projektstand vom 4. November](PROJEKTSTAND_2026-11-04.md) beschrieben.
Der eingefrorene PC-Test-Tag vom 27. Oktober bleibt ein historischer Vergleichsstand;
für die aktuelle Pi-Integration wird `main` verwendet.
