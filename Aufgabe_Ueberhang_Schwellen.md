# Aufgabe: Überhang-Schwellen relativ zur Schichthöhe (OrcaSlicer)

## Ziel
Die Schwellen, die bei der Überhang-Geschwindigkeit entscheiden, welche Geschwindigkeit verwendet wird, sollen statt als Anteil der **Linienbreite** (10 %, 25 %, 50 %, 75 %) wahlweise als Vielfaches der **Schichthöhe** (25 %, 100 %, 175 %, 250 %) berechnet werden.

Das Standardverhalten von OrcaSlicer darf sich **nicht** ändern. Die neue Berechnung kommt als zusätzliche Option.

## Ist-Verhalten (laut OrcaSlicer-Wiki, Seite "Overhang speed")
- Die vier Felder unter *Print settings → Speed → Overhang speed* (im Bild beschriftet mit 10 %, 25 %, 50 %, 75 %) gelten für Wände, die über die Schicht darunter ragen.
- Bezug ist die **Linienbreite der Wand**: Der Überhang-Grad ist der Anteil der Linienbreite, der keine Stütze von der Schicht darunter hat.
- Zwischen den Schwellen wird **linear interpoliert**. Jede Geschwindigkeit wird am oberen Ende ihres Bereichs erreicht (10→25 %, 25→50 %, 50→75 %, 75→87 %).
- Unter 10 % gilt die normale Wandgeschwindigkeit. Über 87 % gilt der Wert des letzten Bereichs bis 100 %, wenn "Slow down for curled perimeters" an ist, sonst wird zur Brückengeschwindigkeit übergeblendet.
- Prozentwerte in den Feldern beziehen sich auf die Außenwand- bzw. Innenwandgeschwindigkeit. Der Wert 0 behält die Wandgeschwindigkeit.

## Soll-Verhalten
- Neue Option, z. B. `overhang_threshold_reference` mit den Werten `line_width` (Standard, bisheriges Verhalten) und `layer_height`.
- Bei `layer_height` gilt für die Schwellen: **Überhang-Abstand in mm = Prozentwert × Schichthöhe** mit den Prozentwerten 25 %, 100 %, 175 %, 250 %.
- Der Überhang-Abstand ist der horizontale Abstand, um den die Wand über die Schicht darunter hinausragt, **in Millimetern und nicht auf die Linienbreite begrenzt**.

| Schichthöhe | 25 % | 100 % | 175 % | 250 % |
| --- | --- | --- | --- | --- |
| 0,12 mm | 0,03 mm | 0,12 mm | 0,21 mm | 0,30 mm |
| 0,20 mm | 0,05 mm | 0,20 mm | 0,35 mm | 0,50 mm |
| 0,28 mm | 0,07 mm | 0,28 mm | 0,49 mm | 0,70 mm |

- Die höchste Stufe (250 %) liegt je nach Linienbreite über einer ganzen Linienbreite. Der Abstand muss deshalb über die Linienbreite hinaus gemessen werden.
- Unter der ersten Schwelle gilt die normale Wandgeschwindigkeit. Zwischen den Schwellen wird wie bisher linear interpoliert.
- **Über der letzten Schwelle (250 %) bleibt die Geschwindigkeit der letzten Stufe gültig.** Kein Überblenden zur Brückengeschwindigkeit.
- Gilt für **Außen- und Innenwände**.
- Verwendet wird die tatsächliche Schichthöhe der gerade gedruckten Schicht (auch bei variabler Schichthöhe und bei der ersten Schicht).
- Die Beschriftungen der vier Felder im Dialog passen sich an die Option an (25 %, 100 %, 175 %, 250 % statt 10 %, 25 %, 50 %, 75 %). Tooltip anpassen.

## Offene Punkte, bitte beim Nutzer nachfragen, falls es im Code relevant wird
- Wie soll sich "Slow down for curled perimeters" im neuen Modus verhalten? Vorgabe des Nutzers für den neuen Modus: die letzte Stufe bleibt gültig. Falls die Checkbox im Code weitere Logik steuert, nachfragen statt raten.
- Der 87-%-Zusatzschritt aus dem alten Modus entfällt im neuen Modus, es gibt nur die vier Stufen.

## Hinweise zur Umsetzung (nicht geprüft, bitte selbst im Code verifizieren)
Ich konnte den aktuellen Quellcode nicht einsehen. Die folgenden Suchbegriffe sind Vermutungen:
- Zuerst die Config-Schlüssel der vier Felder und der Checkbox suchen, z. B. `overhang_1_4_speed` bis `overhang_4_4_speed`, `slowdown_for_curled_perimeters`, `enable_overhang_speed`. Von dort aus verfolgen, wo die Schwellen angewendet werden (vermutlich in `src/libslic3r/GCode/` im Umfeld von `ExtrusionProcessor` und in `GCode.cpp`).
- Prüfen, **wo der Überhang-Abstand gemessen wird** und ob er schon bei der Linienbreite abgeschnitten wird. Falls ja, muss die Messung für den neuen Modus bis mindestens `max(Linienbreite, 2,5 × Schichthöhe)` erweitert werden. Das ist das größte technische Risiko.
- Neue Option in `PrintConfig.cpp` / `PrintConfig.hpp` anlegen, im Dialog in `Tab.cpp` unter der Überhang-Geschwindigkeit einfügen, in Presets mitspeichern. Alte Profile müssen ohne die Option den bisherigen Wert (`line_width`) bekommen.
- Bei jeder Änderung die Auswirkung auf Vorschau und Zeitschätzung prüfen.

## Arbeitsweise
- Auf eigenem Branch arbeiten, kleine Schritte, ein Commit pro logischer Änderung.
- Zuerst einen kurzen Plan mit den gefundenen Stellen im Code vorlegen und erst nach Rückmeldung ändern.
- Nach jedem Schritt bauen (Build-Anleitung im Repository bzw. OrcaSlicer-Wiki).

## Tests und Erfolgskriterien
1. **Regression:** Mit `overhang_threshold_reference = line_width` muss der erzeugte G-Code für ein Testmodell **identisch** zum Original-Build sein (Datei-Diff).
2. **Neuer Modus:** Testmodell mit Überhängen in Stufen, z. B. 0,03 / 0,05 / 0,1 / 0,2 / 0,35 / 0,5 / 0,6 mm bei 0,2 mm Schichthöhe. Im G-Code (Wände vom Typ `Overhang wall`) die `F`-Werte je Segment prüfen:
   - unter 0,05 mm: normale Wandgeschwindigkeit,
   - bei 0,05 / 0,2 / 0,35 / 0,5 mm: genau die Geschwindigkeit des jeweiligen Felds,
   - dazwischen linear interpoliert,
   - über 0,5 mm: Geschwindigkeit des vierten Felds.
3. Wiederholen mit 0,12 mm und 0,28 mm Schichthöhe sowie mit Außen- und Innenwänden.
4. Vorschau und Druckzeitschätzung laufen ohne Fehler, ein gespeichertes Profil lässt sich neu laden.
