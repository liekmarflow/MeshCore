# Inhero MR2 — FAQ

> 🇬🇧 [English Version](../FAQ.md)

## Inhalt


**⚡ Akku & Chemie**

1. [Welche Akkuchemie soll ich einsetzen?](#1-welche-akkuchemie-soll-ich-einsetzen)
2. [Kann ich auch Akkupacks ohne eingebauten NTC nutzen?](#2-kann-ich-auch-akkupacks-ohne-eingebauten-ntc-nutzen)
3. [Warum steigt die Stromaufnahme bei sinkender Akkuspannung?](#3-warum-steigt-die-stromaufnahme-bei-sinkender-akkuspannung)

**🔋 Laden & Solar**

4. [Welchen mAh-Wert gebe ich bei `set board.batcap` ein?](#4-welchen-mah-wert-gebe-ich-bei-set-boardbatcap-ein)
5. [Warum ist es wichtig, den maximalen Ladestrom `set board.imax` einzustellen?](#5-warum-ist-es-wichtig-den-maximalen-ladestrom-set-boardimax-einzustellen)
6. [Was ist Frostladen, und wie wirken `fmax` und `jeitaignore` zusammen?](#6-was-ist-frostladen-und-wie-wirken-fmax-und-jeitaignore-zusammen)
7. [Kann ich das Board über USB laden?](#7-kann-ich-das-board-über-usb-laden)
8. [Welche Solarpanels kann ich anschließen?](#8-welche-solarpanels-kann-ich-anschließen)
9. [Die rote LED (BQ-Status-LED) blinkt langsam und der Akku wird nicht geladen.](#9-die-rote-led-bq-status-led-blinkt-langsam-und-der-akku-wird-nicht-geladen)
10. [Warum lädt das Board nicht ohne geflashte Firmware?](#10-warum-lädt-das-board-nicht-ohne-geflashte-firmware)

**📊 SOC & Überwachung**

11. [Warum zeigt der SOC 0% oder N/A an?](#11-warum-zeigt-der-soc-0-oder-na-an)
12. [Wann sollte ich `set board.tccal` ausführen?](#12-wann-sollte-ich-set-boardtccal-ausführen)
13. [Wie funktioniert das Temperatur-Derating?](#13-wie-funktioniert-das-temperatur-derating)
14. [Was ist Batt-TTL?](#14-was-ist-batt-ttl)

**🔩 Hardware**

15. [Hat das Board einen Verpolschutz?](#15-hat-das-board-einen-verpolschutz)
16. [Was macht der Schalter „3.3V off“ und wann verwende ich ihn?](#16-was-macht-der-schalter-33v-off-und-wann-verwende-ich-ihn)
17. [Was bedeuten die LEDs?](#17-was-bedeuten-die-leds)
18. [Darf ich das Board ohne Antenne betreiben?](#18-darf-ich-das-board-ohne-antenne-betreiben)
19. [Warum hat die RTC keine Stützbatterie?](#19-warum-hat-die-rtc-keine-stützbatterie)
20. [Welche Maße haben die Befestigungsbohrungen?](#20-welche-maße-haben-die-befestigungsbohrungen)
21. [Sind Schnittstellen (UART/I2C) am Board herausgeführt?](#21-sind-schnittstellen-uarti2c-am-board-herausgeführt)

**⚙️ Firmware**

22. [Bleiben meine Einstellungen bei einem Firmware-Update erhalten?](#22-bleiben-meine-einstellungen-bei-einem-firmware-update-erhalten)
23. [Warum braucht das Repeater-Board eine korrekte Uhrzeit?](#23-warum-braucht-das-repeater-board-eine-korrekte-uhrzeit)
24. [Warum kann die Repeater-Uhr nicht zurückgestellt werden?](#24-warum-kann-die-repeater-uhr-nicht-zurückgestellt-werden)

---

**⚡ Akku & Chemie**

### 1. Welche Akkuchemie soll ich einsetzen?

Das Inhero MR2 unterstützt **Li-ion**, **LiFePO4**, **LTO (2S)** und **Na-ion**. Die richtige Wahl hängt von den Einsatzbedingungen ab — insbesondere Temperaturbereich, verfügbarer Bauraum und erwartete Lebensdauer.

Kurzempfehlung: **LiFePO4** für die meisten Indoor-/gemäßigten Setups, **LTO** für extreme Kälte oder maximale Zyklenlebensdauer, **Li-ion** wenn der Bauraum knapp ist, **Na-ion** für nachhaltige Einsätze — bei Frost nur mit einer Zelle, die dort laut Datenblatt geladen werden darf, denn das Board überwacht die Ladetemperatur bei Na-ion nicht.

→ **Ausführlicher Guide:** [BATTERY_GUIDE.md](BATTERY_GUIDE.md) — Detaillierter Vergleich, Vor- & Nachteile, Einsatzempfehlungen, Kapazitätsplanung, Solar-Dimensionierung, Sicherheitshinweise und Langzeitalterung.

→ **Setup:** [QUICK_START.md — Schritt 6](QUICK_START.md#6-akkuchemie-setzen) | [CLI_CHEAT_SHEET.md — Schnellstart-Rezepte](CLI_CHEAT_SHEET.md#schnellstart-rezepte)

Ein Wechsel zu einem **anderen Akkuprofil**, auch zwischen `naion1s` und `naion1slt` oder zu oder von `none`, setzt die Akku- und Ladekonfiguration zurück: `imax` auf 200 mA, MPPT aus, `fmax` auf 0% und den Benutzer-JEITA-Override aus. Die Kapazität fällt auf den Chemie-Default (1500 mAh bei LiFePO4, sonst 2000 mAh) zurück und gilt nicht mehr als ausdrücklich gesetzt. Der SOC wird ungültig und bleibt bis zu einer neuen Referenz unbekannt. Ladespannung und Low-V-Schwellen folgen dem neuen Profil. Deshalb zuerst das Profil, danach Kapazität und Ladeparameter setzen. Das erneute Setzen desselben Profils und normale Neustarts erhalten gültige Einstellungen. LEDs, Aufstellhöhe und NTC-Kalibrierung bleiben erhalten.

---

### 2. Kann ich auch Akkupacks ohne eingebauten NTC nutzen?

**Ja — dafür gibt es den Onboard-NTC.** Schließe die Solder-Bridge auf der Rückseite des Boards – damit wird der Onboard-NTC (NCP15XH103F03RC, 10 kΩ @ 25 °C, Beta 3380) aktiviert. Der TS-Pin am Akkustecker bleibt dann unbenutzt.

Falls dein Akkupack einen eingebauten NTC hat, muss dieser zwischen **TS (Pin 3)** und **GND (Pin 2)** verdrahtet sein (siehe [DATASHEET.md — Akku-Stecker](DATASHEET.md#steckerbelegung--akku-stecker-jst-ph20-3p-von-links-nach-rechts)). Ein kompatibler 10k-NTC (Beta ~3380) reicht für grundlegende Frostschutzfunktion – die Temperaturgenauigkeit sinkt jedoch etwas.

**Wichtig:** Ohne NTC (Solder-Bridge offen und kein externer NTC angeschlossen) interpretiert der BQ25798 den TS-Pin bei Li-ion und LiFePO4 als Frostbedingung – das Laden wird blockiert und die BQ-Status-LED blinkt. LTO und Na-ion sind davon nicht betroffen: Diese Chemien brauchen keine JEITA-Überwachung, deshalb fährt die Firmware sie mit dauerhaft aktivem JEITA-Override. Für eine Li-ion- oder LiFePO4-Installation ohne NTC nimmt `set board.jeitaignore 1` den TS-Pin vollständig aus der Entscheidung des Chargers heraus – siehe [FAQ #6](#6-was-ist-frostladen-und-wie-wirken-fmax-und-jeitaignore-zusammen) für das Gate und den Preis. Einen NTC nachzurüsten bleibt die bessere Lösung.

**Anzeige der Akkutemperatur:** Mit bestücktem NTC melden alle vier Chemien eine Akkutemperatur – die Anzeige hängt nicht von der Chemie ab. Zwei Bedingungen gelten: Der BQ25798 misst am TS-Pin bei jeder Akkuspannung, solange eine Eingangsquelle qualifiziert ist (das Modul oder USB also tatsächlich Leistung liefert), im reinen Akkubetrieb erst ab etwa 3,2 V (LiFePO4 und Na-ion liegen über weite Teile ihrer Entladekurve darunter, `get board.telem` zeigt dann `N/A`), und ein Messwert, der um mehr als 15 °C vom Onboard-BME280 abweicht, wird als unplausibel verworfen und ebenfalls als `N/A` angezeigt. Diese zweite Prüfung gibt es, weil ein fehlender oder offener NTC keinen offensichtlich falschen Wert liefert – der Spannungsteiler decodiert ihn zu einem plausibel aussehenden Tiefkälte-Wert.

---

### 3. Warum steigt die Stromaufnahme bei sinkender Akkuspannung?

Das Inhero MR2 hat einen hocheffizienten **Buck-Converter**, der die Akkuspannung auf 3,3 V für MCU und Funk herunterregelt. Weil dieser Wandler effizient arbeitet, zieht das Board eine annähernd **konstante Leistung** (Watt), keinen konstanten Strom (Ampere).

Weil Leistung = Spannung × Strom:
- Bei 4,6 V (LTO voll): ~6,3 mA
- Bei 3,7 V (Li-ion Nennspannung): ~7,8 mA
- Bei 3,2 V (LiFePO4 Nennspannung): ~9,1 mA

Alle drei Fälle verbrauchen exakt **29 mW**. Das ist normales Verhalten, kein Fehler.

**Praktische Konsequenz:** Akkus immer in **Wh** (Energie) dimensionieren, nicht in mAh — besonders beim Vergleich verschiedener Chemien. Eine naive „mA × Stunden“-Rechnung überschätzt den Kapazitätsbedarf für höherspannige Chemien wie LTO.

→ **Ausführliche Erklärung:** [BATTERY_GUIDE.md — Warum der Strom von der Akkuspannung abhängt](BATTERY_GUIDE.md#warum-der-strom-von-der-akkuspannung-abhängt)

---

**🔋 Laden & Solar**

### 4. Welchen mAh-Wert gebe ich bei `set board.batcap` ein?

Gib die **Nennkapazität abzüglich eines Abschlags** ein. Da die Ladeschlussspannung zugunsten der Akkuschonung reduziert ist, steht nicht die volle Nennkapazität zur Verfügung. Ein etwas pessimistischerer Wert ist sicherer: Wenn der SOC 10 % anzeigt, sind dann auch wirklich ≥ 10 % im Akku. So wirst du nicht von einem unerwarteten Low-Voltage-Sleep überrascht. Auch die Batt-TTL-Vorhersage wird damit konservativer und zuverlässiger.

**Faustregel: 90 % der Nennkapazität.** Beispiel: 10.000 mAh Nennkapazität → `set board.batcap 9000`.

Bei parallelgeschalteten Zellen addieren sich die Kapazitäten vor dem Abschlag: Zwei 5.000-mAh-Zellen parallel = 10.000 mAh Nenn → `set board.batcap 9000`.

Die Kapazität wird wie bisher mit einer Nachkommastelle (mAh) gespeichert. Das Gate prüft diesen gespeicherten Wert; `get board.batcap` zeigt auf ganze mAh gerundet an.

---

### 5. Warum ist es wichtig, den maximalen Ladestrom `set board.imax` einzustellen?

`imax` setzt den **maximalen Ladestrom** — den maximalen Strom, der in den Akku fließt. Die Firmware nutzt `imax` zusammen mit der Ladeschlussspannung der eingestellten Chemie auch, um automatisch zu berechnen, wie viel Strom sie vom Solarpanel ziehen darf. Das verhindert, dass schwache Panels überlastet werden und der Laderegler abschaltet.

Warum `imax` korrekt einstellen?

1. **Grundlage für Frostschutz:** `imax` ist der Referenzwert für `fmax`. Beispiel: `imax 500` mit `fmax 20%` ergibt max. 100 mA Ladestrom im T-Cool-Bereich (+3 °C bis –2 °C).

2. **Akkuschonung:** Geringere Ladeströme sind immer schonender für den Akku. Setze `imax` nur so hoch wie nötig.

3. **Panel-Kompatibilität:** Ist `imax` zu hoch gesetzt, versucht das Board kurzzeitig mehr Strom vom Panel zu ziehen als es liefern kann — der Laderegler erkennt den Spannungseinbruch und stoppt das Laden.

4. **Obergrenze für den JEITA-Override:** `set board.jeitaignore 1` wird nur wirksam, solange `imax` unter 0,05C von `board.batcap` liegt — 9.000 mAh erlauben `imax 400`, aber nicht 450. An einem Standort, an dem der Override gewünscht ist, kann diese Obergrenze deutlich unter dem liegen, was das Panel liefern könnte (siehe [FAQ #6](#6-was-ist-frostladen-und-wie-wirken-fmax-und-jeitaignore-zusammen)).

**Berechnung:** `imax (mA) ≈ Panelleistung (W) ÷ Akkunennspannung (V) × 1,2 × 1000`.

Die Akkunennspannung ist 3,7 V für Li-ion 1S, 3,2 V für LiFePO4 1S, 4,6 V für LTO 2S und 3,1 V für Na-ion 1S. Der Faktor 1000 rechnet A in mA um. Die Panelspannung wird für diese Formel nicht verwendet.

Beispiel: 2-W-Panel, Li-ion 1S (3,7 V) → 2 ÷ 3,7 × 1,2 × 1000 ≈ 649 mA → `set board.imax 650`.

Die Beispiele sind auf 10 mA gerundet. Den Firmwarebereich von 50–1500 mA und den zulässigen Ladestrom des Akkus einhalten; für den JEITA-Override gilt zusätzlich die 0,05C-Grenze.

---

### 6. Was ist Frostladen, und wie wirken `fmax` und `jeitaignore` zusammen?

**JEITA** steht für die *Japan Electronics and Information Technology Industries Association*, den japanischen Branchenverband der Elektronikindustrie. Er hat 2007 zusammen mit der Batterieindustrie Richtlinien für das sichere Laden von Lithium-Akkus veröffentlicht. Kern ist eine Einteilung in Temperaturzonen: volles Laden nur in der mittleren Zone, zu den Rändern hin reduzierter Ladestrom oder reduzierte Ladespannung, jenseits davon komplette Ladesperre. Laderegler wie der BQ25798 setzen dieses Zonenmodell in Hardware um, auf dem MR2 über den NTC am TS-Pin. Im Sprachgebrauch steht „JEITA" deshalb schlicht für die eingebaute Temperaturüberwachung des Ladereglers.

Auf dem MR2 liegen die Zonen bei (mit Inhero-Spannungsteiler; exakte Schwellen in der [JEITA-Tabelle im README](README.md#jeita-temperaturzonen-konfiguration)):

| JEITA-Zone | Temperatur | Laden |
|---|---|---|
| T-Cold | unter –2 °C | gesperrt |
| T-Cool | –2 °C bis +3 °C | reduziert — die Zone von `fmax` |
| Normal | +3 °C bis ca. 52 °C | voller Strom |
| T-Warm | ca. 52 °C bis ca. 58 °C | voller Strom (die JEITA-Reduktion ist hier per Firmware neutralisiert) |
| T-Hot | über ca. 58 °C | gesperrt |

„Frostladen" heißt: Laden in den beiden Kältezonen, in denen diese Überwachung normalerweise eingreift. Bei leichtem Frost (T-Cool) bestimmt `fmax` die erlaubte Rate; die Hardware-Sperre des harten Frosts (T-Cold) fällt nur an `jeitaignore`.

Beide Einstellungen ergeben zusammen drei Stufen:

| Konfiguration | T-Cool (+3 °C bis –2 °C) | T-Cold (unter –2 °C) |
|---|---|---|
| `jeitaignore 0`, `fmax 0%` *(Werkszustand)* | gesperrt | gesperrt |
| `jeitaignore 0`, `fmax` 20/40/100% | lädt mit fmax % von `imax` | gesperrt |
| `jeitaignore 1` *(innerhalb des 0,05C-Gates)* | lädt mit vollem `imax` | lädt mit vollem `imax` |

Stufe eins ist die konservative Voreinstellung: kein Laden unter +3 °C. Stufe zwei ist mutiger: reduziertes Laden bei leichtem Frost, harter Frost bleibt gesperrt. Stufe drei ist volles Frostladen: JEITA ist komplett abgeschaltet — einschließlich der Abschaltung auf der heißen Seite — und `fmax` ist aus dem Spiel (`N/A`).

**`fmax` — der Regler für die T-Cool-Zone**

`fmax` begrenzt den maximalen Ladestrom im **T-Cool-Bereich** (+3 °C bis –2 °C mit Inhero-Spannungsteiler) auf einen Prozentsatz von `imax`:

| Einstellung | Verhalten im T-Cool-Bereich |
|---|---|
| `0%` | Laden komplett blockiert |
| `20%` | Max. 20 % von imax (z. B. 500 mA → 100 mA) |
| `40%` | Max. 40 % von imax (z. B. 500 mA → 200 mA) |
| `100%` | Keine Reduzierung, voller Ladestrom |

**Unterhalb von ca. –2 °C (T-Cold)** wird das Laden für **Li-ion und LiFePO4** per JEITA komplett blockiert – unabhängig von `fmax`. `set board.jeitaignore 1` hebt diese Sperre innerhalb des Gates auf, siehe unten.

**Wichtig:** Nur das Laden wird eingeschränkt. Bei ausreichend Solarleistung läuft das Board weiterhin auf Solarstrom – der Akku wird weder geladen noch entladen.

**LTO / Na-ion:** `fmax` hat keine Wirkung. Diese Chemien brauchen keine JEITA-Überwachung, deshalb fährt die Firmware sie mit dauerhaft aktivem JEITA-Override: `get board.fmax` antwortet `N/A`, und `set board.fmax` wird mit `Err: Fmax setting N/A for this chemistry (JEITA disabled)` abgelehnt.

**Volles Frostladen: `set board.jeitaignore 1`**

Der Befehl setzt im BQ25798 das TS_IGNORE-Bit, wodurch der Charger den TS-Pin dauerhaft als in Ordnung bewertet: Die Kältesperre unterhalb von –2 °C und die Abschaltung auf der heißen Seite oberhalb von ca. 58 °C wirken dann beide nicht mehr, und die Firmware hat für keine der beiden einen Software-Ersatz. Das Laden läuft auch bei Frost mit dem eingestellten `imax` weiter. Der Override ist ab Werk aus und wird nur für Li-ion und LiFePO4 angenommen; bei LTO und Na-ion kommt `Err: This chemistry runs without JEITA (always 1)`.

Der Override erfordert eine ausdrücklich gesetzte `board.batcap` und **`imax < 0,05C`**. Gleichheit wird abgelehnt: Bei 10000 mAh bestehen 450 mA das Gate, 500 mA nicht. `set board.jeitaignore 1` antwortet bei fehlender Kapazitätsangabe mit `N/A, batcap not set`, bei zu hohem Strom mit `N/A, imax >=0,05C`. Diese Gate-Abweisungen (`N/A, …`) ändern weder Einstellungen noch Hardware und speichern keinen vorgemerkten Wunsch. Solange der Benutzer-Override an ist, wird eine Änderung von `imax` oder `batcap`, die das Gate verletzen würde, mit `N/A, jeitaignore=1` abgelehnt; alle bisherigen Werte bleiben erhalten. Für eine solche Änderung zuerst den Override ausschalten. Eine spätere Parameteränderung aktiviert ihn niemals von selbst wieder.

**Was es kostet:** Das Laden einer kalten Li-ion- oder LiFePO4-Zelle erfolgt auf eigene Verantwortung. Das 0,05C-Gate begrenzt die Rate; das Lithium-Plating an der Graphitanode bleibt kumulativ und dauerhaft und zeigt sich als still verschwundene Kapazität.

→ **Felderfahrung, der Temperaturbereich und die vollständige Abwägung:** [BATTERY_GUIDE.md — Laden bei Kälte](BATTERY_GUIDE.md#laden-bei-kälte)

Das Einschalten des Overrides verwirft einen individuellen `fmax` und speichert den Default 0%. Solange er an ist, liefert `get board.fmax` `N/A`; `set board.fmax` wird mit `Err: Fmax N/A while jeitaignore is on` abgelehnt. Beim Wechsel von `jeitaignore 1` auf `0` gilt wieder Hardware-JEITA mit `fmax=0%`; kein alter Frostwert kehrt zurück. Ein erneutes `set board.jeitaignore 0` bei bereits ausgeschaltetem Override erhält einen inzwischen neu eingestellten `fmax`. `get board.conf` hängt bei aktivem Benutzer-Override ` J:1` an.

---

### 7. Kann ich das Board über USB laden?

**Ja.** USB-C VBUS (5 V) ist über eine **Schottky-Diode** mit dem BQ25798-VBUS-Eingang verbunden — dem **gleichen Eingang** wie das Solarpanel (siehe [DATASHEET.md — USB-Ladepfad](DATASHEET.md#usb-ladepfad)). Der BQ25798 hat nur einen VBUS-Eingang und unterscheidet nicht zwischen den beiden Quellen.

Bei erkanntem USB (nRF52840 VBUS-Sense) begrenzt die Firmware automatisch den Eingangsstrom auf **500 mA** (USB 2.0 Spec). Wird USB entfernt, wird das Eingangsstrom-Limit aus der eingestellten Chemie und `board.imax` neu berechnet.

Es ist jeweils die Quelle aktiv, die die höhere Spannung am VBUS-Eingang liefert: Wenn die USB-Spannung (abzüglich Schottky-Drop) höher ist als die Solarspannung, lädt USB. Andernfalls lädt Solar. Beide Quellen können nicht gleichzeitig laden.

> **⚠ WARNUNG:** Die Schottky-Diode verhindert Rückfluss vom Solarpanel zum USB-Bus, aber Strom **kann** von USB-VBUS durch den Solaranschluss abfließen. Ein **Kurzschluss am Solaranschluss verursacht auch einen Kurzschluss am USB-VBUS**. Niemals den Solareingang kurzschließen, solange USB angeschlossen ist.

---

### 8. Welche Solarpanels kann ich anschließen?

**Anforderungen:**
- **Eingangsspannung:** 3,6 V – 24 V (MPPT-Bereich des BQ25798)
- **Max. Leerlaufspannung (Voc):** 25 V – nicht überschreiten!
- **Stecker:** JST PH2.0-2P (Solar+, Solar–)

**Typische Panels:** 5 V oder 6 V monokristalline Solarpanels. Der Buck/Boost-Charger kann auch aus niedrigerer Panelspannung höhere Akkuspannungen laden (z. B. 5 V Panel → LTO 2S bei 5,4 V).

**Nicht geeignet:** 24-V-Panels oder Reihenschaltungen, deren Voc > 25 V überschreiten kann. Siehe [DATASHEET.md — Technische Daten](DATASHEET.md#technische-daten) für die vollständigen elektrischen Grenzwerte.

**Dimensionierung (Mitteleuropa):**
- **1 W monokristallin** ist die Minimalanforderung – nur bei Südausrichtung, vertikaler Montage, unverschattet und mit Akkukapazität ≥ 7 Ah.
- **Ab 2 W** ist sicherer Ganzjahresbetrieb möglich.

---

### 9. Die rote LED (BQ-Status-LED) blinkt langsam und der Akku wird nicht geladen.

Langsames Blinken der BQ-Status-LED signalisiert einen **Charger-Fehler**. Häufigste Ursachen:

1. **Kein NTC angeschlossen (häufigste Ursache):** Weder externer NTC am TS-Pin noch Solder-Bridge für den Onboard-NTC geschlossen. Der BQ25798 interpretiert den offenen TS-Pin als Frostbedingung und blockiert das Laden. → **Lösung:** Solder-Bridge schließen oder kompatiblen NTC (10 kΩ @ 25 °C, Beta ~3380) zwischen TS (Pin 3) und GND (Pin 2) anschließen. Lässt sich kein NTC nachrüsten, beschreibt [FAQ #6](#6-was-ist-frostladen-und-wie-wirken-fmax-und-jeitaignore-zusammen) `set board.jeitaignore` als Alternative und was sie kostet.

2. **Tatsächlich zu kalt / zu warm:** Unterhalb von ca. –2 °C (T-Cold-Schwelle mit Inhero-Spannungsteiler) wird das Laden für Li-ion und LiFePO4 per JEITA komplett blockiert. Oberhalb von ca. 58 °C (T-Hot-Schwelle) wird das Laden ebenfalls ausgesetzt. → Bei LTO und Na-ion tritt dies nicht auf, da sie mit dauerhaft aktivem JEITA-Override laufen; ebenso wenig auf einem Board, auf dem `set board.jeitaignore 1` aktiv ist – dieser Override hebt sowohl die Kältesperre als auch die Abschaltung auf der heißen Seite auf (siehe [FAQ #6](#6-was-ist-frostladen-und-wie-wirken-fmax-und-jeitaignore-zusammen)).

3. **Anderer Charger-Fehler:** Der BQ25798 kann auch Fehler wie VBAT-Überspannung (VBAT_OVP), Eingangsüberspannung (VBUS_OVP) oder Watchdog-Timeout signalisieren. Diese treten im Normalbetrieb selten auf.

→ Prüfe mit [`get board.telem`](CLI_CHEAT_SHEET.md#getter-status-abfragen) die aktuelle Temperatur und mit [`get board.cinfo`](CLI_CHEAT_SHEET.md#getter-status-abfragen) den Charger-Status; Fehler-Flags zeigt [`get board.bqdiag`](CLI_CHEAT_SHEET.md#getter-status-abfragen).

---

### 10. Warum lädt das Board nicht ohne geflashte Firmware?

Das ist ein bewusstes Sicherheitsfeature. Der BQ25798-Charger wird über den **CE-Pin (Charge Enable)** gesteuert, der von der Firmware aktiv auf GPIO4 HIGH gesetzt werden muss.

**Ohne Firmware** (oder mit aktiviertem 3.3V-off-Schalter):
- Externer Pull-Down am CE-FET-Gate → FET OFF → CE HIGH → **Laden deaktiviert**

Dadurch wird sichergestellt, dass der Akku nicht überladen werden kann, wenn die Firmware hängt oder nicht installiert ist. Firmware per USB flashen und die Akkuchemie setzen (`set board.bat …`), um das Laden zu aktivieren. Siehe [POWER_MANAGEMENT.md — CE Pin Safety](POWER_MANAGEMENT.md#10-bq25798-ce-pin-safety-rev-11--fet-invertiert) für das Hardware-Design.

---

**📊 SOC & Überwachung**

### 11. Warum zeigt der SOC 0% oder N/A an?

**SOC zeigt N/A**, bis der Akku **zum ersten Mal am Board vollständig geladen** wurde. Der Coulomb-Counter braucht einen bekannten Referenzpunkt (100% = „Charge Done“-Ereignis), um den SOC zuverlässig zu berechnen. Den Akku nach der Inbetriebnahme einmal komplett über USB laden. Siehe [POWER_MANAGEMENT.md — Coulomb Counter & SOC](POWER_MANAGEMENT.md#2-coulomb-counter--soc-ladezustand) für den Tracking-Mechanismus.

**SOC zeigt 0%** nach dem Aufwachen aus dem **Low-Voltage-Sleep**. Das ist beabsichtigt: Der Coulomb-Counter lief während des Sleeps nicht, daher ist der Ladestand unbekannt. Der SOC startet bei 0% und beginnt wieder zu zählen. Beim nächsten „Charge Done“ synchronisiert sich der SOC sauber auf 100%.

**Hinweis:** Bei Kälte ist die entnehmbare Kapazität geringer als die gespeicherte Ladung. `get board.telem` zeigt das als `SOC:95.0% (79%)`. Die Batt-TTL berücksichtigt das automatisch. Siehe [FAQ #13](FAQ.md#13-wie-funktioniert-das-temperatur-derating).

---

### 12. Wann sollte ich `set board.tccal` ausführen?

**Idealerweise am frühen Morgen**, vor Sonnenaufgang. Zu diesem Zeitpunkt hat sich die Akkutemperatur über Nacht an die Umgebungstemperatur angeglichen, und Sonneneinstrahlung hat das Gehäuse noch nicht aufgewärmt. Das liefert dem BME280 und dem NTC die konsistenteste Basis für die Kalibrierung.

**Warum der Zeitpunkt wichtig ist:** Tagsüber erwärmt Sonneneinstrahlung das Gehäuse ungleichmäßig — der NTC (nahe am Akku) und der BME280 (auf der Platine) messen unterschiedliche Temperaturen, was zu einem unpräzisen Offset führt. Am frühen Morgen befinden sich beide Sensoren im thermischen Gleichgewicht.

**Warum überhaupt TCCal?** Ein NTC und die zugehörigen Spannungsteiler-Widerstände unterliegen Bauteiltoleranzen, die Messfehler erzeugen, die wesentlich größer sind als die des BME280. Da der BME280 on-board ist, kann er als Referenz dienen, um den NTC-Messwert zu kalibrieren.

**Wichtige Einschränkungen:**
- **Betrifft nur Telemetrie und CLI.** TCCal korrigiert die Akkutemperatur, die über `get board.telem` und Telemetrie angezeigt bzw. übertragen wird. Die JEITA-Schwellen des BQ25798 werden **nicht** beeinflusst — der Charger wertet den TS-Pin direkt in Hardware aus. Daher können die tatsächlichen JEITA-Schalttemperaturen geringfügig von den kalibrierten CLI-Messwerten abweichen.
- **1-Punkt-Kalibrierung.** Der Offset wird bei einer Temperatur ermittelt. Abseits der Kalibriertemperatur driftet die Korrektur, da NTC-Nichtlinearität und Teilerfehler temperaturabhängig sind.

**Befehl:** `set board.tccal` — kalibriert den NTC-Offset automatisch mit dem BME280 als Referenz. Mit `set board.tccal reset` den Offset auf 0.00 zurücksetzen. Aktuellen Offset prüfen: [`get board.tccal`](CLI_CHEAT_SHEET.md#getter-kurzinfos).

**Hinweis:** Die Kalibrierung liest den rohen NTC-Wert direkt und braucht 3 von 5 gültigen Messungen. Sie ist damit unabhängig von der BME280-Plausibilitätsprüfung, die die angezeigte Akkutemperatur filtert (siehe [FAQ #2](#2-kann-ich-auch-akkupacks-ohne-eingebauten-ntc-nutzen)), und läuft auch auf einem Board, dessen Anzeige gerade verworfen wird.

---

### 13. Wie funktioniert das Temperatur-Derating?

SOC% ist **rein Coulomb-basiert** — er spiegelt die tatsächlich gespeicherte Ladung wider und ändert sich nicht mit der Temperatur. Nur reale Ladungsströme (gemessen vom INA228 Coulomb-Counter) verändern den SOC%.

Die **entnehmbare Kapazität** sinkt jedoch bei Kälte durch verlangsamte elektrochemische Kinetik und erhöhten Innenwiderstand bei TX-Peaks (~100 mA). Die Firmware berechnet einen chemiespezifischen Derating-Faktor `f(T)`, der verwendet wird für:
- **Batt-TTL-Berechnung** — Trapped-Charge-Modell: entnehmbar = max(0, verbleibend − Kapazität × (1−f(T)))
- **CLI-Anzeige** — `get board.telem` zeigt den derateten Wert in Klammern: `SOC:95.0% (78%)` = gespeichert (entnehmbar)

Der Derating-Faktor ist sichtbar in `get board.socdebug` (Feld `d=`).

→ **Vollständige Details:** [POWER_MANAGEMENT.md — Temperatur-Derating](POWER_MANAGEMENT.md#5-batt-ttl-prognose)

---

### 14. Was ist Batt-TTL?

> **Batt-TTL** steht für *Battery Time-To-Live* — die geschätzte Restlaufzeit im Akkubetrieb. Gemeint ist nicht das Hop-Limit, das „TTL“ im Mesh-Netz bezeichnet.

Batt-TTL ist eine geschätzte **verbleibende Laufzeit** basierend auf der aktuellen Energiebilanz. Angezeigt in [`get board.stats`](CLI_CHEAT_SHEET.md#getter-status-abfragen). Siehe [POWER_MANAGEMENT.md — Batt-TTL-Prognose](POWER_MANAGEMENT.md#5-batt-ttl-prognose) für den Algorithmus.

**Funktionsweise:**
- Ein 168-Stunden-Ringpuffer (7 Tage) erfasst stündlich Lade-/Entladedaten des INA228-Coulomb-Counters.
- **Formel:** `Batt-TTL = entnehmbare Kapazität / |7-Tage-Durchschnitt täglicher Nettoverbrauch| × 24h` — dabei ist entnehmbar = verbleibende Ladung (aus SOC%) minus temperaturgesperrtem Anteil (siehe Kältebetrieb unten; bei moderaten Temperaturen identisch mit `SOC% × Kapazität / 100`)
- **Anzeigeformat:** `BT:12d0h` (12 Tage, 0 Stunden) oder `BT:12h` (< 24 Stunden)

**Batt-TTL zeigt N/A oder 0, wenn:**
- Weniger als 24 Stunden Daten gesammelt wurden
- Das Board auf Solarüberschuss läuft (kein Defizit)

**Hinweis:** Ohne `set board.batcap` wird ein grober Chemie-Standardwert (1500–2000 mAh) verwendet — für eine aussagekräftige Batt-TTL die reale Kapazität setzen.

**Kältebetrieb:** Batt-TTL verwendet das Trapped-Charge-Modell — Kälte sperrt den Boden der Entladekurve, dadurch fällt die entnehmbare Kapazität bei niedrigem SOC besonders steil. Im Winter bei 20% SOC kann die entnehmbare Kapazität bereits nahe null sein. Siehe [FAQ #13](FAQ.md#13-wie-funktioniert-das-temperatur-derating).

---

**🔩 Hardware**

### 15. Hat das Board einen Verpolschutz?

**Nein.** Das Board hat **keinen Hardware-Verpolschutz** – weder am Akku- noch am Solareingang. Ein verpolt angeschlossener Akku oder ein verpolt angeschlossenes Solarpanel kann zu **sofortigem, irreversiblem Schaden** am Board führen.

**Immer die Polarität prüfen, bevor ein Kabel eingesteckt wird.** Siehe [DATASHEET.md — Sicherheits- und Schutzfunktionen](DATASHEET.md#sicherheits--und-schutzfunktionen).

---

### 16. Was macht der Schalter „3.3V off“ und wann verwende ich ihn?

Der Schiebeschalter **„3.3V off“** unten links auf der Platine steuert den EN-Pin des TPS62840 Buck-Converters (siehe [DATASHEET.md — Anschlüsse, Taster & LEDs](DATASHEET.md#anschlüsse-taster--leds--vorderseite)).

> **⚠ Achtung — Invertierte Logik:**
> - Schalterstellung **„ON“** = EN-Pin low = Board **ausgeschaltet**
> - Schalterstellung **„OFF“** = EN-Pin high = Board **läuft**

Mit deaktivierter 3,3-V-Schiene sind der nRF52840, das RF-Frontend und alle 3,3-V-versorgten Komponenten (INA228, RV-3028 RTC, BME280) stromlos. Nur der BQ25798-Charger-IC bleibt über VBAT versorgt (~15 µA Ruhestrom). **Das Laden ist in diesem Zustand deaktiviert** — die Firmware muss laufen, um den Charger zu überwachen. Hinweis: Die RTC verliert ihre Zeit, wenn die 3,3-V-Schiene abgeschaltet ist — siehe [FAQ #23](#23-warum-braucht-das-repeater-board-eine-korrekte-uhrzeit).

**Einsatzfälle:**
- **Antennentausch:** RF-Frontend sicher abschalten, ohne Akku oder Solar abzuklemmen.
- **Transport:** Board während Versand oder Standortwechsel abschalten.
- **Kurz-/mittelfristige Lagerung:** ~15 µA Gesamtverbrauch. Bei längerer Lagerung (Monate) den Akku komplett abklemmen.

---

### 17. Was bedeuten die LEDs?

Das Board hat drei LEDs:

| LED | Position | Farbe | Bedeutung |
|-----|----------|-------|----------|
| **LED1** | Rechts, oben | Blau | Heartbeat (periodisches Blinken im Normalbetrieb). Kurzer Blitz beim Boot für jede erfolgreich initialisierte Komponente (INA228, BQ25798, RTC). |
| **LED2** | Rechts, unten | Rot | Hardware-Fehleranzeige. Blinkt dauerhaft, wenn eine kritische Komponente (BQ25798, INA228 oder RTC) bei der Initialisierung nicht gefunden wurde. |
| **Charge-LED** | Unten rechts, neben Solar-Anschluss | Rot | BQ25798-Ladestatus-Ausgang (hardware-gesteuert). Dauerleuchten = Laden aktiv. Aus = kein Laden oder Laden abgeschlossen. Langsames Blinken = Charger-Fehler (siehe FAQ #9). |

Alle drei LEDs können mit [`set board.leds off`](CLI_CHEAT_SHEET.md#setter-konfiguration-ändern) deaktiviert werden.

**Hinweis:** Die Angaben zu LED1/LED2 gelten nur nach dem Boot der Firmware. Der Bootloader verwendet eigene LED-Muster (z. B. langsames blaues Pulsen bei OTA-/UF2-Updates).

---

### 18. Darf ich das Board ohne Antenne betreiben?

**Nein.** Betrieb ohne Antenne riskiert **irreversible Schäden** am RF-Frontend (SX1262-Radio). Immer beide Antennen (LoRa und BLE) anschließen, bevor das Board eingeschaltet wird.

Wenn Antennen an einem bereits installierten Board gewechselt werden müssen, den **3.3V-off-Schalter** verwenden (siehe FAQ #16), um das RF-Frontend sicher stromlos zu schalten.

---

### 19. Warum hat die RTC keine Stützbatterie?

Die RV-3028-C7 RTC hat zwei Hauptaufgaben:
1. **Stabile Zeitbasis** mit minimaler Drift für MeshCore.
2. **Wake-Up-Timer** für den Low-Voltage-Sleep (stündliches Aufwachen zur Spannungsprüfung).

Solange ein Akku angeschlossen ist, wird die RTC dauerhaft versorgt – auch im System-Sleep. Nach einem Low-Voltage-Sleep und Reboot bleibt die Uhrzeit erhalten.

Eine Stützbatterie (z. B. CR2032) wurde bewusst weggelassen. Ihr einziger Zusatznutzen wäre, die Uhrzeit bei abgeklemmtem Akku zu erhalten. Das rechtfertigt nicht den Platzverbrauch auf dem kompakten 45 × 40 mm Formfaktor. Warum eine korrekte Uhrzeit wichtig ist, erklärt [FAQ #23](#23-warum-braucht-das-repeater-board-eine-korrekte-uhrzeit).

---

### 20. Welche Maße haben die Befestigungsbohrungen?

Das Board hat **4× M2.5-Befestigungsbohrungen** mit einem Durchmesser von **2,5 mm** und einem Lochabstand von **35 × 40 mm**. Die Platine selbst misst 45 × 40 mm.

---

### 21. Sind Schnittstellen (UART/I2C) am Board herausgeführt?

**Ja.** Auf der Rückseite der Platine befinden sich zwei Reihen mit Castellated Pads:

**Reihe 1 — UART / I2C:**

| Pin | Signal | Beschreibung |
|-----|--------|-------------|
| 1 | GND | Masse |
| 2 | RX | UART Empfang |
| 3 | TX | UART Senden |
| 4 | SDA | I2C Daten |
| 5 | SCL | I2C Takt |
| 6 | 3.3V | 3,3 V Ausgang (max. 500 mA, geteilt mit Board-Verbrauch) |

**Reihe 2 — SWD (Debug):**

| Pin | Signal | Beschreibung |
|-----|--------|-------------|
| 1 | RESET | nRF52840 Reset |
| 2 | GND | Masse |
| 3 | SWCLK | SWD Takt |
| 4 | SWDIO | SWD Daten |
| 5 | 3.3V | 3,3 V Ausgang (max. 500 mA, geteilt mit Board-Verbrauch) |

Die Castellated Pads können direkt auf eine Trägerplatine gelötet werden. Siehe [DATASHEET.md — Header & Pads](DATASHEET.md#header--pads--rückseite) für das vollständige Pad-Layout.

---

**⚙️ Firmware**

### 22. Bleiben meine Einstellungen bei einem Firmware-Update erhalten?

**Ja.** Alle board-spezifischen Einstellungen werden im **LittleFS-Dateisystem** gespeichert, das bei Firmware-Updates erhalten bleibt. Dazu gehören:

- Akkuchemie (`set board.bat`)
- Akkukapazität (`set board.batcap`)
- Ladestrom (`set board.imax`)
- Frostschutz (`set board.fmax`)
- JEITA-Override (`set board.jeitaignore`)
- MPPT, LED-Einstellungen
- NTC-Kalibrierungsoffset

**JEITA-Override:** Ein gültig eingeschalteter Override bleibt bei normalen Neustarts und Firmware-Updates erhalten. Beim Start gilt die Hardware-Temperaturüberwachung, bis die Konfiguration angewendet ist. Altkonfigurationen werden bereinigt: Ungültige oder für die Chemie unzulässige Benutzer-Overrides werden gelöscht; ein alter, vom eingeschalteten Override verdeckter Frostwert fällt auf 0%. Es bleibt kein inaktiver Wunsch für eine spätere Aktivierung gespeichert.

**Hinweis:** Energiestatistiken (168h-Ringpuffer für Batt-TTL) liegen nur im RAM und beginnen nach jedem Reboot oder Update neu.

Ein bewusster Chemiewechsel setzt Akku- und Ladewerte wie oben beschrieben zurück. Ein vollständiger Flash-Erase oder eine Dateisystem-Korruption kann ebenfalls Einstellungen löschen. Siehe [POWER_MANAGEMENT.md — Statistik-Persistenz](POWER_MANAGEMENT.md#11-statistik-persistenz) für technische Details.

### 23. Warum braucht das Repeater-Board eine korrekte Uhrzeit?

Die Firmware nutzt die RTC (Real-Time Clock) für mehrere Schutzmechanismen. Eine falsch gehende Uhr führt nicht zum Totalausfall — Pakete werden weiterhin weitergeleitet — aber es treten spürbare Probleme auf:

- **Adverts werden verworfen:** Jedes Advert ist kryptographisch signiert (Ed25519 über Public Key + Zeitstempel + App-Daten). Empfänger vergleichen den enthaltenen Zeitstempel mit dem zuletzt gespeicherten Wert und ignorieren kleinere oder gleiche Timestamps als Replay-Attacke. Der bestehende Kontakt-Eintrag auf anderen Nodes bleibt erhalten, wird aber nicht mehr aktualisiert — Name, Position und „zuletzt gesehen" veralten zunehmend.
- **Debug-Logs mit falschen Zeitstempeln:** `getLogDateTime()` zeigt falsche absolute Uhrzeiten. Relative Berechnungen wie „zuletzt gehört vor X Sekunden" bleiben korrekt, da sie intern dieselbe (falsche) Clock-Quelle nutzen.

Login, Admin-Befehle und der Rate-Limiter sind **nicht betroffen** — Login/Befehle vergleichen ausschließlich Client-Timestamps untereinander, und der Rate-Limiter nutzt nur relative Zeitdifferenzen, die bei monoton laufender Uhr korrekt bleiben. Ein `clock sync` kann also jederzeit nach dem Einloggen ausgeführt werden.

**Wie wird die Uhr gesetzt?**
Das Inhero MR2 hat eine Hardware-RTC, die bei einem normalen Reboot die Zeit behält. Wird der Akku getrennt oder die 3.3V-Rail per Onboard-Switch abgeschaltet, verliert der RV-3028 seine Zeit und fällt auf den POR-Default (Januar 2000) zurück. Die Uhr kann über CLI (`clock sync` oder `time <epoch>`) von einem Admin-Client gesetzt werden. Der Repeater wird **nicht automatisch** von Clients synchronisiert.

> **Empfehlung:** Nach jedem Akkuwechsel oder Abschaltung der 3.3V-Rail des Boards per Onboard-Switch zeitnah `clock sync` über die CLI ausführen. Ein normaler Reboot ist unkritisch.

---

### 24. Warum kann die Repeater-Uhr nicht zurückgestellt werden?

`clock sync` und `time <epoch>` erlauben nur ein **Vorstellen** der Uhr — Zurückstellen wird mit `ERR: clock cannot go backwards` abgelehnt.

**Warum?** Die Firmware nutzt steigende Timestamps als Schutz gegen Replay-Attacken. Sowohl Adverts als auch Admin-Befehle werden verworfen, wenn ihr Timestamp kleiner oder gleich dem zuletzt gespeicherten ist. Da andere Nodes im Mesh den letzten (hohen) Timestamp gespeichert haben, würde ein Uhrrücksprung dazu führen, dass neue Adverts meshweit abgelehnt werden.

**Lösung: `clkreboot`** — setzt die Uhr auf einen niedrigen Wert zurück und startet das Board neu; dabei werden die Replay-Zeitstempel je Client zurückgesetzt (gespeicherte Client-Einträge bleiben erhalten). Danach `clock sync` ausführen, um die korrekte Zeit zu setzen.

> **Hinweis:** Nach `clkreboot` werden Adverts vorübergehend von Nodes verworfen, die noch den alten Timestamp gespeichert haben. Die Sichtbarkeit normalisiert sich, sobald die Einträge dort ablaufen.

Siehe auch [FAQ #23](#23-warum-braucht-das-repeater-board-eine-korrekte-uhrzeit).

---

## Siehe auch

- [README.md](README.md) — Übersicht, Feature-Matrix und Diagnose
- [DATASHEET.md](DATASHEET.md) — Hardware-Datenblatt, Pinouts und Spezifikationen
- [QUICK_START.md](QUICK_START.md) — Inbetriebnahme und CLI-Setup
- [CLI_CHEAT_SHEET.md](CLI_CHEAT_SHEET.md) — Alle Board-spezifischen CLI-Kommandos
- [POWER_MANAGEMENT.md](POWER_MANAGEMENT.md) — Vollständige technische Dokumentation
- [BATTERY_GUIDE.md](BATTERY_GUIDE.md) — Akkuchemie-Vergleich und Einsatzempfehlungen
