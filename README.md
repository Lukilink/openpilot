# openpilot für den VW T3 (Branch `t3-1.0`)

Dieser Branch ist **openpilot v1.0** (comma `release-tizi`, für den comma 3X) mit wenigen kleinen Änderungen.
Die ältere Fassung auf openpilot v0.11.2 liegt unverändert im Branch `t3`.
Damit läuft openpilot in einem **VW T3**, der mit Toyota-Teilen und eigenen Arduino-Steuergeräten umgebaut ist.

> ⚠️ Eigenbau, nicht von comma unterstützt. **Nur auf abgesperrtem Gelände testen, nicht auf öffentlichen Straßen.** Du bist selbst verantwortlich.

Die originale openpilot-Beschreibung steht in [README_openpilot.md](README_openpilot.md).

## Die Idee in einem Satz
Der T3 tut auf dem CAN-Bus so, als wäre er ein **Toyota Corolla 2017**. openpilot glaubt also, es fährt einen Corolla, und lenkt, gibt Gas und bremst.

## Stand (29.12.2026)
- ✅ Alle T3-Änderungen aus dem Branch `t3` sind auf openpilot v1.0 übertragen. Der Toyota-Code rechnet im Vergleichstest am Rechner genauso wie auf v0.11.2.
- ⏳ **Mit v1.0 noch nicht im Auto getestet.**
- ⏳ Das Radar erkennt Autos bisher nur auf kurze Entfernung (Einbau prüfen). Darüber fährt openpilot nur mit der Kamera.

### Was v1.0 anders macht als v0.11.2
- **openpilot bremst immer selbst für rote Ampeln und Kurven.** Der Schalter „Experimental Mode“ ist weg. Der T3 hat ein Schaltgetriebe: Beim Anhalten musst du selbst kuppeln, sonst würgt der Motor ab.
- Fahrstil **„entspannt“** hält jetzt denselben Abstand wie „normal“ (1,45 s statt vorher 1,75 s).
- Beim ersten Start lädt der 3X ein neues Betriebssystem (AGNOS 20.8, ca. 2 GB): im WLAN machen.

## Was im Auto steckt
| Teil | Aufgabe |
|---|---|
| comma 3X + Developer Harness | openpilot. Der Harness ist fest in der MAIN-ECU eingebaut |
| Toyota Corolla Lenkung (EPS) | lenkt, wenn openpilot es sagt |
| Toyota Lenkwinkelsensor | meldet den Lenkwinkel (im T3 **kopfüber** eingebaut) |
| Toyota Radar | erkennt Autos vor dir |
| **MAIN-ECU** (kombiniert) | Tempo, Taster, Kupplung, Blinker. Spielt Motorsteuerung, Karosserie und DSU. „Weckt“ das Radar und ersetzt die Toyota-Kamera |
| **GAS-ECU** | öffnet die Drosselklappe über den Tempomat-Aktuator |
| **BRAKE-ECU** | tritt die Bremse über einen Bremsaktor, schaltet das Bremslicht |

Alle drei ECUs sind ein **Arduino Uno** mit CAN-Controller MCP2515 (Bibliothek `autowp-mcp2515`).
Die Arduino-Programme liegen getrennt im Projektordner (`ECU/MAIN_KOMBI`, `ECU/GAS`, `ECU/BRAKE`), nicht in diesem Repository.

## Bedienung im T3
| Taster | openpilot ist aus | openpilot ist an |
|---|---|---|
| 1 | – | **AUS**. Der Set-Speed bleibt gespeichert |
| 2 | **SET**: an mit aktuellem Tempo + 3 km/h | Set-Speed −5 km/h |
| 3 | **RESUME**: an mit dem letzten Set-Speed | Set-Speed +5 km/h |
| 4 | Fahrstil wechseln | Fahrstil wechseln |

- Taster 1 schaltet openpilot **nur aus, nie ein**.
- **Einschalten** geht bei jedem Tempo, auch im Stand. Der Fuß muss von der Bremse sein. Der kleinste Set-Speed ist **15 km/h** (`SET_SPEED_MIN_KMH`).
- openpilot geht aus bei: Taster 1, Bremse, Fehler einer ECU. Die Kupplung schaltet nicht ab.
- **Kupplung** getreten: nur das Gas geht weg, bei jedem Tempo. openpilot lenkt und bremst weiter. Kupplung los → openpilot gibt wieder Gas.
- Das gilt mit den ECU-Sketches MAIN und GAS vom 29.12.2026. Mit älteren Sketches: Einschalten ab 15 km/h, Kupplung pausiert auch die Bremse und schaltet unter 10 km/h ab.
- **Gas geben** pausiert nur Gas/Bremse von openpilot. Die Lenkung bleibt an.
- **Fahrstil** (Taster 4): entspannt, normal oder sportlich („Driving Personality“). Bestimmt vor allem den Abstand zum Vordermann und wie zügig beschleunigt wird. Der 3X zeigt den neuen Stil kurz als Meldung an. Dauerhaft sichtbar unter *Einstellungen → Toggles → Driving Personality*.
- Nach dem Start meldet die Lenkung ca. 10 Sekunden „LKAS Fault“. Das ist normal und verschwindet von selbst.

## Verkabelung

![Verdrahtungsplan](t3/schaltplan.svg)

Der Plan als Datei: [t3/schaltplan.svg](t3/schaltplan.svg)

### CAN-Busse (alle 500 kbit/s)
| Bus | Teilnehmer | Abschluss (120 Ω) |
|---|---|---|
| **Bus 0** Fahrzeug | comma 3X (Harness CAN0), MAIN Modul A, EPS, Lenkwinkelsensor, Radar Leitung A, GAS, BRAKE | an den Enden: **GAS** und **BRAKE** |
| **Bus 1** Radar | comma 3X (Harness CAN1), MAIN Modul B, Radar Leitung B | Radar + Harness |
| **Bus 2** Kamera | comma 3X (Harness CAN2), MAIN Modul C (nur intern, ca. 2 cm) | Harness |

- CAN-Leitungen immer **verdrillt**, Stichleitungen zu den ECUs **kürzer als 30 cm**.
- Kontrolle bei Zündung aus: zwischen CAN-H und CAN-L ≈ **60 Ω**.
- Developer Harness: **CAN0 und CAN2 haben dieselben Farben** (orange/grün). Nur nach Pin-Position zuordnen.
- CAN1 (pink/blau) liegt zweimal am Stecker. Beide Paare sind derselbe Bus, eins reicht. Das andere Paar einzeln isolieren.
- **NIE auf Bus 0 senden:** 0x2E4, 0x412, 0x191, 0x343. Sonst meldet die panda „Harness Relay Malfunction“.

### MAIN-ECU (kombiniert)
Arduino Uno + 3 einzelne MCP2515-Module (Quarz 8 MHz). Versorgung: Zündung → DC-DC-Wandler LM2596 (7,5 V) → Vin.

**Arduino ↔ CAN-Module**
| Modul | Bus | CS | SI / SO / SCK | INT | 120-Ω-Jumper |
|---|---|---|---|---|---|
| A | Bus 0 (Fahrzeug) | D10 | D11 / D12 / D13 | frei | aus |
| B | Bus 1 (Radar) | A0 | D11 / D12 / D13 | frei | aus |
| C | Bus 2 (Kamera) | A1 | D11 / D12 / D13 | frei | aus |

**12-pol Stecker Bedienung**
| Pin | Farbe | Arduino | Geht zu |
|---|---|---|---|
| 1 | grün | A4 | Kupplungsschalter (gegen Masse) |
| 2 | blau | A3 | frei (Reserve) |
| 3 | lila | D3 | Hall-Geschwindigkeitssensor, Signal (Interrupt) |
| 4 | weiß | D4 | Blinker RECHTS (HIGH = an) |
| 5 | braun | D5 | Blinker LINKS (HIGH = an) |
| 6 | rot | D6 | Taster 2: SET / − |
| 7 | orange | D7 | Taster 3: RESUME / + |
| 8 | schwarz | D8 | Taster 4: Fahrstil |
| 9 | grau | D9 | Taster 1: AUS |
| 10 | blau | D2 | frei (Reserve) |
| 11 | gelb (vom EJ22) | **A2** | Tempo-Ausgang → direkt an den Tempo-Eingang des EJ22-Motorsteuergeräts |
| 12 | gelb | A5 | frei (Reserve) |

- Taster und Kupplung schalten **gegen Masse** (interner Pullup, LOW = gedrückt). Die Masse kommt vom Kabelbaum.
- Blinker: Die 12 V der Lampe werden auf 5 V angepasst.
- Blau und Lila kommen je zweimal vor: nur nach Pin-Nummer zuordnen.

**4-pol Stecker CAN**
| Pin | Signal | Geht zu |
|---|---|---|
| 1 | CAN0-H | Bus 0 (EPS, GAS, BRAKE, Lenkwinkelsensor, Radar A) |
| 2 | CAN0-L | Bus 0 |
| 3 | **CAN1-L** | Radar Leitung B |
| 4 | **CAN1-H** | Radar Leitung B |

Achtung: Bei CAN1 ist die Reihenfolge umgekehrt (erst L, dann H).

**4-pol Stecker Strom**
| Pin | Farbe | Geht zu |
|---|---|---|
| 1 | rot | +12 V Dauerplus → Harness 12VIN (Versorgung 3X) |
| 2 | – | +5 V vom Arduino → nur Taster-Einheit |
| 3 | schwarz | Masse |
| 4 | rot | +12 V Zündung → LM2596 → Arduino Vin, Harness IGN |

**Sensoren**
| Sensor | Anschluss |
|---|---|
| Hall-Geschwindigkeitssensor (speedpuls.de) | 12 V und Masse vom Fahrzeug, Signal → D3 (zieht nur gegen Masse) |
| EJ22-Motorsteuergerät, Tempo-Eingang (5 V) | direkt an A2 (12-pol Pin 11). A2 zieht nur gegen Masse (wie der Sensor), sonst hochohmig. Die MAIN rechnet das Hall-Signal auf die Impulszahl des EJ22 um (`EJ22_METER_PRO_IMPULS`). |

### GAS-ECU
Arduino Uno + CAN-Shield Elecfreaks (MCP2515, 16 MHz, CS D10) + Motor-Shield Cytron 10A.

| Stecker | Pin | Arduino | Geht zu |
|---|---|---|---|
| BUS 4-pol | 1 / 2 | Vin / GND | +12 V Zündung (Sicherung 1 A) / Masse |
| | 3 / 4 | Shield CAN-H / CAN-L | Bus 0 (120 Ω an: Bus-Ende) |
| LEISTUNG 6-pol | 1 / 2 | Cytron V+ / GND | +12 V Leistung (Sicherung 10–15 A) / Masse |
| | 3 / 4 | Kanal M (DIR D8, PWM D9) | Tempomat-Aktuator **Motor** |
| | 5 / 6 | Kanal S (DIR D7, PWM D6) | Aktuator **Magnetkupplung** |
| SENSOR 3-pol | 1 / 2 / 3 | 5V / GND / **A3** | Drosselklappen-Poti |

Es gibt **keinen Gaspedal-Schalter**. Die GAS-ECU weiß, wie weit openpilot die Klappe öffnen will. Steht die Klappe (Poti) deutlich weiter offen, tritt der Fahrer selbst aufs Gas: die ECU meldet das auf 0x2C1, openpilot pausiert Gas und Bremse, die BRAKE-ECU löst die Bremse.

### BRAKE-ECU
Arduino Uno + CAN-Shield Elecfreaks (MCP2515, 16 MHz, CS D10) + Motor-Shield Cytron 10A.

| Stecker | Pin | Arduino | Geht zu |
|---|---|---|---|
| BUS 4-pol | 1 / 2 | Vin / GND | +12 V Zündung (Sicherung 1 A) / Masse |
| | 3 / 4 | Shield CAN-H / CAN-L | Bus 0 (120 Ω an: Bus-Ende) |
| LEISTUNG 6-pol | 1 / 2 | Cytron V+ / GND | +12 V Leistung (Sicherung 10–15 A) / Masse |
| | 3 / 4 | Kanal M (DIR D8, PWM D9) | Bremsaktor **Motor** |
| | 5 / 6 | Kanal S (DIR D7, PWM D6) | Bremsaktor **Magnet/Kupplung** |
| SENSOR 3-pol | 1 / 2 / 3 | 5V / GND / **A2** | Bremsdrucksensor ST749 (100 bar) |
| AUSGANG 2-pol | 1 / 2 | **A5** / GND | Bremslicht-Ansteuerung (Relais/Transistor) |

### Steckersystem
Deutsch DT (wasserdicht), Kabel FLRY-B. Wer Spannung liefert, bekommt Buchsen. Leistung, Signale und Bus nie im selben Stecker.

## Was die ECUs auf dem CAN-Bus senden
| ECU | Bus | Nachrichten |
|---|---|---|
| MAIN | 0 | 0x0AA Tempo, 0x1D2/0x1D3 Tempomat, 0x399, 0x614 Blinker, 0x622 Fahrstil-Taster, 0x283/0x344/0x365/0x366/0x4CB (DSU), 0x320, 0x3B7, 0x3BC, 0x610, 0x620 |
| MAIN | 1 | 0x128, 0x141, 0x160, 0x161: DSU-Lebenszeichen an das Radar |
| MAIN | 2 | 0x412 LKAS_HUD (Ersatz für die Toyota-Kamera) |
| GAS | 0 | 0x2C1 GAS_PEDAL (Fahrer gibt Gas, Fehler) |
| BRAKE | 0 | 0x224 BRAKE_MODULE (Fahrer bremst, 40 Hz) |

**Diagnose:** Jede ECU sendet ihren Zustand mit 10 Hz: MAIN 0x5F0 + 0x5F4 (Bus 0) und 0x5F3 (Bus 1), GAS 0x5F1 + 0x5F5, BRAKE 0x5F2 + 0x5F6. Die Nachrichten landen im Log des 3X. Ein Live-Monitor dafür liegt im Projektordner (`tools/t3_monitor.sh`, läuft per SSH auf dem 3X).

## Was in diesem Fork geändert ist
Nur wenige Dateien. Jede Änderung ist im Code mit `VW T3 retrofit` markiert.

1. **`launch_env.sh`** – openpilot startet immer als Corolla 2017
   (`FINGERPRINT="TOYOTA_COROLLA"`). Grund: Im T3 gibt es keine Toyota-Motorsteuerung, die sich bei openpilot melden könnte.

2. **`opendbc_repo/opendbc/car/toyota/interface.py`**
   - openpilot regelt **Gas und Bremse** selbst. Beim echten Corolla 2017 macht das openpilot heute nicht mehr, darum diese Zeile.
   - **Stop-and-Go** an: Die Bremse hält den T3 im Stand.
   - Radstand **2,455 m** (aus dem alten Fork `084_OLD_CAR`). Lenkübersetzung **24** ist nur der Startwert, openpilot lernt die echte beim Fahren.
   - Lenk-Regler: **Torque-Regler mit Selbstlernen** (Startwerte vom Corolla). openpilot lernt beim Fahren, wie stark der T3 auf Lenkmoment reagiert, aber nur, solange der Fahrer nicht mitlenkt. Bis 04.12.2026 war hier der feste PID-Regler aus dem alten Fork.

3. **`opendbc_repo/opendbc/car/toyota/carstate.py`**
   - Der Lenkwinkelsensor ist **kopfüber** eingebaut und 23° verdreht. Der Winkel wird deshalb umgedreht: `-(Winkel + 23)` (wie im alten Fork). Auch die Lenkgeschwindigkeit wird umgedreht.
   - Der **Fahrstil-Taster** (Taster 4 an der MAIN-ECU) kommt über ein freies Bit (`LIGHT_STALK → AUTO_HIGH_BEAM`).
   - Der **Kamera-Bus (Bus 2)** wird nicht gelesen. Im T3 ist er fast leer, und openpilot meldete sonst alle paar Sekunden „CAN Bus Disconnected“.

4. **`opendbc_repo/opendbc/car/toyota/radar_interface.py`** – Wenn das Radar „nicht bereit“ meldet, blockiert openpilot nicht, sondern fährt nur mit der Kamera.

5. **`opendbc_repo/opendbc/car/toyota/carcontroller.py`** – Gas-Regler für den T3:
   - viel sanfterer Integralanteil (ki 0,8/0,5/0,3 statt 3,6/2,4/1,5), ohne Ruck-Vorhersage. Die GAS-ECU setzt die Anforderung direkt in eine Drosselklappen-Stellung um; mit den Corolla-Werten pendelten Gas und Bremse.
   - **Grundgas** (Feedforward): je nach Tempo wird ein fester Wert (ca. 0,1–0,25 m/s²) dazugerechnet, der das Tempo gegen Luft- und Rollwiderstand hält. Vorher musste der Integralanteil das jedes Mal erst aufbauen, das Gas ging dabei langsam an und aus. Bei Bremsanforderung wird das Grundgas ausgeblendet.
   - Die Werte stehen in `T3_TUNE_DEFAULT` und lassen sich am 3X ohne Commit mit **`/data/t3_tune.json`** überschreiben (gelesen beim Start von openpilot).

6. **`tools/t3_long_report.py`** – Auswertung „Tempo halten“ nach einer Fahrt, läuft auf dem 3X:
   ```bash
   cd /data/openpilot && /usr/local/venv/bin/python3 tools/t3_long_report.py
   ```
   Zeigt je Tempo das zum Halten nötige Gas, wie oft das Gas beim Cruisen an/aus geht, die Tempo-Schwankung und einen Vorschlag fürs Grundgas. Mit `--write` wird der Vorschlag nach `/data/t3_tune.json` geschrieben (wirkt nach Neustart).

**Bewusst nicht übernommen** aus `084_OLD_CAR`: abgeschaltete panda-Sicherheit (`allOutput`), „CAN immer gültig“, comma pedal (gibt es nicht mehr), eigenes Auto `OLD_CAR`. Die Sicherheitsprüfungen von openpilot und panda bleiben voll an.

Dazu kommt der Ordner **`t3/`** mit dem Verdrahtungsplan. Er ändert nichts an openpilot.

## Installieren auf dem comma 3X
1. Am 3X: Einstellungen → Software → deinstallieren (oder neues Gerät).
2. Bei der Einrichtung als Software-URL eingeben: `installer.comma.ai/Lukilink/t3-1.0`
3. Fertig. Updates kommen von diesem Branch.

## Auf eine neue openpilot-Version updaten
Alle T3-Änderungen stecken in den Commits, die mit `t3` oder `VW T3 retrofit` beginnen. Für eine neue Version einen neuen Branch auf dem neuen `release-tizi` anlegen und diese Commits übertragen:
```bash
git remote add upstream https://github.com/commaai/openpilot.git
git fetch upstream release-tizi
git checkout -b t3-NEU upstream/release-tizi
git cherry-pick <T3-Commits>
```
Wenn comma die Toyota-Dateien umbaut, gibt es Konflikte. Dann die markierten Stellen von Hand neu einfügen.
