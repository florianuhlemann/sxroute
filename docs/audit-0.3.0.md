# Audit sxroute 0.3.0

Stand: 2026-12-23, Commit `ce25089`. Geprüft: alle Quelldateien (`router/src/main.rs` vollständig gelesen, alle
Python-Dateien, Skripte, README, CHANGELOG).

**So wurde geprüft:** Quelltext gelesen, `cargo clippy` (Standard, dazu `pedantic`/`nursery` und
`incompatible_msrv`), `rustfmt --check`, `shellcheck`, ein eigenes AST-Skript für ungenutzte Namen (Python-Linter sind
nicht installiert), Profil mit `sample`. Verdachtsfälle wurden mit kleinen Eingaben oder einem Testboard in KiCad
10.0.7 nachgestellt. „Bestätigt“ heißt: Das Fehlverhalten wurde beobachtet.

**Ausgangslage:** 25 von 25 Tests bestehen. Keine Compiler-Warnung.

Schwere: **hoch** = falsches Ergebnis auf echten Boards möglich, **mittel** = Absturz, irreführende Ausgabe oder
deutliche Zeitverschwendung, **niedrig** = Wartbarkeit.

## Übersicht

| Nr. | Schwere | Befund | Status |
|---|---|---|---|
| K1 | hoch | Netzklassen-Muster mit Platzhaltern werden ignoriert | behoben |
| K2 | hoch | Platinenkontur nur als Rechteck, Ausschnitte werden überfahren | behoben |
| K3 | hoch | Lochabstand zu Bohrungen ohne Kupfer (NPTH) fehlt | behoben |
| K4 | hoch | Abstand Via-Bohrung zu Pad-Bohrung wird nicht geprüft | behoben |
| K5 | hoch | Kupfer-Grafiken sind kein Hindernis | behoben |
| K6 | mittel | `refine` nach Fan-out verdoppelt die Fan-out-Vias | behoben |
| K7 | mittel | Absturz bei Paar-Netz mit nur einem Pad | behoben |
| K8 | mittel | Unvollständige `router.json` stürzt ab, Tippfehler bleiben unbemerkt | behoben |
| K9 | mittel | Ungültige Eingaben enden in einem Rust-Panic oder werden angenommen | behoben |
| K10 | mittel | Offenes Paar meldet Längendifferenz 0 | behoben |
| K11 | mittel | Variantenlauf stürzt ab, wenn alle Varianten scheitern | behoben |
| K12 | niedrig | `B.Cu` fest verdrahtet, umbenannte Lagen werden falsch bewertet | behoben |
| K13 | niedrig | `hole_edge` wird als benutzte Regel gemeldet, aber nie benutzt | behoben |
| K14 | niedrig | Falsche Begründung „the board has 2“ im Regelbericht | behoben |
| K15 | niedrig | `bench/check_out.py` kennt keine gedrehten Pads und keine Pad-Bohrungen | behoben |
| P1 | mittel | Letzter Durchgang läuft auf einem Kern | behoben |
| P2 | mittel | Letzter Durchgang prüft unveränderte Netze erneut | behoben |
| P3 | mittel | Flutfüllung `pocket` nutzt eine Hash-Tabelle je Zelle | behoben |
| P4 | mittel | Aussichtslose Pads lösen drei weitere volle Versuche aus | behoben |
| T1 | niedrig | Toter Code und Reste | behoben |
| T2 | niedrig | Eingabefelder ohne Nutzer und ohne Doku | behoben |
| S1 | niedrig | 30 Clippy-Warnungen, 256 Formatabweichungen | behoben |
| S2 | niedrig | Doppelter Code (Union-Find 4×, Geradenschnitt 3×) | behoben |
| S3 | mittel | Eine Quelldatei mit 5302 Zeilen, `run()` mit rund 425 Zeilen | behoben |
| S4 | mittel | Keine Unit-Tests, keine Tests für die Python-Seite, keine CI | behoben |
| S5 | mittel | `LICENSE` fehlt, `Cargo.toml` nennt MIT | behoben |
| S6 | niedrig | `make_dist.sh` verschluckt Build-Fehler | behoben |
| D1 | mittel | README-Aussagen, die nicht stimmen | behoben |
| D2 | niedrig | Fehlende oder veraltete Doku | behoben |

## 1. Korrektheit der Annahmen

**K1: Netzklassen-Platzhalter.** `project_rules.net_class()` schlägt nur exakte Namen nach. Die README verspricht
„exact names or wildcards“. Auf dem Testboard mit den Mustern `+*`, `+3*` und `B?S`:

| Netz | KiCad | sxroute |
|---|---|---|
| `+5V` | Power, 0,6 mm | Default, 0,2 mm |
| `+3V3` | Power, 0,6 mm | Default, 0,2 mm |
| `BUS` | Wide, 0,4 mm | Default, 0,2 mm |
| `ASG` (direkte Zuordnung `netclass_assignments`) | Power, 0,6 mm | Default, 0,2 mm |

Versorgungsnetze werden also ohne Hinweis zu dünn geroutet. DRC meldet das nicht zwingend, denn die Klassenbreite ist
dort kein Mindestmaß. Boards, deren Muster exakte Namen sind, sind nicht betroffen.

**K2: Platinenkontur.** Der Adapter gibt nur das umschließende Rechteck weiter. Auf dem C-förmigen Testboard lief ein
Netz quer durch den Ausschnitt (DRC: `copper_edge_clearance`, Abstand 0). Dazu zieht der Adapter fest 0,05 mm für die
Linienbreite der Kante ab. Das stimmt nur bei 0,1 mm breiten Linien, bei 0,2 mm liegt die Kante 0,05 mm daneben.

**K3: NPTH-Bohrungen.** Sie gehen als Pad ohne Netz ein und bekommen nur den Netzabstand, nicht `min_hole_clearance`.
Bestätigt: gefordert 0,4 mm, erreicht 0,35 mm, DRC-Fehler.

**K4: Via-Bohrung zu Pad-Bohrung.** Der Router kennt die Bohrung bedrahteter Pads nicht. Bei 60 Zufallsboards mit
0,5 mm Loch-zu-Loch-Regel lag auf 35 mindestens ein Via zu nah an einer Pad-Bohrung.

**K5: Kupfer-Grafiken.** Flächen, Linien und Texte auf Kupferlagen werden nicht gelesen. Bestätigt: Ein Netz lief durch
ein gefülltes Rechteck auf `F.Cu`. KiCads DRC meldet das bei Grafiken ohne Netz nicht. Laufen zwei Netze durch dieselbe
Fläche, sind sie auf der Platine kurzgeschlossen.

**K6: `refine` nach Fan-out.** Der Startzustand enthält die Fan-out-Vias schon, der Router legt sie noch einmal an
(1 Via vorher, 2 nachher).

**K7:** `ValueError: max() arg is an empty sequence`, wenn ein Mitglied eines erkannten Paars nur ein Pad hat.

**K8:** Eine `router.json` nur mit `pref_clearance` endet mit `KeyError: 'priority'`. Unbekannte Schlüssel
(Tippfehler) werden stillschweigend übergangen, ebenso unbekannte Felder in der Router-Eingabe.

**K9:** Raster 0, falsche Netz-, Pad- oder Lagen-Indizes und kaputtes JSON enden mit Rust-Panic (Exit 101). Keine Lagen,
eine umgedrehte Kontur und falsche Pad-Indizes in `direct` werden ohne Meldung angenommen. Ein `expand_limit` über etwa
134 Mio. würde außerdem die 32-Bit-Zustandsnummern überlaufen lassen (aus dem Code abgeleitet, nicht nachgestellt).

**K10:** Sind beide Netze eines Paars offen, steht in der Ausgabe `skew: 0.0`. Das liest sich wie perfekt abgeglichen.

**K11:** `elites[0]` auf leerer Liste. Die Fehlermeldung des Routers geht dabei verloren. Aus dem Code abgeleitet.

**K12:** `variants.py` misst die Unterseite über den Namen `B.Cu`, KiCad erlaubt aber eigene Lagennamen.

**K13 / K14:** `physical_hole_clearance` zur Kante steht im Regelbericht als benutzt, der Router bekommt den Wert nie.
Regeln zu `In1.Cu`/`In2.Cu` werden mit „the board has 2“ abgelehnt, auch auf Boards mit mehr Lagen.

**K15:** Das Prüfskript nimmt für gedrehte Pads das umschließende Rechteck (falscher Alarm) und prüft Bohrungen nur
zwischen Vias verschiedener Netze. K4 konnte es deshalb nicht finden.

**Annahmen, die stimmen:** Gekreuzte Leiterbahnen eines Netzes zählen in KiCad als verbunden. Die Achsenformel für
gedrehte Pads passt bei 30°, 60° und 135°. Vias desselben Netzes kamen sich auf 4 echten und 60 Zufallsboards nie zu
nah. Die Speicherschätzung ist eine obere Grenze (geschätzt 1,14 bis 2,86 GB, gemessen 0,59 bis 1,32 GB). Rust 1.80 als
Mindestversion: Clippy findet keine neuere API, ein Bau mit 1.80 wurde nicht versucht.

## 2. Performance

Ausgangswerte (Seed 0, je zwei Läufe gleichzeitig auf 8 Kernen):

| Board | Gesamt | davon Aushandlung + Reparatur | davon Abschluss | Speicher |
|---|---|---|---|---|
| 2 Lagen | 11,4 s | 3,7 s | 7,7 s | 0,68 GB |
| 4 Lagen | 18,4 s | 14,2 s | 4,2 s | 1,04 GB |
| 6 Lagen | 28,0 s | 20,9 s | 7,0 s | 1,32 GB |
| 2 Lagen, fixes Kupfer | 9,0 s | 2,9 s | 6,1 s | 0,59 GB |

- **P1:** Der letzte Durchgang rechnet Netz für Netz auf einem Kern. Auf 2 Lagen sind das zwei Drittel der Zeit.
- **P2:** Er wiederholt alle Netze, bis nichts mehr besser wird, auch wenn sich seit der letzten Prüfung nichts
  geändert hat.
- **P3:** `pocket` belegt samt Hash-Tabelle rund ein Viertel der Rechenzeit auf 2 Lagen.
- **P4:** Pads, die feste Dinge einschließen, kann kein Seed verbinden. `board_route.py` startet trotzdem bis zu drei
  weitere Läufe.
- Der Rest ist fast nur die A*-Suche selbst (65 % auf 2 Lagen, über 90 % auf 6 Lagen).

## 3. Toter Code

- **T1:** Umgebungsvariable `SXDEBUG` mit Zählfeld `why` (nirgends dokumentiert); Parameter `n` in `path_len` (nur
  `let _ = n`); Zweig `nl >= 64` bei höchstens 31 Lagen; leerer `else`-Zweig in `drop_micro_jogs`; `import os` in
  `refine.py`; Parameter `rules` in `pairs()`; alter Pfad `../../board_route.py` in `test_keep.py`; Option
  `--keep-locked` (doppelt zu `--keep locked`).
- **T2:** Kein Nutzer und keine Doku: `ripup_k`, `shove_steps`, `pf_cap`, `window_margin`, `fixed_margin`, `h_weight`,
  `nets[].root`. Nur Tests nutzen `window_widen`.

## 4. Statische Analyse

- **S1:** 30 Clippy-Warnungen (Stilfragen, keine Fehler), `rustfmt` würde 256 Stellen ändern.
- **S2:** Union-Find steht viermal in `main.rs`, der Schnitt zweier Geraden dreimal.
- `shellcheck`: zwei Hinweise zu `tr`. `unsafe` kommt nicht vor.

## 5. Entwicklungspraxis

- **S3:** Ein- und Ausgabe, Geometrie, Raster, Suche und Ablauf stehen in einer Datei.
- **S4:** Die 25 Funktionstests sind gut (jeder mit Gegenprobe), laufen aber nur von Hand. Regelleser, Adapter und
  Variantenlauf haben keine automatischen Tests; K1, K7, K8 und K11 wären dort aufgefallen.
- **S5:** Ohne Lizenzdatei gilt rechtlich nicht, was `Cargo.toml` angibt.
- **S6:** Der Build im Paketskript schreibt nach `/dev/null`; scheitert er, endet das Skript ohne Meldung.

## 6. Dokumentation

- **D1, stimmt nicht:**
  - „Searches run on all cores“: Es sind höchstens `batch` Netze gleichzeitig, also 4 Kerne (gemessen).
  - `threads: 0 = all cores`: ebenso.
  - Netzklassen-Muster „exact names or wildcards“: siehe K1.
  - Unter „Limits“ fehlen Kontur (K2) und Kupfer-Grafiken (K5).
- **D2:** `ripup_k` und die anderen Felder aus T2 fehlen in der Feldtabelle; Kommentar „2.4 fan-out“ verweist auf eine
  Wunschliste, die nicht im Repo liegt; der Kommentar zur Suche nennt die Schätzung „consistent“, bei gekoppelten Paaren
  ist sie das nicht.

## 7. Bearbeitung

Alle Befunde sind in Version 0.4.0 bearbeitet (Stand 2026-12-23).

| Nr. | Was geändert wurde | Nachweis |
|---|---|---|
| K1 | Der Adapter fragt KiCad nach den Klassen jedes Netzes. Mindestwerte aus `.kicad_dru` gelten für jede Klasse eines Netzes | `test_adapter.py` (4 Netze), `test_python.py` |
| K2 | Echte Kontur als Polygon; Ausschnitte werden Sperrflächen mit Kantenabstand | `test_adapter.py`, DRC 0 Fehler |
| K3 | Neues Feld `pads[].drill`, Langlöcher als Sperrfläche. Dabei gefunden: KiCad behandelt blanke Langlöcher als Platinenkante, dort gilt auch der Kantenabstand | Test `bare-hole`, `test_adapter.py` |
| K4 | Vias halten Abstand zu Pad-Bohrungen, auch im eigenen Netz | Test `holes`; 60 Zufallsboards: 35 mit Fehler vorher, 0 nachher |
| K5 | Zeichnungen und Texte auf Kupferlagen sind Hindernisse. Verbindet eine Zeichnung Pads mehrerer Netze, wird sie genannt und nicht als Hindernis geführt | `test_adapter.py` |
| K6 | Doppeltes Fan-out-Kupfer wird aus `start` entfernt | Test `start-fanout` |
| K7, K8, K11 | Abgefangen; `router.json` ergänzt die Vorgaben, unbekannte Schlüssel werden genannt | `test_adapter.py`, `test_python.py` |
| K9 | Eingabeprüfung mit Exit 2 und Feldname | Test `bad-input` (10 Fälle) |
| K10 | `skew` ist `null`, solange ein Netz offen ist | Test `open-pair` |
| K12, K13, K14 | Letzte Lage statt `B.Cu`; `hole_edge` wirkt auf den Kantenabstand; Begründung nennt die Bedingung | `test_python.py` |
| K15 | Prüfskript kennt gedrehte Pads und Pad-Bohrungen | findet K4 beim alten Router (2 Fehler), beim neuen 0 |
| P1, P2, P3 | Letzter Durchgang auf allen Kernen, unveränderte Netze übersprungen, Bitmarken | Kupfer auf 4 Boards bitgleich |
| P4 | Router meldet `hopeless`, der Adapter hört dann auf | nachgestellt: 1 statt 4 Läufe |
| T1, T2 | Entfernt; die Werte der unbenutzten Felder sind Konstanten | Kupfer bitgleich |
| S1, S2 | Clippy ohne Warnung, `rustfmt.toml`, gemeinsame Funktionen. Eine Clippy-Regel (`needless_range_loop`) ist begründet abgeschaltet | `cargo clippy -- -D warnings` |
| S3 | 14 Dateien statt einer; `run()` und `main()` in benannte Schritte zerlegt | Kupfer bitgleich |
| S4 | 5 neue Routertests (30), 7 Unit-Tests in Rust, 12 Python-Tests, ein KiCad-Testboard, CI-Datei | alle bestanden, auch in der CI |
| S5, S6 | `LICENSE` (MIT, „the sxroute authors“); Build-Fehler im Paketskript sichtbar | Paket gebaut und ausgepackt getestet |
| D1, D2 | README, CHANGELOG und Kommentare berichtigt | |

**Zeiten danach** (ein Lauf zur Zeit, alt und neu direkt nacheinander):

| Board | 0.3.0 | 0.4.0 | Speicher 0.3.0 | Speicher 0.4.0 |
|---|---|---|---|---|
| 2 Lagen | 10,5 s | 6,0 s | 0,67 GB | 0,98 GB |
| 4 Lagen | 16,8 s | 13,7 s | 1,02 GB | 1,26 GB |
| 6 Lagen | 25,1 s | 21,0 s | 1,33 GB | 1,70 GB |
| 2 Lagen, fixes Kupfer | 8,3 s | 4,5 s | 0,59 GB | 0,89 GB |

Verworfen: die Entfernungsschätzung der Suche je Zelle zu merken. Das sparte 4 % Instruktionen, aber keine Zeit.

**Nicht geprüft oder offen:**
- Das große synthetische Board (180 × 110 mm) wurde nicht neu gemessen.
- Ein Bau mit Rust 1.80 wurde nicht versucht, nur per Clippy geprüft.
- Längenregeln, Pin-Tausch, Broadside und Busbündel laufen weiter nur in den Routertests, nicht auf einem KiCad-Board.
- Bei bedrahteten Langlöchern wird angenommen, dass der Kupferring den Abstand Loch zu Kupfer abdeckt.
- Lange Funktionen gibt es noch in der Suche (`astar`, `route_net`); sie sind zeitkritisch und blieben unverändert.
