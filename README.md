# OAPW Batch-Prozessor 1.0

Rechnet eine ganze Musikbibliothek offline unter Anwendung des RACE-Algorithmus (nach R. Glasgal et al.) um und legt sie als gespiegelten Verzeichnisbaum ab, z. B. für Navidrome, mpd/myMPD oder beliebige andere Musik-Verwaltungsprogramme. Gerechnet wird mit denselben Bausteinen wie im OAPW_Player V21.4: `FirCrossover` (FIR, 32767 Taps), `FirEq` und die rekursive RACE-Schleife. Bass und Höhen laufen fest an RACE vorbei. Lauffähig auf RPi unter Debian/Trixie und unter macOS. Der Code sollte auch ohne großen Aufwand auf andere Plattformen portierbar sein, ist aber nur auf den genannten Plattformen getestet. 

Die neu erzeugten Musik-Dateien (.flac oder .wav) können anschließend ohne weitere Hardware-Voraussetzungen auf beliebigen Stereo-Wiedergabeketten abgespielt werden, um Vergleiche mit normalen Stereophonie-Aufnahmen zu ermöglichen, und zwar ohne Hardware-Investitionen und/oder Bastelarbeiten in DiY-Projekten. Eine Aufstellung der Lautsprecher in einem Winkel von ca. 10° bis 20° zum Hörer ist ideal für den phänomenalen Effekt: Stark verbreiterte Stereo-Bühne bis ca. 160°, sehr präzise Ortung einzelner Instrumente und Vokalisten in deren ursprünglicher Lokalisation, "Live-Charakter" der Wiedergabe, etc.

## Bauen

```bash
sudo apt install build-essential pkg-config libsndfile1-dev libflac-dev libfftw3-dev
make ARCH=-mcpu=cortex-a72        # RPi4  (RPi5: cortex-a76, Mac: einfach make)
```

Im Ordner liegen dieselben Dateien `RACEDspEngine.cpp/.h` und `FirEq.cpp/.h` wie in den anderen Versionen von OAPW_Player. Am Player selbst ändert sich nichts.

## Aufruf über die Kommandozeile
Das hier genannte Beispiel nutzt in der audiophilen HighEnd-Praxis bewährte Startparameter: 
Delay 68µsec, Attenuation -2.3dB, untere Trennfrequenz 600Hz, obere 3500Hz, konservativer Gain von -1.0dB um Übersteuern zu vermeiden. Bei Aufnahmen mit hohem Dynamik-Umfang kann es notwendig werden, gain auf niedrigere Werte (also z.B. -2.0 oder tiefer) abzusenken. Die Software meldet Übersteuerungen während der Konvertierung im log. 

```bash
./oapw_batch --in /mnt/raid/music/flac --out /mnt/raid/music/flac_race \
             --delay 68 --attenuation -2.3 --low 600 --high 3500 --gain -1.0
```

| Option | Bedeutung | Standard |
|---|---|---|
| `--delay` | Interaural Delay in µs | 68 |
| `--attenuation` / `--att` | Dämpfung, ≤ 0 dB | -2.3 |
| `--center` | Center-Parameter p (0…1) | 0.1 |
| `--low` / `--high` | Trennfrequenzen in Hz | 400 / 4530 |
| `--gain` | Headroom, -24…+6 dB | 0.0 |
| `--eq-band B,F,Q,G` | EQ-Band 1…3, schaltet EQ ein | aus |
| `--no-eq` | EQ aus, auch wenn die Config ihn einschaltet | |
| `--config <Datei>` | Werte aus einer `oapw_config.txt` übernehmen | |
| `--threads <n>` | Anzahl paralleler Dateien | alle Kerne |
| `--force` | alles neu berechnen | |
| `--copy-all` | auch .txt, .pdf, .cue usw. mitkopieren | nur Bilder |
| `--dry-run` | nur anzeigen, nichts schreiben | |
| `--report <Datei>` | CSV-Report | `<Ziel>/oapw_batch_report.csv` |

Mit `--config` übernehmen Sie die Hörparameter des Players (delay, att, center, freqLow, freqHigh, eq). Werte auf der Kommandozeile haben Vorrang. `vol` und `makeupGain` werden ignoriert; der Pegel kommt nur aus `--gain`.

## Was passiert mit den Dateien

- **FLAC → FLAC 24 Bit, WAV → WAV 24 Bit.** Die Abtastrate bleibt gleich, die Länge ist sample-genau identisch, die FIR-Latenz wird ausgeglichen.
- **Tags:** Alle Vorbis-Comments werden übernommen, auch ALBUMARTIST, DISCNUMBER und MUSICBRAINZ_*. Eingebettete Cover bleiben erhalten. Neu dazu kommen eine Seektable (alle 10 s, für schnelles Spulen), 8 KiB Padding und das Tag `OAPW_RACE` mit den verwendeten Parametern.
- **WAV-Tags:** Nur die RIFF-INFO-Felder werden übernommen (Titel, Künstler, Album, Nr., Genre, Datum). ID3-Chunks in WAV-Dateien gehen verloren.
- **Bilder** (jpg, png, …) werden mitkopiert. Mono- und Mehrkanaldateien werden unverändert kopiert, damit die Bibliothek vollständig bleibt.
- **Übersteuerungen** werden pro Datei angezeigt: Anzahl der Samples je Kanal, Anzahl der Stellen und die Spitze in dBFS. Diese Samples werden auf 24-Bit-Vollaussteuerung begrenzt; anders lässt sich PCM nicht schreiben. Am Ende empfiehlt das Programm einen `--gain`-Wert für eine Bibliothek ganz ohne Übersteuerung. Gezählt werden Sample-Spitzen, keine Intersample-Peaks.
- **Wiederaufnahme:** Fertige Dateien mit denselben Parametern werden übersprungen. Halbfertige Dateien tragen die Endung `.oapwtmp` und werden nie unter dem Endnamen abgelegt. Nach Strg+C setzt ein erneuter Aufruf dort fort, wo er aufgehört hat. Bei geänderten Parametern rechnet das Programm automatisch neu.

## Unterschiede zum OAPW_Player (bewusst)

1. **Delay unter 5 Samples (44,1 / 48 kHz):** Der Player setzt in diesem Fall fest 10 Samples (227 µs bei 44,1 kHz). Das stört ihn nicht, weil er immer mit 192 kHz läuft. Der Batch nimmt stattdessen das nächste ganze Sample: 68 µs werden bei 44,1 kHz zu 3 Samples = 68,0 µs, bei 48 kHz zu 3 Samples = 62,5 µs. Ab 5 Samples gilt die Regel des Players unverändert. Der Programmkopf zeigt die effektiven Werte für alle üblichen Abtastraten.
2. Keine Lautstärkerampe und kein Clamp im DSP-Pfad, durchgehend double-Genauigkeit.
3. Jede Datei wird für sich gerechnet. Bei lückenlosen Übergängen (Live-Alben, Klassik) fehlt an der Titelgrenze das Ausschwingen des Vorgängertitels im RACE-Pfad. Erwartet wird ein sehr kleiner Effekt; ein Albummodus wäre möglich.
4. ReplayGain-Tags werden unverändert übernommen. Durch RACE können sie leicht danebenliegen.

## Tipps für Navidrome und andere Musik-Verwaltungsprogramme

Navidrome oder mpd/myMPD und andere Player sollten die Zielbibliothek als eigenen Musikordner einlesen und FLAC an das graphische Endgerät (iPad, iPhone, Browser) direkt durchreichen (ohne Transcoding). Läuft der Batch auf einem (eher schwachen) RPi4 neben z.B. HQPlayer, dann mit `nice -n 10 ./oapw_batch --threads 2 …`.

## Danksagung

Das Programm ist in wenigen Tagen entstanden als Ableitung aus den vorhergehenden Versionen von OAPW_Player, bei dessen Optimierung Prof. Dr. Dieter Steinhilber entscheidende Hinweise und Verbesserungsvorschläge eingebracht hat. Die Beseitigung von Software-Bugs und finale Codierung entstand mit Unterstützung durch Claude. 
