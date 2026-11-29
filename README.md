# Low-Spec Flight Sim

Simulatore di volo acrobatico in C++17 senza dipendenze esterne, pensato per PC modesti.
Si decolla dall'isola, si eseguono acrobazie per fare punti (con moltiplicatore combo) e si
riatterra sul piazzale per fare rifornimento.

- **Renderer OpenGL 3.3** (ombre PCF, nebbia, MSAA) con **fallback automatico** al renderer CPU.
- **Renderer CPU** stile voxel/Comanche, ~6 ms a 1280×720 su un core.
- Simulazione a 60 Hz fissi con interpolazione, separata da OS e grafica (`sim_core`).
- Windows (Win32 + WGL) e Linux (X11 + GLX).

## Comandi

| Tasto | Azione |
|---|---|
| W / S | Aumenta / riduce manetta (S al minimo a terra = freni) |
| ↓ / ↑ | Muso su / muso giù |
| ← / → | Rollio a sinistra / destra (in verticale lento: pivot dell'hammerhead) |
| G | Carrello su/giù — su = *Stunt Mode* (comandi rapidi), giù = *Land Mode* (comandi morbidi) |
| F | Flap 0 / 15° |
| R | Reset sulla pista 09 |
| F2 / F3 | Wireframe / camera follow |
| Esc | Esci |

## Punteggio

Le acrobazie vengono riconosciute quando l'aereo torna dritto e livellato.
Ogni acrobazia aumenta il moltiplicatore combo (fino a ×5); la combo scade dopo 6,5 s senza nuove acrobazie.

| Manovra | Punti base |
|---|---|
| Aileron roll / Barrel roll | 300 / 450 |
| Double roll / Triple roll | 750 / 1400 |
| Inside loop / Outside loop | 500 / 750 |
| Immelmann / Split-S | 550 / 550 |
| Hammerhead (stall turn) | 650 |
| Inverted pass (3 s rovescio) | 400 + 110 pt/s |
| Knife-edge pass (2,5 s) | 350 + 95 pt/s |
| Passaggio radente (< 16 m, > 24 m/s) | 75 pt/s (180 pt/s rovescio) |
| Volo dentro l'hangar | 600 |
| Atterraggio sul piazzale: morbido / normale | 800 / 450 |
| Atterraggio fuori pista (senza carburante) | 200 |

Gli atterraggi valgono punti solo se durante il volo si è saliti oltre 25 m dal suolo.
Il carburante dura ~100 s a manetta piena; si rifornisce fermi sul piazzale/pista.

## Build

**CMake (consigliato)**

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release      # test di regressione headless
```

Su Linux servono gli header di X11 e OpenGL (es. `libx11-dev libgl-dev`).
Di default il binario usa solo il set base x86-64 (SSE2) e gira anche su CPU senza AVX;
`-DLOWSPEC_NATIVE_ARCH=ON` ottimizza per la CPU della macchina di build (binario non portabile).

**Script rapidi (g++ / MinGW)**: `build.sh` (Linux) o `build.bat` (Windows).

## Opzioni da riga di comando

```
--width <px> / --height <px>   Dimensione finestra (default 1280x720)
--backend=gl | --backend=sw    Renderer (gl con fallback automatico, sw = CPU)
--sw                           Uguale a --backend=sw
--headless [N]                 N frame senza finestra (benchmark), poi esce
```

## Struttura

```
src/core/      tipi, clock a passo fisso, terreno analitico condiviso fisica/grafica
src/sim/       modello di volo, collisioni, riconoscimento acrobazie, punteggio
src/render/    interfaccia backend + OpenGL 3.3 + renderer CPU
src/platform/  finestra/input Win32 e X11, AppHost (loop di gioco)
tests/         test headless di fisica, punteggio e renderer CPU
```
