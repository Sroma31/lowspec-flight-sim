# Low-Spec Flight Sim

Simulatore di volo acrobatico in C++17 senza dipendenze esterne, pensato per girare su PC
con GPU modeste (grafiche integrate, portatili economici, mini-PC).
Si decolla dall'isola, si eseguono acrobazie per fare punti (con moltiplicatore combo) e si
riatterra sul piazzale per fare rifornimento.

- **Renderer OpenGL 3.3** con **preset di qualità** (Low / Medium / High / Auto) che scalano
  risoluzione 3D, antialiasing, ombre e complessità degli shader.
- **Renderer CPU** stile voxel/Comanche come rete di sicurezza se OpenGL 3.3 non è disponibile.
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
| F4 | Cambia qualità grafica: Auto → Low → Medium → High |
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

## Qualità grafica

| Preset | Risoluzione 3D | Antialiasing | Ombre | Shading |
|---|---|---|---|---|
| Low | 50% | no | solo ombra a macchia sotto l'aereo | semplice |
| Medium | 75% | MSAA 2× | shadow map 1024 (4 campioni) | semplice |
| High | 100% | MSAA 4× | shadow map 1024 (PCF 3×3) | dettagliato (rumore procedurale, schiuma) |

La scena 3D viene disegnata in un buffer alla risoluzione del preset e poi ingrandita;
l'HUD è sempre a risoluzione piena. In **Auto** (predefinito) il preset iniziale è scelto dal
nome della GPU (grafiche integrate vecchie e renderer software → Low, integrate recenti → Medium,
schede dedicate → High) e, se la GPU non regge ~60 FPS, il gioco scende di un preset da solo.
Il pannello in alto a destra mostra FPS, tempo GPU misurato e il preset attivo.

### Benchmark

```sh
./lowspec_sim --benchmark            # 60 s di volo automatico, vsync off
./lowspec_sim --benchmark 30 --quality=low
```

Un pilota automatico vola sempre lo stesso percorso (decollo e giro dell'isola); alla fine
viene stampato un report con FPS medi, 1% low e tempo GPU per passata (ombre, scena,
upscale, HUD), utile per confrontare preset e macchine.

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
--quality=auto|low|medium|high Qualità grafica (default auto)
--no-vsync                     Disattiva la sincronizzazione verticale
--benchmark [sec]              Percorso automatico + report prestazioni, poi esce
--headless [N]                 N frame senza finestra (renderer CPU), poi esce
```

## Struttura

```
src/core/      tipi, clock a passo fisso, terreno analitico condiviso fisica/grafica
src/sim/       modello di volo, collisioni, riconoscimento acrobazie, punteggio
src/render/    interfaccia backend + OpenGL 3.3 + renderer CPU
src/platform/  finestra/input Win32 e X11, AppHost (loop di gioco)
tests/         test headless di fisica, punteggio e renderer CPU
```
