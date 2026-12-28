# Programmi da installare (Windows)

| Programma | A cosa serve | Come installarlo | Verifica |
|-----------|--------------|------------------|----------|
| Git for Windows | repository e shell Bash per Claude Code | git-scm.com/downloads/win | `git --version` |
| Claude Code | l'agente | PowerShell: `irm https://claude.ai/install.ps1 \| iex` | `claude --version` |
| GitHub CLI | release | `winget install GitHub.cli`, poi `gh auth login` | `gh auth status` |
| Python 3.12 | script, CAD | `winget install Python.Python.3.12` | `python --version` |
| PlatformIO Core | firmware | estensione VS Code; aggiungere `%USERPROFILE%\.platformio\penv\Scripts` al PATH | `pio --version` |
| Compilatore GCC (MinGW-w64, es. via MSYS2) | test `native` | msys2.org, pacchetto `mingw-w64-ucrt-x86_64-gcc`, aggiungere al PATH | `g++ --version` |
| KiCad 10 | schema, PCB, export | kicad.org/download; aggiungere la cartella `bin` al PATH | `kicad-cli version` |
| Java (JDK) | Freerouting | la versione richiesta dalla release di Freerouting scelta (es. da adoptium.net) | `java -version` |
| Freerouting (.jar) | sbroglio automatico | github.com/freerouting/freerouting/releases, salvare in `C:\tools\freerouting.jar` | `java -jar C:\tools\freerouting.jar -help` |
| build123d, trimesh, PyYAML | CAD e controlli | `python -m venv .venv`, `.venv\Scripts\activate`, `pip install build123d trimesh pyyaml` | `python -c "import build123d"` |

Facoltativi: VS Code, OrcaSlicer (o il tuo slicer), driver USB-seriale se la porta UART della DevKit non compare.

## Avvio
1. Clona il repository e copia dentro il contenuto del pacchetto (compresa la cartella `.claude`). Se il vecchio `CLAUDE.MD` esiste, eliminalo: verrebbe confuso con il nuovo `CLAUDE.md`. Fai commit e push.
2. Apri il terminale nella cartella, con il venv attivo, e avvia `claude --permission-mode auto`
   (se la modalità auto non è disponibile: `claude`, e approva i comandi nuovi quando richiesto).
3. Scrivi `/avvia`. Per riprendere dopo una pausa o un limite d'uso: di nuovo `/avvia`.

Claude Code deve avere accesso a internet. Con il piano Pro è probabile che il lavoro richieda più sessioni: lo stato è salvato in `docs/STATO.md`.
Non collegare la stazione durante il lavoro: flash e collaudo li fai tu.
