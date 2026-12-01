# cake-autorate-ros

Sterownik limitu łącza LTE dla **MikroTik RouterOS** (RB5009, RouterOS 7.2x), uruchamiany w kontenerze na routerze. CAKE zostaje w RouterOS (simple queue); program nie jest w torze ruchu — czyta liczniki interfejsu i ustawia `max-limit` kolejki przez **RouterOS API (8728)**, na podstawie wzrostu opóźnienia ponad bazowe (algorytm cake-autorate).

> **Eksperyment.** Najpierw uruchamiaj z `dry_run: true` i czytaj logi.

## Pochodzenie i licencja

- Fork [megglos/cake-autorate-go](https://github.com/megglos/cake-autorate-go) od commita **`44e953fd7a239290e21264f2156dfd7ec2ec5e3f`** (2026-11-10), który jest przepisaniem na Go [lynxthecat/cake-autorate](https://github.com/lynxthecat/cake-autorate).
- Algorytm, projekt i badania: lynxthecat i współtwórcy; implementacja w Go: megglos i współtwórcy. Licencja **GPL-2.0** ([LICENSE](LICENSE)), bez zmian.
- Oryginalny README: [README.upstream.md](README.upstream.md); dokumentacja upstreamu: [docs/](docs/). Ścieżka modułu Go (`github.com/megglos/cake-autorate-go`) zostaje bez zmian, żeby nie ruszać plików upstreamu.

## Co dodaje fork

| Funkcja | Opis |
|---|---|
| Backend RouterOS | Liczniki `rx-byte`/`tx-byte` interfejsu (domyślnie `ether1`, co 500 ms) i zapis `max-limit=UL/DL` simple queue (domyślnie `wan`) jednym poleceniem. Dwa połączenia API (odczyt / zapis), deadline na każde wywołanie, ponowne łączenie. |
| Krok i ogranicznik zapisów | Limit jest wielokrotnością kroku (DL 20M, UL 5M). W dół od razu do wartości zaokrąglonej w dół (kilka kroków naraz), ale nie częściej niż co `min_write_interval_s`. W górę o jeden krok, przy wysokim obciążeniu, nie częściej niż co `up_interval_s` od ostatniej zmiany kierunku. |
| Powrót do `base` od dołu | Gdy limit < `base`, obciążenie poniżej `high_load_thr` i brak bufferbloat (ani w oknie opóźnień, ani w ostatnich `base_recover_interval_s`) — +1 krok w stronę `base`, nie częściej niż co `base_recover_interval_s` (domyślnie = `up_interval_s`; 0 = wyłączone), nigdy powyżej `base`. Odpowiednik upstreamowego `shaper_rate_adjust_up_load_low`: bez tego przy `up_only_high_load` limit po spadkach zostawał nisko aż do następnego wysokiego obciążenia. Bufferbloat wstrzymany przez `down_min_load_pct` nie blokuje powrotu. W logu: `[dl] up: recover to base 200000 kbps (1 step; load 3%)`. |
| `above_base_hold_s` | Zejście **ponad** `base` przy niskim obciążeniu (decay, nie bufferbloat) dopiero, gdy obciążenie < `high_load_thr` trwa nieprzerwanie `above_base_hold_s` — licząc od ostatniej zmiany limitu kierunku (zapisu w górę albo poprzedniego kroku w dół) i od ostatniej próbki z wysokim obciążeniem (wysokie obciążenie w trakcie oczekiwania zeruje licznik). Potem −1 krok (nie od razu do `base`), kolejne kroki też co `above_base_hold_s`, nigdy poniżej `base`. Bez tego rdzeń zmniejsza stawkę ×0,99 co sekundę, a zaokrąglenie w dół do kroku dawało zapis 220→200 już 8–20 s po kroku 200→220 (ok. połowa zapisów). Bufferbloat ponad `base` schodzi od razu (z `down_min_load_pct` i `min_write_interval_s`); kroki w górę, powrót do `base` od dołu i IDLE bez zmian. Ten sam mechanizm dla DL i UL. Domyślnie = `up_interval_s`; 0 = wyłączone (zachowanie jak wcześniej). W logu: raz na epizod `[dl] decay held: limit 220000 kbps above base 200000 kbps, 1s low load of above_base_hold_s 45s`, przy zapisie `[dl] down: decay to base 200000 kbps (90 steps; 1 step after 45s low load)`. |
| `idle_restore_base` | W IDLE (brak pingów, stan sprzed snu nieaktualny) — jeśli limit ≠ `base`, ustawienie `base` obu kierunków jednym zapisem (także z góry). Przy zamkniętej bramce zapis czeka na jej otwarcie. Domyślnie `true`; ma pierwszeństwo przed `min_shaper_rates_enforcement`. W logu: `[dl] idle: restore base 200000 kbps (state IDLE)`. |
| Obciążenie względem faktycznego limitu | Algorytm liczy obciążenie względem ustawionego limitu, a nie własnej stawki; jego stawka jest najwyżej krok powyżej limitu. Błąd zapisu = brak zmiany. |
| Bramka „aktywne łącze” | Zapis tylko, gdy aktywna trasa `0.0.0.0/0` wychodzi przez `gate_interface` (`immediate-gw` = `…%ether1`). Po przełączeniu na WAN2 — wstrzymanie (limit ustawia `wan-monitor`). Po powrocie LTE: odczekanie `resume_delay_s`, przejęcie bieżącego limitu, reset bazowych opóźnień. Profil WAN2 (sterowanie limitem na łączu zapasowym) — później. Zmiana limitu przez inny program jest wykrywana i przejmowana. |
| `down_min_load_pct` | Spadek z powodu bufferbloat tylko, gdy szczytowe obciążenie kierunku z ostatnich `down_load_window_s` (domyślnie 5 s) względem limitu ≥ progu. Na LTE opóźnienie skacze też bez ruchu (to nie bufor). Szczyt z okna, a nie bieżąca próbka: przy nagłym spadku pojemności bieżące obciążenie też spada, a spadek limitu jest wtedy potrzebny. Wstrzymane spadki: w logu `held` (najwyżej linia na minutę). Spadek do `base` (decay) nie jest wstrzymywany. Domyślnie 0 (wyłączone). |
| `dry_run` | Zamiast zapisu log `DRY: … max-limit=…`, zapis uznawany za udany. Uwaga: realny limit się nie zmienia, więc obciążenie względem symulowanego limitu jest zaniżone — tryb do oceny decyzji i liczby zapisów, nie przepustowości. |
| Czas w logu | Strefa czasowa wkompilowana (`time/tzdata`) — obraz nie potrzebuje pakietu `tzdata`; zmienna `TZ` (np. `Europe/Warsaw`) ustawia czas w logu. Nagrania (`rec/`) zostają w UTC (nazwa pliku i `start` w nagłówku; zdarzenia mają czas względny). `log_timestamps: false` wyłącza datę/czas na początku linii (RouterOS i VictoriaLogs dodają własny). |
| MTU z YAML | `mtu_dl`/`mtu_ul` zamiast odczytu z sysfs. |
| Nagrywanie | Upstreamowe `record_dir`/`--record` + zdarzenia `ros_sync` (bramka, limit na kolejce) i `ros_write` (zapis + wynik). |
| `replay` | Porównanie trybów offline na nagraniu (patrz niżej). |
| Obraz | `Dockerfile` (kompilacja krzyżowa, obraz `alpine`), workflow [image.yml](.github/workflows/image.yml) → `ghcr.io/main-takesoft/cake-autorate-ros`. |

Nowy kod jest w plikach `ros_*.go`. W plikach upstreamu tylko krótkie haki z komentarzem `// ROS:`:

| Plik | Hak |
|---|---|
| `core.go` | pole `ros`; `rosFlush` po `HandleRate`/`HandlePing`; obciążenie względem `loadBaseKbps`; `applyRate` nie woła `SetRate` w trybie ROS |
| `config.go` | pole `RouterOS` (`routeros:`), wywołanie `finishRouterOS` w `LoadConfig` |
| `controller.go` | pole `ros`, `initROS` w `NewLinkController`, monitor przez API, zdarzenia ROS w pętli, `rosStop`, `SetRate`/`InvalidateShaper` bez shapera |
| `main.go` | podkomenda `replay`; sekcja `routeros` (zakomentowana) w `-defaults`; bez reguł `ip rule` (pinner) w trybie ROS; `rosSetupLogger` (strefa, `log_timestamps`); nazwa nagrania w UTC |
| `recorder.go` | `start` w nagłówku nagrania w UTC |

Usunięte: workflowy OpenWrt/release upstreamu (`openwrt.yml`, `package.yml`, `release.yml`). `build.yml` (testy) zostaje.

## Konfiguracja

Jeden plik YAML z mountu: `/data/config.yaml`. Przykład: [config.ros.example.yaml](config.ros.example.yaml). Sekcja `routeros:` włącza tryb RouterOS (dokładnie jedno łącze, bez `control_socket` i `unshaped`); `min/base/max_rate_kbps` muszą być wielokrotnościami kroku. Hasło API: `password_env` (zmienna środowiskowa kontenera) albo `password_file` — nigdy w repo.

Sprawdzenie pliku: `cake-autorate-ros -config /data/config.yaml -check-config`.

## Obraz

Budowany w GitHub Actions przy pushu na `main`, tagu `v*` albo ręcznie (`workflow_dispatch`, opcjonalnie też amd64):

```
ghcr.io/main-takesoft/cake-autorate-ros:latest
ghcr.io/main-takesoft/cake-autorate-ros:sha-<7 znaków>
ghcr.io/main-takesoft/cake-autorate-ros:<wersja>      # z tagu vX.Y.Z
```

Po pierwszym buildzie pakiet w ghcr.io jest prywatny — ustawić **Public** w ustawieniach pakietu (Package settings → Change visibility).

## RouterOS (wykonuje administrator routera)

Szkic — do sprawdzenia składni na 7.2x:

```
# konto i API tylko z adresu kontenera
/user group add name=autorate policy=read,write,api
/user add name=autorate group=autorate address=172.17.0.2/32 password=...
/ip service set api address=172.17.0.2/32 disabled=no
# + reguła input tcp 8728 z 172.17.0.2 (przed regułą blokującą zarządzanie)

# kontener
/container envs add list=autorate key=ROS_PASSWORD value=...
/container envs add list=autorate key=TZ value=Europe/Warsaw   # czas lokalny w logu
/container mounts add list=autorate-dane src=usb-kontenery/autorate-dane dst=/data
/container add remote-image=ghcr.io/main-takesoft/cake-autorate-ros:latest \
    interface=veth-kontenery root-dir=usb-kontenery/autorate envlist=autorate \
    mountlists=autorate-dane logging=yes start-on-boot=yes restart-policy=on-failure name=autorate
```

Sprawdzone na RB5009 (7.25): pull z `ghcr.io` bez zmiany `registry-url`, składnia `envs`/`mounts` z `list=` oraz `envlists`/`mountlists`. `restart-policy=on-failure` (od 7.25) uruchamia kontener ponownie po awarii programu; zatrzymanie ręczne (`/container stop`) go nie wznawia. Strażnik limitu po stronie routera nadal jest potrzebny (kontener może nie wstać, np. bez pendrive'a).

Kontener potrzebuje surowych gniazd ICMP (pinger) — w RouterOS działa jako root. W trybie `routeros` pingi idą zwykłym routingiem routera: program nie ustawia `ping_interface` (interfejsy z configu są interfejsami RouterOS, nie kontenera) i nie dodaje reguł `ip rule`. Pingi **nie** muszą przechodzić przez kolejkę `wan` — `target` kolejki nie obejmuje 172.17.0.0/24 i tak zostaje: sterownik wykrywa bufor u operatora (opóźnienie rośnie, gdy kolejka `wan` przepuszcza więcej, niż łącze LTE zdąży wysłać), a pingi poza kolejką nie czekają w CAKE.

Każdy zapis limitu ma w logu przyczynę dla zmienionego kierunku, np.:

```
routeros: limit 200000/30000 -> 140000/30000 kbps (dl/ul; load 0%/0%)
routeros: [dl] down: bufferbloat, 3 decreases, window 4/6 (thr 2), achieved 900 kbps; max delta 48.0 ms > thr 30.0 ms (1.1.1.1, RTT 92.0 ms); over thr: 1.1.1.1×4 9.9.9.9×1 (2 of 4 reflectors; OWD 5, RTT/2 0 pings)
```

`OWD` = pingi z jednokierunkowym opóźnieniem (ICMP timestamp), `RTT/2` = bez niego. Jeden reflektor wysoko przy zerowym obciążeniu wskazuje na szum pomiaru, a nie bufor.

## Porównanie trybów offline

```
cake-autorate-ros replay -modes latency,balanced,bandwidth /data/rec/cake-autorate-*.jsonl.gz
cake-autorate-ros replay -config inny.yaml -modes config plik.jsonl.gz   # inne kroki/interwały
# siatka wariantów: progi opóźnienia (ms, oba kierunki) × down_min_load_pct × tryby
cake-autorate-ros replay -modes balanced -thr 30,40,50 -minload 0,30,50 plik.jsonl.gz
# powrót do base od dołu (s, 0 = wył.) × przywracanie base w IDLE (0/1)
cake-autorate-ros replay -modes config -recover 0,45,90 -idlebase 0,1 plik.jsonl.gz
# wstrzymanie decay ponad base (s, 0 = wył.)
cake-autorate-ros replay -modes config -abovehold 0,45,90 plik.jsonl.gz
# -config można powtórzyć: każdy plik to osobny wariant (etykieta = nazwa pliku)
```

Dla każdego pliku: wiersz `recorded` (faktyczne zapisy) i po wierszu na wariant: liczba zapisów, zapisy/h, w dół/w górę, `rec` (kroki powrotu do `base`, zawarte w „w górę”), `idle` (kierunki ustawione na `base` w IDLE), `held` (spadki wstrzymane przez `down_min_load_pct`), `ahold` (epizody decay ponad `base` wstrzymane przez `above_base_hold_s`, choćby na chwilę; oszczędność widać w `writes`), średni limit DL/UL ważony czasem, min/max DL. **To porównanie kontrfaktyczne**: pingi i ruch w nagraniu powstały pod faktycznym limitem, więc pokazuje kierunek decyzji i liczbę zapisów każdego trybu, nie opóźnienie, jakie by dał. Uruchamiać na Linuksie (upstream nie buduje się na Windows) albo w kontenerze: `/container shell autorate`.

## Rozwój

```
go vet ./... && go test ./...      # Linux (testy upstreamu wymagają Linuksa)
```

Testy części RouterOS: `ros_step_test.go` (krok, ogranicznik, bramka, błąd zapisu, nagranie i replay), `ros_minload_test.go`, `ros_recover_test.go`, `ros_abovehold_test.go`.
