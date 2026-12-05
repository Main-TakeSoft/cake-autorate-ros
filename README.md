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
| `above_base_min_high_s` | Pierwszy krok **ponad** `base` (z `base` albo spod niego, DL i UL) dopiero po `above_base_min_high_s` nieprzerwanego wysokiego obciążenia (próbki przepustowości ≥ `high_load_thr`, ten sam pomiar co decyzja „up: high load”, czas zdarzeń). Przerwą jest dopiero niskie obciążenie dłuższe niż `above_base_min_high_gap_s` (domyślnie 2 s, od ostatniej wysokiej próbki; 0 = każda niska próbka) — na LTE próbki co 500 ms skaczą wokół progu i w v0.1.0 pojedyncza niska próbka zerowała licznik, przez co ciąg prawie nigdy nie dochodził nawet do 5 s. Krótki zryw nie podnosi już limitu ponad `base` (a z `above_base_hold_s` zostawał tam długo). Kolejne kroki ponad `base` bez zmian (`up_interval_s`); kroki poniżej `base` nie czekają. Domyślnie 15; 0 = wyłączone. W logu raz na epizod: `[dl] up held: high load 3s of above_base_min_high_s 15s`. |
| `ul_above_base_min_high_s`, `ul_up_interval_s` | Osobne `above_base_min_high_s` i `up_interval_s` dla UL (domyślnie = wartości ogólne). Krok UL to tylko 5M, a faza UL speedtestu trwa ~10 s: przy 5 s / 45 s UL praktycznie nie wychodził ponad `base` 30M (wynik 32 Mbit/s). Przy 2 s / 10 s pierwszy krok idzie po 2 s wysokiego obciążenia UL, następny po 10 s. `above_base_hold_s` i `base_recover_interval_s` bez zmian (wspólne). Replay: `-ulminhigh 2,5 -ulup 5,10,45` — zapisy/h i średni UL w tabeli. |
| `base_recover_full_after_s` | Powrót do `base` od dołu: po `base_recover_full_after_s` nieprzerwanie niskiego obciążenia (< `high_load_thr`) i bez bufferbloat w tym czasie (jak dla kroków: bufferbloat wstrzymany przez `down_min_load_pct` się nie liczy; okno opóźnień bez bufferbloat teraz) — jeden zapis wprost do `base` zamiast pozostałych kroków. Wysokie obciążenie w trakcie zeruje licznik; do tego czasu działa dotychczasowy powrót krokami. Domyślnie 90; 0 = wyłączone. W logu: `[dl] up: recover to base (full, 90s low load); base 200000 kbps, load 3%`. |
| Wymiana reflektorów | Upstream wymienia reflektor, który przekroczy `reflector_misbehaving_detection_thr` strat w oknie, chyba że **ponad** połowa aktywnych traci jednocześnie. 02.12 17:39:52–17:41:57 dało to 42 wymiany co ~3 s (każda restartuje wszystkie pingery): wszystkie reflektory miały 3–6/60 strat, ale nie naraz, a świeży zapasowy z czystym oknem zaniżał licznik „złych”. W trybie ROS: (a) gdy **co najmniej połowa** aktywnych (min. 2) przekracza próg w tym samym oknie — utrata na łączu, nic nie jest wymieniane (wyjątek jak w upstreamie: reflektor bez ≥ połowy odpowiedzi, gdy inny jest zdrowy); (b) po wymianie liczniki strat wszystkich aktywnych od zera i następna wymiana najwcześniej po `reflector_replace_min_interval_s` (domyślnie 30; 0 = wył.); (c) najwyżej `reflector_replace_max_per_min` wymian w 60 s (domyślnie 2; 0 = bez limitu). Z limitem — jedna wymiana na sprawdzenie (reflektor z największą liczbą strat). W logu: `N of 6 reflectors miss replies in the same window: loss on the link, no replacement …`, `replacement of reflector X (missed 4/60) postponed: reflector_replace_min_interval_s`. |
| `idle_restore_base` | W IDLE (brak pingów, stan sprzed snu nieaktualny) — jeśli limit ≠ `base`, ustawienie `base` obu kierunków jednym zapisem (także z góry). Przy zamkniętej bramce zapis czeka na jej otwarcie. Domyślnie `true`; ma pierwszeństwo przed `min_shaper_rates_enforcement`. W logu: `[dl] idle: restore base 200000 kbps (state IDLE)`. |
| `down_grace_s` | Przez pierwsze N s epizodu wysokiego obciążenia (po niskim; epizod jak dla `above_base_min_high_s`, z przerwą `above_base_min_high_gap_s`) bufferbloat nie obniża limitu — rozbieg TCP (slow start) podbija opóźnienie, zanim kolejka zacznie ograniczać. 03.12 22:02 (speedtest): achieved 294M przy limicie 200M, okno 6/6, RTT 250 ms → 200→160→120M w 2 s i wynik 137 Mbit/s zamiast 191. Wstrzymane spadki: w statystykach `held … grace N`, w logu raz na epizod `[dl] decrease held: bufferbloat 1.2s after the start of high load < down_grace_s 4s; …`. Bufferbloat bez wysokiego obciążenia (brak epizodu) tnie jak dotąd, a po upływie N s trwały bufferbloat tnie przy kolejnym wykryciu (razem z `down_max_steps`). Replay: `-downgrace 0,2,4,6` (zapisy, `bb cuts`, `held by down_grace_s`, średni DL). Domyślnie 0 = wyłączone. Nie wdrożyłem wariantu „nie ciąć, gdy achieved > limit”: liczniki interfejsu mierzą ruch przed kolejką (także ten, który kolejka zaraz odrzuci), więc achieved > limit pojawia się też przy faktycznie przepełnionym łączu. |
| `down_grace_min_load_pct` | Próg obciążenia (% bieżącego limitu), od którego zaczyna się epizod `down_grace_s` — z przerwą `above_base_min_high_gap_s` jak epizod wysokiego obciążenia. 04.12 00:13 rozbieg speedtestu dał bufferbloat przy load 50% (`no high load`, poniżej `high_load_thr`), więc grace nie działał: 200→160M i wynik 155 Mbit/s. Domyślnie = `down_min_load_pct` (np. 30); 0 = `high_load_thr` (zachowanie do v0.1.9). Linia wstrzymania: `decrease held: bufferbloat 1.2s after the start of load >= 30% < down_grace_s 4s`; linia `down: bufferbloat` dopisuje `load >= 30% for 1.2s (down_grace_s)` albo `no load >= 30% (down_grace_s)`. Replay: `-downgrace 4 -graceload 0,30,40` (zapisy, `bb cuts`, `held by down_grace_s`, średni DL). |
| `down_max_steps` | Jedno cięcie na bufferbloat obniża limit najwyżej o N kroków od bieżącego limitu (nie niżej niż `min`); kolejne cięcie dopiero po ponownym wykryciu (nowy spadek stawki rdzenia po refrakcji), z `min_write_interval_s`. Powód: stawka rdzenia po bufferbloat to achieved × 0,75–0,99, a przy rozpędzaniu (speedtest 03.12 21:28 i 21:31: achieved 92–105M, load 46–53%) dawało to jeden zapis 200M → 80M i limit 80–100M do końca testu. Rdzeń wraca do zapisanego limitu. W logu: `[dl] down: bufferbloat, …, down_max_steps 2 (rate 75000 kbps)`; w statystykach `down bb N (down_max_steps K)`; w `replay` (`-downmax 0,1,2,3`) linia `bb cuts dl: N, steps mean x max y, limited by down_max_steps K` i średni DL w tabeli. Liczone w krokach kierunku: DL `dl_step_kbps` (20M), UL `ul_step_kbps` (5M); `down_max_steps_ul` osobno dla UL (domyślnie = `down_max_steps`; replay `-downmaxul`). Domyślnie 0 = bez limitu (jak dotąd); przykładowy config: 2. **Razem z `min_rate_kbps`:** bez `down_max_steps` jedno cięcie mogło zejść od razu do `min`, więc `min` trzeba było trzymać wysoko (03.12: min DL 80M → speedtest 88 Mbit/s po cięciu 200→80, potem min 140M). Z `down_max_steps > 0` limit schodzi po N kroków na wykrycie, więc `min` może być niżej (np. DL 100–120M) — dolna granica na długi, rzeczywisty spadek pojemności, a nie zabezpieczenie przed jednym przesadnym cięciem. |
| `stats_interval_min` | Co tyle minut jedna linia INFO — także heartbeat dla strażnika: `[lte] routeros: stats 15m: limit 200000/30000 kbps (dl/ul), RUNNING, gate open; writes 3; down bb 1, decay 1; up high 1, recover 0, full 0; idle 0; held bb 4, samples 1, grace 0, decay 1, up 1, up window 0; blocked 1 (below_base 1); reflectors replaced 0, postponed 0, link loss 0; pings 10800, missed 12 (0.1%); idle 6, running 6; load spikes dl 0, ul 0; event lag 0`. Liczniki dotyczą okresu (zapisy rozbite na zmiany kierunków: `down bb`/`decay`, `up high`/`recover` (krok)/`full`; `held bb` = `down_min_load_pct`, `samples` = z nich wstrzymane przez `down_min_load_samples` (szczyt ≥ progu), `held decay` = epizody `above_base_hold_s`, `held up` = epizody `above_base_min_high_s`; `blocked` — patrz niżej; `missed` = pingi bez odpowiedzi w RUNNING; `idle`/`running` = przejścia RUNNING↔IDLE). Gdy włączone, przejścia RUNNING↔IDLE i kolejne `starting N pingers` idą do logu debug (pierwszy start pingerów zostaje w INFO). Ostatnia linia przy zatrzymaniu. Domyślnie 15; 0 = wyłączone (logi jak wcześniej). |
| Epizody zablokowane (`blocked`) | Epizod wysokiego obciążenia (jak dla `above_base_min_high_s`, z przerwą `above_base_min_high_gap_s`) trwający co najmniej `max(above_base_min_high_s, 5 s)` i zakończony **bez kroku na limit ponad `base`**. Przy każdym zdarzeniu po tym progu steper notuje, co blokuje krok: `below_base` (limit < `base` — następny krok co najwyżej do `base`), `max_rate`, `bufferbloat` (okno ≥ progu albo spadek od początku epizodu), `rate` (stawka algorytmu nie doszła do następnego kroku), `up_interval`, `min_high`, `write_interval`, `gate`, `paused`, `state`; przyczyną epizodu jest najczęstsza. W logu raz na epizod: `[dl] high load 18s (>= 15s) without a step above base 200000 kbps: below_base (limit 160000 kbps; below_base 70%, up_interval 30%)`; liczba w linii statystyk i w `replay` (`blk`). |
| Krok w górę a bufferbloat | Krok w górę nie zachodzi, gdy okno opóźnień ma teraz bufferbloat (≥ `bufferbloat_detection_thr`) — stawka algorytmu mogła zostać krok ponad limitem sprzed epizodu (w okresie refrakcji spadek nie jest powtarzany). Pojedyncze próbki ponad progiem (okno < progu) nie blokują kroku — jak w upstreamie. Linia `[dl] up: …` pokazuje okno z chwili decyzji (`window 1/6 (thr 3)`), a `max delta … over thr …` to pingi ponad progiem **od ostatniej zmiany limitu kierunku** (`since the last change (312s)`), nie z chwili decyzji. Licznik reflektorów: `N of 6 active reflectors` (pingery), wcześniej mianownik obejmował też reflektory wymienione (baseline zostaje w pamięci). |
| `counters_window_ms` | Przepustowość (achieved, load) to zmiana liczników z przesuwnego okna ostatnich `counters_window_ms` (domyślnie 1500 ms), a nie pojedyncza różnica 500 ms. RouterOS aktualizuje `rx-byte`/`tx-byte` porcjami: 03.12 22:50 średnio liczniki = `monitor-traffic` (ratio 1,00/1,02), ale pojedyncze próbki skakały ~2× (tx 73,0 vs 37,7; rx 340,6 vs 173,3), a szczyt z okna `down_min_load_pct` i próg `high_load_thr` łapały skok („load 190%”, „achieved 92M UL / 294M DL”). Okno ≤ `counters_interval_ms` = jedna różnica (jak dotąd). Działa dla obu `counters_source`. Okno powinno obejmować co najmniej dwie porcje RouterOS — przy porcjach co ~1 s okno 1,5 s daje jeszcze ±33%, 2 s wyrównuje; sprawdź `counters -window-ms 1500` i `2000` (linia `peak/mean`). Cena: load reaguje z opóźnieniem około połowy okna. Replay: `-cwindow 0,1500,2000` uśrednia próbki nagrania (tylko nagrania ≤ v0.1.4 — nowsze są już wygładzone). |
| Zegar stepera | Czas stepera nie cofa się (najpóźniejszy czas zdarzenia). Zdarzenia nie przychodzą w kolejności czasów: próbka przepustowości ma czas odczytu, a wolna odpowiedź API przychodzi po nowszych pingach. 03.12 23:02 zapis wywołany taką próbką ustawił `lastWrite` w przeszłości, a następny ping zapisał ponownie po ~150 ms mimo `min_write_interval_s` 2 (UL 40→30→…→20). Czas próbki z liczników (`interface`, `queue`, polecenie `counters`) to środek zapytania, nie moment jego wysłania. |
| `min_write_interval_s` od końca zapisu | Odstęp liczy się od zmierzonego końca zapisu, nie od czasu zdarzenia, które go wywołało. Zapis przez API blokuje pętlę, a zdarzenia w tym czasie zachowują starsze czasy: 03.12 23:18:22 krok w górę zapisany ~2 s po swoim zdarzeniu dał zapis w dół 18 ms później (`up` 200→220, `down: bufferbloat` 220→180). Zapis dłuższy niż 1 s jest w logu: `the write of max-limit=… took 2.1s`. Replay nie zna czasu zapisu (liczy od zdarzenia, jak dotąd). |
| `up_block_window` | Bez kroku w górę przy wysokim obciążeniu, gdy w oknie opóźnień jest co najmniej tyle pingów ponad progiem (bufferbloat „w drodze”). Domyślnie 2 (z 6); 0 = `bufferbloat_detection_thr` (jak do v0.1.6). Ten sam warunek liczy przyczynę `bufferbloat` epizodów `blocked`. Wstrzymane kroki: `held … up window N` w statystykach, `ubw` w replay. Powrót do `base` od dołu bez zmian (blokuje dopiero okno ≥ progu). |
| Czas startu | Jeśli od startu procesu do pierwszej linii logu minie ≥ 2 s, program loguje rozbicie: `routeros: 30.2s from the start of the process to the first log line: config 0.0s, log file 30.2s`. Przed pierwszą linią program tylko czyta config (`/data/config.yaml`) i otwiera plik logu — oba na `/data` (USB). `startup_wait_s` i połączenia z API są później i mają własne linie. |
| Load po zmianie limitu | Próbka przepustowości obejmuje czas przed swoim znacznikiem (`monitor-traffic`: 1 s, liczniki: okno). Jeśli w tym czasie limit spadł, część próbki przypada na stary, wyższy limit — load takiej próbki liczy się względem starego limitu (03.12 23:39:27: „load 187%” przy 40M tuż po zmianie). Linia zapisu podaje też achieved: `limit … (dl/ul; load 94%/12%, achieved 188000/4800 kbps)`; linia `down: bufferbloat` — czas wysokiego obciążenia (`high load for 1.2s` albo `no high load`), żeby było widać, dlaczego `down_grace_s` zadziałał albo nie. |
| Skoki obciążenia (load spikes) | Próbka przepustowości > 120% bieżącego limitu to skok (04.12 08:43:02: `monitor-traffic` 414 Mbit/s przy limicie 240M, load 188%, między próbkami przy limicie). `isolated` — skoki, po których następna próbka jest poniżej `high_load_thr`: taki skok sam otwiera epizod wysokiego obciążenia (krok ponad base po `above_base_min_high_s`, epizod `down_grace_s`). Linia stats: `load spikes dl 3 (isolated 2), max 188%, ul 0` (max — w okresie). Replay, dla każdego wariantu: `load spikes dl (> 120%): 41 (isolated 30), max 210%` (max — z całego nagrania; load liczony względem limitu wariantu). Tylko pomiar, bez wpływu na sterowanie. |
| Opóźnienie zdarzeń (event lag) | Pętla sterowania obsługuje zdarzenia po kolei; krok, który blokuje (zapis limitu, łączenie z API, wolny dysk), opóźnia wszystkie następne (03.12 23:38:30: spadek ~3 s po pingach, które go dały). Gdy ping albo próbka przepustowości trafia do pętli ponad 1 s po swoim czasie, idzie jedna linia WARN na epizod: `[lte] event lag 3.0s (ping): the loop stalled: ping 2.8s at 23:38:27.300 (api write /queue/simple/set 2.7s, connect write 2.5s); meanwhile: recording fsync 1.5s at …` — kroki pętli ≥ 100 ms z ostatnich (lag + 1 s) i wolne operacje w nich (API, łączenie, zapis logu/nagrania, fsync). Bez wolnego kroku: `no step of the loop took 100ms or more …: the events came late to the loop (CPU, the pingers or the reads)`. Koniec epizodu (5 s bez opóźnienia): INFO `event lag over: max 3.2s, 14 late events in 2.1s`. W linii stats: `event lag N (max Xs)`. |
| Zapis na dysk w tle | Log (z plikiem) pisze osobna gorutyna z kolejką 4096 linii: wolny USB nie zatrzymuje pętli. Przy przepełnieniu linie przepadają, a log podaje `N log lines lost: the disk was too slow`. Nagranie: zdarzenia trafiają do bufora w pamięci, zapis do pliku i fsync co 1 s bez blokady zdarzeń; ponad 16 MB zaległości zatrzymuje nagranie (`the disk is too slow`). |
| Sesja zapisu API | Sesja `write` łączy się od startu i jest podtrzymywana: po 10 s bez zapisu idzie `/system/identity/print`; zerwana sesja łączy się od razu w tle (`routeros write: the session was broken (EOF), connected again`), a nie przy pierwszym zapisie w pętli. Keepalive nie czeka na zapis (gdy zapis trwa, próbuje za 1 s). W dry run bez keepalive. |
| Ponowienie zapisu | Gdy zapis `max-limit` dostanie błąd połączenia (EOF, timeout — np. zerwana sesja API 03.12 21:58), program łączy się ponownie i próbuje jeszcze raz; dopiero drugi błąd daje `write … failed, the limit stays`. Błąd RouterOS (`!trap`) nie jest ponawiany. Ponowny zapis tej samej wartości jest bezpieczny. W logu: `setting max-limit=…: EOF; reconnecting, one more try`, potem `max-limit=… set after a reconnect`. |
| Obciążenie względem faktycznego limitu | Algorytm liczy obciążenie względem ustawionego limitu, a nie własnej stawki; jego stawka jest najwyżej krok powyżej limitu. Błąd zapisu = brak zmiany. |
| Bramka „aktywne łącze” | Zapis tylko, gdy aktywna trasa `0.0.0.0/0` wychodzi przez `gate_interface` (`immediate-gw` = `…%ether1`). Po przełączeniu na WAN2 — wstrzymanie (limit ustawia `wan-monitor`). Po powrocie LTE: odczekanie `resume_delay_s`, przejęcie bieżącego limitu, reset bazowych opóźnień. Profil WAN2 (sterowanie limitem na łączu zapasowym) — później. Zmiana limitu przez inny program jest wykrywana i przejmowana. |
| `down_min_load_pct` | Spadek z powodu bufferbloat tylko, gdy obciążenie kierunku z ostatnich `down_load_window_s` (domyślnie 5 s) względem limitu ≥ progu w co najmniej `down_min_load_samples` próbkach (domyślnie 2; do v0.1.11 wystarczał szczyt, czyli jedna próbka). Na LTE opóźnienie skacze też bez ruchu (to nie bufor). Szczyt z okna, a nie bieżąca próbka: przy nagłym spadku pojemności bieżące obciążenie też spada, a spadek limitu jest wtedy potrzebny. Wstrzymane spadki: w logu `held` (najwyżej linia na minutę). Spadek do `base` (decay) nie jest wstrzymywany. Domyślnie 0 (wyłączone). |
| `down_min_load_samples` | Ile próbek przepustowości (`monitor-traffic`: co ~1 s) w oknie `down_load_window_s` musi mieć obciążenie ≥ `down_min_load_pct`, żeby bufferbloat obniżył limit. 05.12 (nagranie 20261204-080500): opóźnienie komórki LTE było wysokie już przy load 0–7% (RTT 165–257 ms), a jedna 1-sekundowa próbka 35–37% odblokowywała cięcie 200→160M (10:23:08, 10:28:14) — bez epizodu `down_grace_s` (`no load >= 30%`), bo zryw skończył się przed bufferbloat. Cięcie przy trwałym obciążeniu (15:03:34: ~70 Mbit/s przez 6,8 s) przechodzi jak dotąd. Ten sam klucz dla DL i UL (warunek `down_min_load_pct` od początku dotyczy obu kierunków). Linia wstrzymania: `held 1 decrease(s): bufferbloat at peak load 37%, 1/2 samples >= 30% (down_min_load_pct, down_min_load_samples)`; w statystykach `held bb N, samples K` (K — z N te, przy których szczyt okna był ≥ progu, czyli wstrzymane dopiero przez ten klucz). Bufferbloat wstrzymany w ten sposób, jak każdy `held bb`, nie blokuje powrotu do `base`. Grace, `down_max_steps`, decay i kroki w górę bez zmian; przy `down_min_load_pct: 0` klucz nie działa. Domyślnie 2, zakres 1…`down_load_window_s` (bez klucza i z oknem 1 s: 1); 1 = szczyt okna (jak do v0.1.11). Replay: `-minloadsamples 1,2,3` (kolumna `held`, linia `held by down_min_load_samples: K of N held decreases`, `bb cuts`, średni DL). |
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
| `controller.go` | pole `ros`, `initROS` w `NewLinkController`, monitor przez API, zdarzenia ROS w pętli, `rosStop`, `SetRate`/`InvalidateShaper` bez shapera, wymiana reflektorów przez `replaceUnhealthy` (`ros_reflector.go`) |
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

Wersja programu (`-version`, linia `starting`, `-defaults`, `program_version` w nagraniach) pochodzi z gita ([scripts/ros-version.sh](scripts/ros-version.sh)), a nie z nazwy gałęzi: commit z tagiem → `v0.1.13-abc1234`, commit po tagu → `v0.1.13-2-gabc1234`, bez tagu → `dev-abc1234`. Obraz `sha-<7>` z commita wydania ma więc wersję wydania, niezależnie od tego, czy zbudował go workflow `main`, czy tagu (do v0.1.12 build z `main` dawał `main-<sha>`). Oba workflowy budują ten sam `sha-<7>` po kolei (grupa `concurrency` po sha), tag jako drugi. Build lokalny: `docker build --build-arg VERSION=$(sh scripts/ros-version.sh) .`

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
# ile próbek >= down_min_load_pct w oknie (1 = szczyt, jak do v0.1.11)
cake-autorate-ros replay -modes config -minloadsamples 1,2,3 plik.jsonl.gz
# powrót do base od dołu (s, 0 = wył.) × przywracanie base w IDLE (0/1)
cake-autorate-ros replay -modes config -recover 0,45,90 -idlebase 0,1 plik.jsonl.gz
# wstrzymanie decay ponad base (s, 0 = wył.)
cake-autorate-ros replay -modes config -abovehold 0,45,90 plik.jsonl.gz
# pierwszy krok ponad base po N s wysokiego obciążenia × pełny powrót do base po N s niskiego
cake-autorate-ros replay -modes config -minhigh 0,10,15,20 -recoverfull 0,60,90,180 plik.jsonl.gz
# tolerancja przerw w wysokim obciążeniu (s)
cake-autorate-ros replay -modes config -minhigh 10 -minhighgap 0,2,5 plik.jsonl.gz
# odstęp między wymianami reflektorów (s, 0 = wył.)
cake-autorate-ros replay -modes config -replmin 0,30 plik.jsonl.gz
# UL: pierwszy krok ponad base i odstęp kroków (s)
cake-autorate-ros replay -modes config -ulminhigh 2,5 -ulup 5,10,45 plik.jsonl.gz
# wygładzenie przepustowości (nagrania <= v0.1.4): held, up, cięcia, średni limit
cake-autorate-ros replay -modes config -cwindow 0,1500,2000 plik.jsonl.gz
# blokada kroku w górę przy złych pingach w oknie (0 = bufferbloat_detection_thr)
cake-autorate-ros replay -modes config -upblock 0,2,3 plik.jsonl.gz
# bez cięć w pierwszych N s wysokiego obciążenia (rozbieg TCP)
cake-autorate-ros replay -modes config -downgrace 0,2,4,6 plik.jsonl.gz
# limit kroków jednego cięcia na bufferbloat (0 = bez limitu): liczba i głębokość cięć, średni DL
cake-autorate-ros replay -modes config -downmax 0,1,2,3 plik.jsonl.gz
cake-autorate-ros replay -modes config -downmax 2 -downmaxul 0,1,2 plik.jsonl.gz
# -config można powtórzyć: każdy plik to osobny wariant (etykieta = nazwa pliku)
```

Dla każdego pliku: wiersz `recorded` (faktyczne zapisy) i po wierszu na wariant: liczba zapisów, zapisy/h, w dół/w górę, `rec` (kroki powrotu do `base`, zawarte w „w górę”), `idle` (kierunki ustawione na `base` w IDLE), `held` (spadki wstrzymane przez `down_min_load_pct`), `ahold` (epizody decay ponad `base` wstrzymane przez `above_base_hold_s`, choćby na chwilę; oszczędność widać w `writes`), `rfull` (zapisy wprost do `base` z `base_recover_full_after_s`, zawarte w `rec`), `mhold` (epizody wysokiego obciążenia, w których `above_base_min_high_s` wstrzymał pierwszy krok ponad `base`), `ubw` (kroki w górę wstrzymane przez `up_block_window`: jeden na każde wstrzymanie, aż do kroku albo okna poniżej progu; replay `-upblock 0,2,3`), `blk` (epizody wysokiego obciążenia ≥ `max(minhigh, 5 s)` bez kroku ponad `base`; pod wariantem linia `blocked dl: N without a step above base [below_base 4, up_interval 2]` z rozbiciem na przyczyny; w `recorded` `-`), `repl` (wymiany reflektorów: w `recorded` — zdarzenia `reflector_reset` z nagrania; w wariantach — symulacja strażnika na pingach z nagrania: aktywne = reflektory z pingiem w ostatnich 3 s, „zapasowy” = ten sam reflektor z czystym oknem, więc to przybliżenie liczby wymian, nie ich przebiegu), średni limit DL/UL ważony czasem, min/max DL. Pod każdym wariantem dwie linie `high load dl/ul`: liczba epizodów wysokiego obciążenia (względem limitu wariantu) w kubełkach długości `<5s, 5-10s, 10-15s, 15-30s, >30s` i najdłuższy — `gap` liczony z `above_base_min_high_gap_s` (tak jak licznik `above_base_min_high_s`), `strict` z przerwą na każdej niskiej próbce; do doboru `minhigh`. **To porównanie kontrfaktyczne**: pingi i ruch w nagraniu powstały pod faktycznym limitem, więc pokazuje kierunek decyzji i liczbę zapisów każdego trybu, nie opóźnienie, jakie by dał. Uruchamiać na Linuksie (upstream nie buduje się na Windows) albo w kontenerze: `/container shell autorate`.

## Sprawdzenie liczników (`counters`)

Polecenie czyta liczniki interfejsu tak jak program (`rx-byte`/`tx-byte` z `/interface/print`, dl = rx, ul = tx, `Δbajtów × 8 / Δt`) i w tej samej chwili `/interface/monitor-traffic` (oraz `fp-*`, jeśli są), a potem drukuje obie wartości w Mbit/s, średnie i stosunek liczniki/monitor-traffic. Nic nie zapisuje. Najlepiej uruchomić w trakcie speedtestu:

```
/container shell autorate
cake-autorate-ros counters -config /etc/cake-autorate/config.yaml -s 30
cake-autorate-ros counters -interface ether1 -interval-ms 500 -s 20   # jak w programie (counters_interval_ms)
```

Kolumny `w rx`/`w tx`/`w q dl`/`w q ul` to te same liczniki z oknem `counters_window_ms` (albo `-window-ms`), tak jak liczy program. Ostatnia linia `peak/mean` pokazuje skoki każdego źródła (największa próbka / średnia; bliżej 1 = mniej skoków). Kolumny `q dl`/`q ul` to bajty simple queue (`/queue simple print stats`, pole `bytes` = UL/DL jak `max-limit`), czyli ruch, który przeszedł przez kolejkę (po jej odrzuceniach). Kolumny `fp`/`monfp` pokazują ruch fast-path.

Jak czytać wynik:
- stosunek ≈ 2 → RouterOS podwaja `rx-byte`/`tx-byte` na tym interfejsie; `counters_source: queue` omija te liczniki;
- stosunek ≈ 1, a `cnt rx` > `q dl` → rx ether1 liczy DL **przed** kolejką (achieved > limit jest wtedy możliwy); `cnt tx` powinien być ≈ `q ul`, bo tx liczy się za kolejką;
- `q dl`/`q ul` ≈ speedtest → `counters_source: queue` daje load względem tego, co kolejka przepuszcza (jak upstream, który mierzy na interfejsie z CAKE).

`routeros.counters_source`: `monitor` (domyślnie od v0.1.6: strumień `/interface/monitor-traffic` interfejsu `interface` na osobnym połączeniu API, bez `once` — RouterOS wysyła szybkość co 1 s, pętla nie czeka), `interface` (`rx-byte`/`tx-byte` co `counters_interval_ms` z oknem `counters_window_ms`) albo `queue` (bajty kolejki `queue`). 03.12 22:50–23:00: pod obciążeniem `cnt rx` ≈ 1,8× `mon rx` (= speedtest), `peak/mean` cnt rx 34,8 vs mon rx 7,3, a `q dl` co kilka próbek 0,0 (statystyki kolejki zerowane przy zapisach `max-limit`). Przy `monitor` próbki są co 1 s, a `counters_interval_ms`/`counters_window_ms` nie mają znaczenia (bramka idzie według `gate_interval_s`); klucze można zostawić w configu — `-check-config -strict` ich nie odrzuca. Po zerwaniu strumienia: błąd w logu (najwyżej co minutę) i ponowne połączenie po 1 s. Linia startowa logu podaje źródło: `throughput from monitor-traffic ether1`.

## Rozwój

```
go vet ./... && go test ./...      # Linux (testy upstreamu wymagają Linuksa)
```

Testy części RouterOS: `ros_step_test.go` (krok, ogranicznik, bramka, błąd zapisu, nagranie i replay), `ros_minload_test.go`, `ros_recover_test.go`, `ros_abovehold_test.go`, `ros_minhigh_test.go`, `ros_recoverfull_test.go`, `ros_reflector_test.go` (m.in. odtworzenie lawiny wymian z 02.12).
