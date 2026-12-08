# Восстановление устойчивости тягача с полуприцепом

Модель автопоезда и MPPI-контроллер на C++17. В каждом опыте автопоезд разгоняется из покоя и проходит общий манёвр. Из полученного состояния сравниваются четыре варианта управления: удержание текущего угла колёс, эвристический стабилизатор, MPPI с рулением и MPPI с рулением и продольным управлением.

## Эксперименты

| Сценарий | Как начинается восстановление | Результат |
|---|---|---|
| Поворот под тягой | С 30 с колёса поворачиваются до 0.07 рад. С 33 до 35 с тягач получает тягу в повороте. В 35 с управление переходит контроллеру. | [График восстановления](truck_model_cpp/experements/diagnostic_powered_turn/mppi_powered_turn_recovery_zoom.png) |
| Манёвр перестроения | Разгон, затем рулевая перекладка вправо и влево. В режиме `--peak` контроллер включается на пике второго поворота в 31.92 с. | [График восстановления](truck_model_cpp/experements/diagnostic_peak_recovery/with_straightening/mppi_impulse_recovery_zoom.png) |

В обоих сохранённых прогонах 8 из 1000 проб MPPI генерируются вокруг плана выпрямления колёс (`--sample-straightening`). При передаче управления продольная команда может изменяться со скоростью до 2 м/с³. Варианты без управления газом плавно снижают её до нуля.

## Как запустить

Из корня репозитория один раз собрать симулятор и установить библиотеки для графиков (Python 3.10+):

```bash
cd truck_model_cpp
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
python3 -m venv .venv
.venv/bin/python -m pip install pandas 'matplotlib>=3.7'
```

**Поворот под тягой** — из каталога `truck_model_cpp`:

```bash
out=experements/diagnostic_powered_turn
./build/validate_mppi_diagnostic "$out" --powered-turn --sample-straightening
.venv/bin/python plot_mppi_diagnostic.py "$out/mppi_powered_turn_trajectories.csv" --out "$out"
```

**Перестроение** — из того же каталога:

```bash
out=experements/diagnostic_peak_recovery/with_straightening
./build/validate_mppi_diagnostic "$out" --peak --sample-straightening
.venv/bin/python plot_mppi_diagnostic.py "$out/mppi_impulse_trajectories.csv" --out "$out"
```

Без `--peak` симулятор передаёт управление после выпрямления колёс в 32.56 с. Для этого варианта выберите другую папку вывода: имя CSV у обеих перекладок одинаковое. Для быстрого прогона добавьте `--quick` (128 проб).

## Как читать графики

В выбранной папке сохраняются CSV и четыре PNG. Начните с `*_recovery_zoom.png` — он показывает реакцию контроллеров рядом с моментом передачи управления. В `*_overview.png` виден весь манёвр с разгоном. В `*_tire_diagnostics.png` сплошные линии показывают фактические силы шин, пунктир — запрос до ограничения сцеплением. В `mppi_sampling_diagnostics.png` приведены веса, эффективное число проб и статистика стоимости MPPI.

[Описание и ограничения модели](truck_model_cpp/README.md) · [Математическая модель](dmpc_model_report.ipynb) · [Алгоритм MPPI](dmpc_pipline.ipynb)
