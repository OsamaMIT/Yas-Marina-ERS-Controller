# Telemetry data

Generate the required CSV from the project root:

```bash
python -m pip install -r requirements.txt
python tools/export_fastf1_yas_marina.py
```

The default output is `data/yas_marina_2025_Q_fastest.csv`. It contains the
session-fastest 2025 Abu Dhabi qualifying lap. To choose a driver instead:

```bash
python tools/export_fastf1_yas_marina.py --driver VER
```

The exporter writes only the channels used by the project plus provenance
columns. FastF1's download cache is kept in `data/fastf1_cache/` and is ignored
by Git.
