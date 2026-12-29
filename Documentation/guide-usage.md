# FEAGI Usage Guide

*Last Updated: December 28, 2026*

How to run FEAGI and talk to it with the FEAGI Python SDK 3.0.0.

## Install

```bash
pip install feagi        # FEAGI, Brain Visualizer and the SDK
pip install feagi-core   # without Brain Visualizer
```

## Run FEAGI

```bash
feagi init                              # make the config file and folders
feagi start                             # start with FEAGI's barebones genome
feagi start --genome ./my_brain.genome    # start with your genome
feagi status
feagi restart --genome ./my_brain.genome
feagi stop
```

`feagi start` and `feagi restart` take `--config PATH`. Without `--genome`, FEAGI starts its barebones genome.
`feagi start --wait --timeout 30` returns when FEAGI is ready. `feagi config show` prints the config in use.

Save the running brain's genome:

```bash
feagi download genome --output current.genome --timeout 30
```

Start from it with `feagi start --genome ./current.genome`. A name without `./` is looked up in FEAGI's genomes folder.

FEAGI can't load or save a connectome yet. You can save and load the genome, but it doesn't keep what the brain has learned.

## Brain Visualizer

```bash
feagi bv start
feagi bv status
feagi bv stop
```

## Ports

| What | Default port |
|------|--------------|
| Web API | 8000 |
| Agents and Brain Visualizer | 7446 |

Both listen on this computer only unless the config says otherwise.

## Config file

`feagi init` writes `~/.feagi/config/feagi_configuration.toml`. The settings and what they mean are in
[`examples/feagi_configuration.toml`](../examples/feagi_configuration.toml).

## Start FEAGI from Python

```python
from feagi.engine import FeagiEngine

engine = FeagiEngine()
engine.load_config()
engine.load_genome("my_brain.genome")
engine.start()
# ...
engine.stop()
```

## Read the running brain from Python

```python
from feagi.genome import GenomeAPI

api = GenomeAPI("http://127.0.0.1:8000")
print(api.list_cortical_area_names())

with open("current.genome", "wb") as file:
    file.write(api.download_artifact())
```

## Connect a device

See the programs in [`examples/`](../examples/README.md).

Motors move only after your program asks a person and calls `brain_output.allow_motion()`, at the start and again after each new connection to FEAGI. A short gap keeps the permission, unless you turn on `brain_output.stop_without_brain()`. First tell the SDK where each servo is: with a wrong position the servo jumps.
