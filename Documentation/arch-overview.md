# FEAGI Architecture Overview

*Last Updated: December 28, 2026*

The FEAGI Python SDK is a thin layer over FEAGI. FEAGI is a separate program, included in the package, that runs
the brain. The SDK starts and stops it and talks to it.

```
Your program  --  agent connection (port 7446)  --  FEAGI  --  web API (port 8000)  --  feagi command, GenomeAPI
                                                      |
                                               Brain Visualizer
```

## Parts of the SDK

| Module | What it does |
|--------|--------------|
| `feagi.engine` | Start and stop FEAGI |
| `feagi.pns` | Send sensor data to the brain and receive motor commands |
| `feagi.agent` | `BaseAgent`, `VideoStreamAgent`, `BluetoothRobot` |
| `feagi.genome` | Genome files and the running brain |
| `feagi.connectome` | Connectome files. FEAGI can't load or save them yet |
| `feagi.config`, `feagi.paths` | Config file and folders |
| `feagi.cli` | The `feagi` command |

## Genome and connectome

- **Genome**: the blueprint of the brain. FEAGI builds the brain from it.
- **Connectome**: the built brain, with what it has learned.

## Related

- [Usage guide](guide-usage.md)
- [System diagrams](arch-system-diagrams.md)
