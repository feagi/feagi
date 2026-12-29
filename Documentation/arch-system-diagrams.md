# FEAGI System Diagrams

*Last Updated: December 28, 2026*

## Programs

```mermaid
flowchart LR
    APP[Your program with the FEAGI Python SDK] <-->|agent connection, port 7446| FEAGI
    CLI[feagi command and GenomeAPI] -->|web API, port 8000| FEAGI
    BV[Brain Visualizer] <-->|web API and port 7446| FEAGI
```

## Sense and move

```mermaid
sequenceDiagram
    participant D as Device
    participant P as Your program
    participant F as FEAGI
    D->>P: sensor reading
    P->>F: brain_input.send()
    F->>P: motor command
    P->>D: move, after a person allows motion
```
