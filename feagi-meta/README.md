# FEAGI Python SDK

[![PyPI](https://img.shields.io/pypi/v/feagi)](https://pypi.org/project/feagi/) [![Python](https://img.shields.io/pypi/pyversions/feagi)](https://pypi.org/project/feagi/) [![Discord](https://img.shields.io/discord/1242546683791933480)](https://discord.BrainsForRobots.com) [![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)

FEAGI is a brain-inspired spiking neural engine that combines training and inference in one runtime. A brain learns while it
runs, on the connections where learning is turned on, so it doesn't need a separate training step.

Most neural networks are trained first and then used. A FEAGI brain does both at once, while it controls a body.

This SDK installs FEAGI, starts it, and connects the brain to a body from Python. FEAGI runs the brain. Your program sends it
sensor values and receives motor values. A body can be a robot, a machine, a smart home device or a simulation.

![Brain Visualizer: a brain in 3D, its circuits, and its activity in real time](https://raw.githubusercontent.com/feagi/feagi/staging/Documentation/assets/feagi_image.jpg)

A brain is made of areas of spiking neurons: simple cells that send short pulses to each other, much like nerve cells do.
You decide which areas it has and how they are connected.

- **It learns from experience.** Where learning is on, connections grow stronger or weaker while the brain works.
- **You can change it while it runs.** Add areas or connect them differently without restarting the brain.
- **It fits many bodies.** There are ready-made inputs and outputs for cameras, distance sensors, servos, wheel motors and
  more. Your program reads and drives the hardware.

People use FEAGI to:

- give a robot, machine or device a brain that adapts
- do research on spiking neural networks and learning
- try a brain in a simulation before it controls a real body

**Status: early.** The SDK can still change between versions.

## Quick Start

You need Python 3.10 or newer, on Linux, macOS or Windows. Windows isn't fully tested yet.

Install it in a virtual environment, because many systems refuse a plain `pip install`:

```bash
python3 -m venv .venv
source .venv/bin/activate      # On Windows: .venv\Scripts\activate
pip install feagi
```

Start FEAGI and open Brain Visualizer, where you see and edit the brain in 3D:

```bash
feagi start
feagi bv start
```

FEAGI starts with a small starter brain. Stop it with `feagi stop`.

For servers, or computers without a screen, use `pip install feagi-core` instead. It has no Brain Visualizer. Your code stays
the same.

## Your first program

With FEAGI running, ask the brain which areas it has:

```python
from feagi.genome import GenomeAPI

brain = GenomeAPI("http://127.0.0.1:8000")
print(sorted(brain.list_cortical_area_names()))
```

The starter brain has two built-in areas, which every brain has:

```text
['Brain_Death', 'Power']
```

## Connect a sensor

With FEAGI running, this program sends the value of a distance sensor to the brain. Add all sensors and motors before you
connect. Press Ctrl+C to stop it.

```python
import time

from feagi.pns import brain_input
from feagi.pns.inputs import Infrared

sensor = Infrared.register(min_distance=0.0, max_distance=400.0)
brain_input.configure(feagi_host="127.0.0.1", feagi_port=7446, agent_name="my_body")
brain_input.connect()

while True:
    sensor.set_distance(120.0)  # Put your sensor's value here, in cm
    brain_input.send()
    time.sleep(0.1)
```

Keep it running, open a second terminal and run your first program again. The list now has a new area, `Infrared Sensor-0-0`.
In Brain Visualizer you can see it firing.

Give each program its own `agent_name` and keep it, so that it finds its areas again.

## Connect motors

**Before you connect real motors:** give each motor its own timeout, so that it stops when your program hangs or ends. Limit
its speed and force, and keep an emergency stop that works without your program. Do the same for anything else the brain
drives, such as a pump or a heater.

Then start from the [servo example](https://github.com/feagi/feagi/blob/staging/examples/servo_motor/example_servo_motor.py):

- **Allow motion.** Motors don't move until your program asks a person and calls `brain_output.allow_motion()`, at the start
  and after each new connection to FEAGI. After that, the brain can move the body at any time, also when it comes back after a
  lost connection. To ask a person after that too, turn on `brain_output.stop_without_brain()`.
- **Say where each servo is.** Your program tells the SDK the servo's real position first. With a wrong position the servo
  jumps.
- **Read often.** Call `brain_output.receive()` and read the motor values at least 20 times a second.
- **Stop the hardware yourself.** When FEAGI is lost, your program has to bring the body to a safe state: stop a wheel, for
  example. Cutting the power can drop an arm or a load.

A new motor area stays silent until you connect a brain area to it, for example in Brain Visualizer.

More programs are in [examples](https://github.com/feagi/feagi/tree/staging/examples): a simple robot, videos and pictures,
and depth cameras.

## Save and load a brain

You save a brain as a genome file. It keeps the brain's design and your edits. **It doesn't keep what the brain has learned.
FEAGI can't save that yet, so it's lost when FEAGI stops.**

```bash
feagi download genome --output my_brain.genome --timeout 30
feagi stop
feagi start --genome ./my_brain.genome
```

Keep the `./`. A file name alone is looked up in FEAGI's genomes folder.

## Before you open FEAGI to other computers

FEAGI accepts connections from your own computer only. Nobody has to sign in, nothing is encrypted, and anyone who can
connect can change the brain and make a connected body move. Open it to others only on a network you trust. The settings are
in [DEPLOY.md](https://github.com/feagi/feagi/blob/staging/DEPLOY.md).

## Coming from version 2?

Version 3 comes with a completely rebuilt FEAGI, so you may need to change your programs. The
[release notes](https://github.com/feagi/feagi/releases) say how. The ready-made controllers and the Java SDK don't work with
version 3 yet.

## Other ways to use FEAGI

- **[Neurorobotics Studio](https://brainsforrobots.com)** is a desktop app for macOS and Windows. Design brains, connect them
  to simulations and real bodies, and watch them work, without writing code.
- **[FEAGI for Rust](https://github.com/feagi/feagi-core)** is the Rust library FEAGI is built on. This GitHub project isn't the
  Python package `feagi-core`.

## Learn more

**Learn**
- [Usage guide](https://github.com/feagi/feagi/blob/staging/Documentation/guide-usage.md): run FEAGI and talk to it from Python
- [Architecture overview](https://github.com/feagi/feagi/blob/staging/Documentation/arch-overview.md): the parts and how they fit together

**Tools**
- [Brain Visualizer](https://github.com/feagi/brain-visualizer): see and edit a running brain in 3D
- [feagi-mcp](https://github.com/feagi/feagi-mcp): lets AI assistants work with a running brain

**Community**
- [Discord](https://discord.BrainsForRobots.com)
- [Questions and problems](https://github.com/feagi/feagi/issues)
- [Website](https://feagi.org)

## The research behind FEAGI

M. Nadji-Tehrani and A. Eslami, "[A Brain-Inspired Framework for Evolutionary Artificial General
Intelligence](https://doi.org/10.1109/TNNLS.2020.2965567)," *IEEE Transactions on Neural Networks and Learning
Systems*, vol. 31, no. 12, pp. 5257-5271, 2020. If you use FEAGI in your research, please cite this paper.

## License

Copyright 2016-2026 Neuraville Inc.

Licensed under the [Apache License, Version 2.0](https://github.com/feagi/feagi/blob/staging/LICENSE).
