# FEAGI Python SDK Deployment Guide

Complete guide to installing, configuring, and deploying FEAGI across different platforms and use cases.

---

## Table of Contents

- [Prerequisites and Virtual Environment (Required)](#prerequisites-and-virtual-environment-required)
- [Quick Start](#quick-start)
- [Installation Options](#installation-options)
- [Directory Structure](#directory-structure)
- [Configuration](#configuration)
- [Platform-Specific Notes](#platform-specific-notes)
- [Advanced Deployment](#advanced-deployment)
- [Troubleshooting](#troubleshooting)

---

## Prerequisites and Virtual Environment (Required)

Use an isolated Python virtual environment for every FEAGI deployment.

### 1) Verify Python

FEAGI SDK requires Python 3.10+.

```bash
# Linux/macOS
python3 --version

# Windows (PowerShell or CMD)
python --version
```

### 2) Create Virtual Environment

From your project directory:

```bash
# Linux/macOS
python3 -m venv .venv

# Windows (PowerShell or CMD)
python -m venv .venv
```

### 3) Activate Virtual Environment

```bash
# Linux/macOS
source .venv/bin/activate
```

```powershell
# Windows PowerShell
.\.venv\Scripts\Activate.ps1
```

```bat
:: Windows CMD
.\.venv\Scripts\activate.bat
```

### 4) Upgrade pip (inside active venv)

```bash
python -m pip install --upgrade pip
```

### 5) Deactivate When Done

```bash
deactivate
```

---

## Quick Start

The fastest way to get started with FEAGI and Brain Visualizer:

```bash
python -m pip install feagi
feagi start
feagi bv start
```

That's it! This will:
1. Install FEAGI SDK and Brain Visualizer
2. Create default configuration automatically
3. Launch Brain Visualizer connected to your FEAGI instance

**What happens behind the scenes:**
- Default configuration is created in `~/.feagi/config/feagi_configuration.toml`
- Directory structure is initialized (genomes, connectomes, logs, cache)
- Brain Visualizer launches with sensible defaults

---

## Installation Options

### Full (Recommended for Development)

```bash
python -m pip install feagi
```

Includes Brain Visualizer for real-time neural activity visualization (~196MB). **Recommended for most users.**

Use this for:
- Visual development and debugging
- Learning FEAGI
- Interactive demos
- Tutorials

### Slim/Core (Recommended for Production)

```bash
python -m pip install feagi-core
```

SDK only without Brain Visualizer (~5MB). Use this for:
- Production deployments
- Docker containers
- CI/CD pipelines
- Inference-only systems
- Edge devices
- Server deployments without GUI

> **Note:** Both packages use identical imports (`from feagi import ...`)

### Add Optional Features

With either package, add extra features:

```bash
# Video processing (OpenCV)
python -m pip install feagi-core[video]  # or feagi[video]

# Everything
python -m pip install feagi[full]
```

---

## Directory Structure

FEAGI uses a hybrid approach for organizing files:
- **System files** (config, logs, cache) in hidden directory
- **User content** (genomes, connectomes) in visible directory

### Linux

```
Hidden (System):
~/.feagi/
├── config/
│   └── feagi_configuration.toml    # FEAGI configuration
├── logs/                            # Runtime logs
└── cache/                           # Temporary data

Visible (User Content):
~/FEAGI/
├── genomes/                         # Brain templates
└── connectomes/                     # Trained brain states
```

**Example paths:**
- Config: `/home/username/.feagi/config/feagi_configuration.toml`
- Genomes: `/home/username/FEAGI/genomes/`
- Logs: `/home/username/.feagi/logs/`

### macOS

```
Hidden (System):
~/.feagi/
├── config/
│   └── feagi_configuration.toml
├── logs/
└── cache/

Visible (User Content):
~/Documents/FEAGI/
├── Genomes/                         # Capitalized on macOS
└── Connectomes/
```

**Example paths:**
- Config: `/Users/username/.feagi/config/feagi_configuration.toml`
- Genomes: `/Users/username/Documents/FEAGI/Genomes/`
- Logs: `/Users/username/.feagi/logs/`

### Windows

```
Hidden (System):
C:\Users\username\.feagi\
├── config\
│   └── feagi_configuration.toml
├── logs\
└── cache\

Visible (User Content):
C:\Users\username\Documents\FEAGI\
├── Genomes\
└── Connectomes\
```

**Example paths:**
- Config: `C:\Users\username\.feagi\config\feagi_configuration.toml`
- Genomes: `C:\Users\username\Documents\FEAGI\Genomes\`
- Logs: `C:\Users\username\.feagi\logs\`

### Directory Philosophy

**Why this structure?**
- **Hidden directories** (`.feagi`) keep system files out of the way
- **Visible directories** (`FEAGI` or `Documents/FEAGI`) make user content easily accessible
- User content (genomes/connectomes) can be:
  - Easily browsed and managed
  - Backed up to cloud storage (Dropbox, Google Drive)
  - Version controlled (Git)
  - Shared with collaborators
  - Copied to USB drives

---

## Configuration

### Initialization

Initialize FEAGI environment and create default configuration:

```bash
feagi init
```

This creates all directories and generates default `feagi_configuration.toml`.

**Output:**
```
FEAGI environment initialized successfully!

Configuration: ~/.feagi/config/feagi_configuration.toml
Genomes:       ~/Documents/FEAGI/Genomes/
Connectomes:   ~/Documents/FEAGI/Connectomes/
Logs:          ~/.feagi/logs/
Cache:         ~/.feagi/cache/

Next steps:
  1. Edit configuration if needed:
     ~/.feagi/config/feagi_configuration.toml
  2. Start Brain Visualizer:
     feagi bv start
```

### Configuration Options

The `feagi init` command supports several options:

```bash
# Generate config only (no directory creation)
feagi init --config-only

# Overwrite existing configuration
feagi init --force

# Generate config in custom location
feagi init --output ./my_config.toml
```

### Configuration File Structure

The network and startup settings of the default `feagi_configuration.toml`:

```toml
[api]
# The REST API, which Brain Visualizer and other programs use to read and change the brain.
# Open FEAGI only to a network you trust. Anyone who can reach FEAGI can change the brain or send it false sensor data,
# and so make a connected embodiment move.
bind_host = "127.0.0.1"        # Where FEAGI listens. 0.0.0.0 lets other computers connect. Override: FEAGI_API_BIND_HOST
advertised_host = "127.0.0.1"  # Where other computers reach it. Never 0.0.0.0. Override: FEAGI_API_ADVERTISED_HOST
port = 8000                    # 1024 to 65535. Override: FEAGI_API_PORT or --api-port
# FEAGI_API_HOST overrides both hosts at once.

# Which web pages may use the REST API. Programs always may, and so may pages of this computer.
#   "this-computer"                 only pages of this computer, such as Brain Visualizer in Studio
#   ["https://bv.example.com"]      also the pages at these addresses: up to 8, each without a path
#   "every-page"                    every page. Any website you open could then change the brain
web_page_access = "this-computer"

[zenoh]
# The Zenoh network. Brain Visualizer receives the brain's activity through it.
# It has no login: whoever reaches this address can watch the brain and connect an embodiment that sends it sensor data
# and receives motor data. This can also add cortical areas.
# Open FEAGI only to a network you trust. Anyone who can reach FEAGI can change the brain or send it false sensor data,
# and so make a connected embodiment move.
bind_host = "127.0.0.1"  # Where FEAGI listens. 0.0.0.0 lets other computers connect
advertised_host = "127.0.0.1"  # The address other computers use to reach FEAGI, for example 192.168.1.20. 127.0.0.1 works only on this computer. Never use 0.0.0.0
port = 7446              # 1024 to 65535. Brain Visualizer looks for this port unless it is told otherwise

[system]
data_dir = ""  # Saved brains go to cache/.genome below this folder. Empty: .feagi in your home folder. Override: FEAGI_DATA_DIR

[timeouts]
# Timeout settings in seconds
service_startup = 3.0
```

### Common Configuration Modifications

#### 1. Network Configuration (Docker/Container)

For Docker deployments, listen on all interfaces and give the address other
computers use:

```toml
[api]
bind_host = "0.0.0.0"
advertised_host = "192.168.1.20"  # This computer's address
port = 8000

[zenoh]
bind_host = "0.0.0.0"
advertised_host = "192.168.1.20"
port = 7446
```

Open FEAGI only to a network you trust.

#### 2. Development Configuration (Local Only)

The default stays on this computer:

```toml
[api]
bind_host = "127.0.0.1"
advertised_host = "127.0.0.1"
port = 8000
```

---

## Platform-Specific Notes

### Linux

#### Permissions

No special permissions required. All directories are in user space.

#### Hidden Files

The `.feagi` directory is hidden by default. To view:

```bash
ls -la ~/
```

Or enable "Show Hidden Files" in your file manager.

#### Distribution-Specific Notes

**Ubuntu/Debian:**
```bash
# Install Python and pip first
sudo apt update
sudo apt install python3 python3-venv

# Create and activate virtual environment
python3 -m venv .venv
source .venv/bin/activate

# Then install FEAGI
python -m pip install --upgrade pip
python -m pip install feagi
```

**Fedora/RHEL:**
```bash
sudo dnf install python3
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install feagi
```

### macOS

#### Permissions

No admin privileges required. Uses standard user directories.

#### Hidden Files

The `.feagi` directory is hidden. To view in Finder:
- Press `Cmd + Shift + .` to toggle hidden files

Or use Terminal:
```bash
ls -la ~/
```

#### macOS-Specific Configuration

Brain Visualizer on macOS may require accessibility permissions for certain features. Grant when prompted.

### Windows

#### Permissions

No administrator privileges required.

#### Hidden vs Visible

Note that `.feagi` directory (with leading dot) is **visible** in Windows Explorer by default, unlike Linux/macOS. This is normal Windows behavior - it's treated as a regular directory name.

To truly hide it (optional):
```powershell
attrib +h C:\Users\YourUsername\.feagi
```

#### Windows-Specific Configuration

If using Windows Subsystem for Linux (WSL), install FEAGI inside WSL for better compatibility:

```bash
# Inside WSL
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install feagi
```

#### Windows Native Installation

Use a virtual environment and install from an activated shell.

```powershell
# PowerShell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install feagi
```

```bat
:: CMD
python -m venv .venv
.\.venv\Scripts\activate.bat
python -m pip install --upgrade pip
python -m pip install feagi
```

---

## Advanced Deployment

### Network Binding (0.0.0.0 vs 127.0.0.1)

By default, FEAGI listens on `127.0.0.1`, so only this computer reaches it.
For containers or other computers, set `bind_host` and `advertised_host` under
both `[api]` and `[zenoh]`, as shown under
[Common Configuration Modifications](#common-configuration-modifications).

When using `0.0.0.0`, ensure your firewall rules allow only the intended
ports and networks.

### Custom Configuration Location

Use a custom configuration file:

```bash
# Generate custom config
feagi init --output ./my_project/config.toml

# Start FEAGI with custom config
feagi start --config ./my_project/config.toml

# Then start Brain Visualizer with the same config
feagi bv start --config ./my_project/config.toml
```

### Python API Usage

For programmatic control:

```python
from feagi.config import init_feagi_environment
from feagi.engine import FeagiEngine

# Initialize environment
env = init_feagi_environment()

# Start FEAGI with default config
engine = FeagiEngine()
engine.load_config()  # Uses default config
engine.load_genome("my_brain.genome")
engine.start()
```

### Working with Genomes

#### Storing Genomes

Save genomes in the standard directory:

**Linux:**
```bash
cp my_brain.genome ~/FEAGI/genomes/
```

**macOS:**
```bash
cp my_brain.genome ~/Documents/FEAGI/Genomes/
```

**Windows (PowerShell):**
```powershell
Copy-Item .\my_brain.genome "$HOME\Documents\FEAGI\Genomes\"
```

#### Loading Genomes

Load genomes by filename (auto-resolved from genomes directory):

```python
from feagi.engine import FeagiEngine

engine = FeagiEngine()
engine.load_genome("my_brain.genome")  # Looks in ~/Documents/FEAGI/Genomes/
engine.start()
```

Or use absolute path:

```python
engine.load_genome("/path/to/brain.genome")
```

Download the active runtime genome:

```bash
feagi download genome --output current.genome --timeout <SECONDS>
```

### Multi-User / Server Deployment

For server environments with multiple users:

Each user gets their own isolated environment:
- Config: `~user/.feagi/config/`
- Genomes: `~user/FEAGI/genomes/` (Linux) or `~user/Documents/FEAGI/Genomes/` (macOS/Windows)

No conflicts between users.

### Production Deployment Checklist

- [ ] Initialize FEAGI environment: `feagi init`
- [ ] Review and customize configuration
- [ ] Test with sample genome
- [ ] Configure firewall rules for ports 8000 and 7446
- [ ] Set up log rotation for `~/.feagi/logs/`
- [ ] Configure backup for `~/Documents/FEAGI/` (user content)
- [ ] Document custom configuration for team
- [ ] Set up monitoring (optional)

---

## Troubleshooting

### Config File Not Found

**Problem:** `Config file not found: feagi_configuration.toml`

**Solution:**
```bash
# Initialize environment to create default config
feagi init
```

### Permission Denied

**Problem:** `Permission denied` when creating directories

**Solution:**
- All FEAGI directories are in user space and require no special permissions
- Ensure you're running as regular user (not root)
- Check home directory permissions: `ls -ld ~/`

### Brain Visualizer Won't Start

**Problem:** Brain Visualizer fails to launch

**Solutions:**

1. **Check installation:**
```bash
# Linux/macOS
python -m pip list | grep feagi
```

```powershell
# Windows PowerShell
python -m pip list | Select-String feagi
```

```bat
:: Windows CMD
python -m pip list
# Verify feagi package is listed
```

2. **Reinstall Brain Visualizer:**
```bash
python -m pip install --force-reinstall feagi
```

3. **Check configuration:**
```bash
# Linux/macOS
cat ~/.feagi/config/feagi_configuration.toml
# Check the [api] and [zenoh] addresses and ports
```

```powershell
# Windows PowerShell
Get-Content "$HOME\.feagi\config\feagi_configuration.toml"
# Check the [api] and [zenoh] addresses and ports
```

4. **Run with explicit config:**
```bash
# Start FEAGI first
feagi start --config ~/.feagi/config/feagi_configuration.toml

# Then start Brain Visualizer
feagi bv start --config ~/.feagi/config/feagi_configuration.toml
```

### Genome Not Found

**Problem:** `Genome file not found: my_brain.genome`

**Solutions:**

1. **Check file location:**
```bash
# Linux
ls ~/FEAGI/genomes/

# macOS
ls ~/Documents/FEAGI/Genomes/
```

```powershell
# Windows PowerShell
Get-ChildItem "$HOME\Documents\FEAGI\Genomes\"
```

2. **Use absolute path:**
```python
engine.load_genome("/full/path/to/brain.genome")
```

3. **Copy to standard directory:**
```bash
# Linux
cp brain.genome ~/FEAGI/genomes/

# macOS
cp brain.genome ~/Documents/FEAGI/Genomes/
```

```powershell
# Windows PowerShell
Copy-Item .\brain.genome "$HOME\Documents\FEAGI\Genomes\"
```

### Port Already in Use

**Problem:** `Address already in use: 8000`

**Solutions:**

1. **Check what's using the port:**
```bash
# Linux/macOS
lsof -i :8000

# Windows (PowerShell)
netstat -ano | findstr :8000
```

2. **Change port in config:**
```toml
[api]
port = 8001  # Use different port
```

3. **Stop conflicting service:**
```bash
# Find and kill the process
kill <PID>
```

### Viewing Hidden Directories

**Problem:** Can't find `.feagi` directory

**Solutions:**

**Linux:**
```bash
ls -la ~/
```

**macOS Finder:**
- Press `Cmd + Shift + .` to toggle hidden files

**Windows:**
- `.feagi` is visible by default in Explorer
- Navigate to `C:\Users\YourUsername\.feagi\`

---

## Getting Help

- **Documentation**: [https://github.com/feagi/feagi/tree/staging/Documentation](https://github.com/feagi/feagi/tree/staging/Documentation)
- **Discord**: [Join our community](https://discord.BrainsForRobots.com)
- **Issues**: [GitHub Issues](https://github.com/feagi/feagi/issues)
- **Homepage**: [feagi.org](https://feagi.org)

---

**Copyright 2016-2025 Neuraville Inc. All Rights Reserved.**
