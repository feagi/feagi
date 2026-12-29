"""
TEMPORARY: the agent ID of a program that passes none.

FEAGI Core will make and keep it in a later release. Then delete this module,
its call in ``session.py`` and ``tests/test_agent_id.py``.

The ID is saved under the data folder (``FEAGI_DATA_DIR``, else ``.feagi`` in
the home folder), one file for each name. It is saved before it is used, and a
file that is there is never replaced.
"""

from __future__ import annotations

import base64
import errno
import os
import re
import time
import uuid
from pathlib import Path

try:
    import fcntl
except ImportError:  # Windows
    fcntl = None

NO_NAME_MESSAGE = (
    'This program has no name. Add agent_name, for example agent_name="my_arm". '
    "Use a different name for each program on this computer"
)
CANNOT_SAVE_MESSAGE = (
    "FEAGI can't save this program's ID in {folder}. Allow writing there, or set the "
    "environment variable FEAGI_DATA_DIR to another folder for this program only"
)
CANNOT_READ_MESSAGE = (
    "This program's saved ID can't be read: {file}. Allow reading it, or restore it from a "
    "backup. If you delete it, the program starts with new, empty cortical areas and no "
    "wiring, and the old ones stay until you forget that agent"
)

# The core's rule for a name and its texts, copied from
# feagi-core ``src/feagi_interop/registration/mod.rs``
_NAME_MAX_CHARACTERS = 32
_NAME_FORBIDDEN = "/*$?#"
NAME_TOO_LONG_MESSAGE = "Agent identifier must be at most 32 characters"
NAME_CHARACTER_MESSAGE = "Agent identifier must not contain '/', '*', '$', '?', or '#'"

# -- the saved format: only these say where the file is and what it holds --------

_CONTENT = re.compile(rb"([0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12})\n")


def _folder() -> Path:
    folder = os.environ.get("FEAGI_DATA_DIR")
    if folder:
        return Path(folder) / "agents"
    # An empty HOME would put the file in "/"
    if os.name != "nt" and os.environ.get("HOME") == "":
        raise RuntimeError("HOME is empty")
    home = Path.home()
    if not home.is_absolute():
        raise RuntimeError("No home folder")
    return home / ".feagi" / "agents"


def _file_name(name: str) -> str:
    encoded = base64.b32encode(name.encode("utf-8")).decode("ascii").rstrip("=").lower()
    return f"{encoded}.uuid"


def _content(agent_id: str) -> bytes:
    return f"{agent_id}\n".encode("ascii")


# -------------------------------------------------------------------------------

#: What a file system without hard links answers.
_NO_HARD_LINKS = {errno.EPERM, errno.EACCES, errno.ENOTSUP, errno.EOPNOTSUPP, errno.ENOSYS}

#: Not an ID
_ALL_ZEROS = "00000000-0000-0000-0000-000000000000"

#: How long a file may take to be filled by a program that is creating it.
_FILL_WAIT_S = 1.0


def saved_agent_id(name: str) -> str:
    """The ID saved for ``name``, made and saved first if there is none."""
    if not name:
        raise RuntimeError(NO_NAME_MESSAGE)
    if len(name) > _NAME_MAX_CHARACTERS:
        raise RuntimeError(NAME_TOO_LONG_MESSAGE)
    if any(character in _NAME_FORBIDDEN for character in name):
        raise RuntimeError(NAME_CHARACTER_MESSAGE)
    try:
        folder = _folder()
    except RuntimeError as exc:
        raise RuntimeError(CANNOT_SAVE_MESSAGE.format(folder="your home folder")) from exc
    try:
        path = folder / _file_name(name)
    except ValueError as exc:  # A name that is not text
        raise RuntimeError(CANNOT_SAVE_MESSAGE.format(folder=folder)) from exc
    found = _read(path)
    if found is not None:
        return found
    agent_id = _new_uuid7()
    try:
        saved = _save(path, _content(agent_id))
    except OSError as exc:
        raise RuntimeError(CANNOT_SAVE_MESSAGE.format(folder=path.parent)) from exc
    if saved:
        return agent_id
    found = _read(path)  # Another program saved one first
    if found is None:
        raise RuntimeError(CANNOT_READ_MESSAGE.format(file=path))
    return found


def _read(path: Path) -> str | None:
    """None when there is no file. A file without a valid ID is refused and kept."""
    deadline = time.monotonic() + _FILL_WAIT_S
    while True:
        try:
            with open(path, "rb") as file:
                content = file.read(64)
        except (FileNotFoundError, NotADirectoryError):
            return None
        except OSError as exc:
            raise RuntimeError(CANNOT_READ_MESSAGE.format(file=path)) from exc
        match = _CONTENT.fullmatch(content)
        found = match.group(1).decode("ascii") if match else None
        if found and found != _ALL_ZEROS:
            return found
        # Without hard links, another program may still be writing it
        if found or time.monotonic() >= deadline:
            raise RuntimeError(CANNOT_READ_MESSAGE.format(file=path))
        time.sleep(0.05)


def _save(path: Path, content: bytes) -> bool:
    """Put the file in place only if none is there. False when one is."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.parent / f".{os.urandom(16).hex()}.tmp"
    try:
        _create(temporary, content)
        try:
            if os.name == "nt":
                os.rename(temporary, path)  # Does not replace on Windows
            else:
                os.link(temporary, path)
        except FileExistsError:
            return False
        except OSError as exc:
            if os.name == "nt" or exc.errno not in _NO_HARD_LINKS:
                raise
            try:
                _create(path, content)
            except FileExistsError:
                return False
        _sync_folder(path.parent)
        return True
    finally:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass


def _create(path: Path, content: bytes) -> None:
    """A new file, on disk. ``FileExistsError`` when there is one."""
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, "O_BINARY", 0)
    handle = os.open(path, flags, 0o666)
    written = False
    try:
        with os.fdopen(handle, "wb") as file:
            file.write(content)
            file.flush()
            written = True
            _sync(file.fileno())
    except BaseException:
        if not written:  # Our own half-written file; a whole one may be in use
            os.unlink(path)
        raise


def _sync(handle: int) -> None:
    full = getattr(fcntl, "F_FULLFSYNC", None)  # macOS: fsync stops at the drive's cache
    if full is not None:
        try:
            fcntl.fcntl(handle, full)
            return
        except OSError:  # Not on every file system
            pass
    os.fsync(handle)


def _sync_folder(folder: Path) -> None:
    """So that the new name outlasts a power cut."""
    if os.name == "nt":
        return
    handle = os.open(folder, os.O_RDONLY)
    try:
        _sync(handle)
    except OSError as exc:
        if exc.errno not in (errno.EINVAL, errno.ENOTSUP, errno.EBADF):
            raise
    finally:
        os.close(handle)


def _new_uuid7() -> str:
    """Milliseconds since 1970 in the first 48 bits, the rest random (RFC 9562)."""
    value = (time.time_ns() // 1_000_000) << 80 | int.from_bytes(os.urandom(10), "big")
    value &= ~(0xF << 76 | 0x3 << 62)
    value |= 0x7 << 76 | 0x2 << 62
    return str(uuid.UUID(int=value))
