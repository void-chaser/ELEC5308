"""Single-owner guard for the shared Webots workstation.

One managed scenario may own the workstation at a time. Ownership covers the
whole critical section: controller runtime.ini rewrite, Webots launch, the
lifetime of its process tree, cleanup and restoration. A competing launch fails
fast with WORKSTATION_BUSY instead of waiting, so nested use cannot deadlock.

The lock file is created atomically (O_CREAT | O_EXCL) and kept open by its
owner; on Windows an open handle also prevents another process from renaming
or deleting a live lock. A lock is recovered only after verifying that the
recorded owner process (PID plus OS process start time) no longer exists; lock
age is never a criterion. Unreadable owner records are reported as busy and are
never removed automatically. Webots sessions not started by the owner (for
example a manually opened GUI) are detected and preserved: they block a managed
launch and are never terminated.
"""
from __future__ import annotations

import csv
import io
import json
import os
import socket
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import UTC, datetime
from pathlib import Path

LOCK_ENV = "GROUP2_WEBOTS_WORKSTATION_LOCK"
REPO = Path(__file__).resolve().parents[3]
# A fixed repository path, not the (possibly per-sandbox) temp directory: the
# guarded resources are this checkout's controller runtime.ini files. Other
# checkouts on the same machine are covered by the foreign-Webots probe.
DEFAULT_LOCK_PATH = REPO / ".webots_workstation.lock"
WEBOTS_IMAGE_NAMES = ("webots.exe", "webots-bin.exe")
BUSY_STATUS = "WORKSTATION_BUSY"
BUSY_EXIT_CODE = 75


def default_lock_path() -> Path:
    override = os.environ.get(LOCK_ENV)
    return Path(override) if override else DEFAULT_LOCK_PATH


def process_start_token(pid: int) -> str | None:
    """Return an OS start-time token for a live process, or None if not running.

    "unverifiable" means the process exists but its start time is unreadable;
    callers must treat that owner as alive.
    """
    if not isinstance(pid, int) or isinstance(pid, bool) or pid <= 0:
        return None
    if sys.platform == "win32":
        import ctypes
        from ctypes import wintypes

        kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        kernel32.OpenProcess.restype = wintypes.HANDLE
        handle = kernel32.OpenProcess(0x1000, False, pid)  # QUERY_LIMITED_INFORMATION
        if not handle:
            # 5 = access denied: the PID exists but belongs to someone else.
            return "unverifiable" if ctypes.get_last_error() == 5 else None
        try:
            exit_code = wintypes.DWORD()
            if not kernel32.GetExitCodeProcess(handle, ctypes.byref(exit_code)):
                return "unverifiable"
            if exit_code.value != 259:  # STILL_ACTIVE
                return None
            times = [wintypes.FILETIME() for _ in range(4)]
            if not kernel32.GetProcessTimes(handle, *(ctypes.byref(t) for t in times)):
                return "unverifiable"
            created = times[0]
            return str((created.dwHighDateTime << 32) | created.dwLowDateTime)
        finally:
            kernel32.CloseHandle(handle)
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return None
    except PermissionError:
        return "unverifiable"
    try:
        stat = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
        return stat.rsplit(")", 1)[1].split()[19]
    except (OSError, IndexError):
        return "unverifiable"


def _list_posix_webots_processes() -> list[dict]:
    """Probe Webots on a non-Windows host with ``ps``.

    ``psutil`` is optional, so a missing dependency must not be read as "no
    Webots is running": the probe itself has to answer. When ``ps`` is absent
    or fails, the failure is returned as a ``probe_error`` entry so the caller
    refuses to start a second session (fail closed).
    """
    try:
        completed = subprocess.run(
            ["ps", "-A", "-o", "pid=,comm="],
            capture_output=True, text=True, timeout=15, check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        return [{"probe_error": f"ps: {type(error).__name__}: {error}"}]
    if completed.returncode != 0:
        detail = (completed.stderr or completed.stdout).strip() or "ps_failed"
        return [{"probe_error": f"ps: {detail}"}]
    found = []
    for line in completed.stdout.splitlines():
        fields = line.split(None, 1)
        if len(fields) != 2:
            continue
        pid_text, command = fields
        image = command.strip().rsplit("/", 1)[-1].lower()
        if image not in ("webots", "webots-bin"):
            continue
        try:
            pid = int(pid_text)
        except ValueError:
            continue
        found.append({"image": image, "pid": pid})
    return found


def list_webots_processes() -> list[dict]:
    """List running Webots executables; probe failures are returned, not hidden.

    A failed probe is reported as an entry with ``probe_error`` so the caller
    fails closed instead of reading "access denied" as "no Webots running".
    """
    try:
        import psutil  # type: ignore[import-not-found]
    except ImportError:
        psutil = None
    if psutil is not None:
        found = []
        try:
            for proc in psutil.process_iter(["pid", "name", "create_time"]):
                name = (proc.info.get("name") or "").lower()
                if name in WEBOTS_IMAGE_NAMES or name in ("webots", "webots-bin"):
                    found.append({"image": proc.info.get("name"), "pid": proc.info.get("pid"),
                                  "create_time": proc.info.get("create_time")})
        except Exception as error:  # noqa: BLE001 - fail closed on probe errors
            return [{"probe_error": f"psutil: {type(error).__name__}: {error}"}]
        return found
    if sys.platform != "win32":
        return _list_posix_webots_processes()
    found = []
    for image in WEBOTS_IMAGE_NAMES:
        try:
            completed = subprocess.run(
                ["tasklist", "/FI", f"IMAGENAME eq {image}", "/FO", "CSV", "/NH"],
                capture_output=True, text=True, timeout=15, check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            found.append({"image": image, "probe_error": f"{type(error).__name__}: {error}"})
            continue
        if completed.returncode != 0 or "error" in (completed.stdout + completed.stderr).lower()[:40]:
            found.append({"image": image, "probe_error":
                          (completed.stderr or completed.stdout).strip() or "tasklist_failed"})
            continue
        for row in csv.reader(io.StringIO(completed.stdout)):
            if len(row) >= 2 and row[0].lower() == image:
                try:
                    found.append({"image": row[0], "pid": int(row[1])})
                except ValueError:
                    continue
    return found


class WorkstationBusy(RuntimeError):
    def __init__(self, reason: str, detail: dict):
        super().__init__(f"{BUSY_STATUS}: {reason}")
        self.reason = reason
        self.detail = detail

    def as_record(self) -> dict:
        return {"status": BUSY_STATUS, "reason": self.reason, **self.detail}


@dataclass
class WorkstationLock:
    issue: int | str
    run_id: str
    path: Path = field(default_factory=default_lock_path)
    launcher: str = "run_issue22_scenario"
    process_lister: object = list_webots_processes
    owner: dict | None = None
    events: list = field(default_factory=list)
    _fd: int | None = None

    def _owner_record(self) -> dict:
        pid = os.getpid()
        return {
            "schema": 1,
            "issue": self.issue,
            "run_id": self.run_id,
            "pid": pid,
            "process_start_token": process_start_token(pid),
            "host": socket.gethostname(),
            "launcher": self.launcher,
            "argv": list(sys.argv),
            "cwd": str(Path.cwd()),
            "acquired_utc": datetime.now(UTC).isoformat(),
        }

    @staticmethod
    def read_owner(path: Path) -> dict | None:
        try:
            value = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None
        return value if isinstance(value, dict) else None

    def _owner_alive(self, owner: dict) -> bool:
        if owner.get("host") not in (None, socket.gethostname()):
            return True  # cannot verify a process on another host
        token = process_start_token(owner.get("pid"))
        if token is None:
            return False
        recorded = owner.get("process_start_token")
        if token == "unverifiable" or recorded in (None, "unverifiable"):
            return True
        return token == recorded  # different start time => PID was reused

    def _try_create(self) -> bool:
        try:
            fd = os.open(self.path, os.O_CREAT | os.O_EXCL | os.O_RDWR, 0o644)
        except FileExistsError:
            return False
        record = self._owner_record()
        os.write(fd, (json.dumps(record, indent=2) + "\n").encode("utf-8"))
        os.fsync(fd)
        self._fd = fd
        self.owner = record
        return True

    def acquire(self) -> dict:
        if self._fd is not None:
            raise RuntimeError("WorkstationLock instance already holds the lock")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        for _attempt in range(3):
            if self._try_create():
                break
            existing = self.read_owner(self.path)
            if existing is None:
                raise WorkstationBusy("lock_owner_unverifiable",
                                      {"lock_path": str(self.path)})
            if self._owner_alive(existing):
                raise WorkstationBusy("lock_held_by_live_owner",
                                      {"lock_path": str(self.path), "owner": existing})
            stale = self.path.with_name(
                f"{self.path.name}.stale-{existing.get('pid')}-{time.time_ns()}")
            try:
                os.rename(self.path, stale)
            except OSError:
                continue  # another contender recovered or re-locked it first
            moved = self.read_owner(stale)
            self.events.append({"event": "recovered_stale_lock", "stale_owner": moved,
                                "archived_as": str(stale)})
            if moved != existing:
                raise WorkstationBusy("stale_lock_recovery_race",
                                      {"lock_path": str(self.path), "moved": str(stale)})
        else:
            raise WorkstationBusy("lock_contention", {"lock_path": str(self.path)})
        try:
            foreign = [item for item in self.process_lister()]
        except Exception as error:  # noqa: BLE001 - fail closed on probe errors
            foreign = [{"probe_error": f"{type(error).__name__}: {error}"}]
        self.owner["preexisting_webots_processes"] = foreign
        if foreign:
            self.release()
            raise WorkstationBusy("foreign_webots_session_running",
                                  {"lock_path": str(self.path), "webots_processes": foreign,
                                   "action": "preserved_not_terminated"})
        return dict(self.owner)

    def release(self) -> str:
        if self._fd is None:
            return "not_held"
        current = None
        try:
            os.lseek(self._fd, 0, os.SEEK_SET)
            current = json.loads(os.read(self._fd, 1 << 16).decode("utf-8"))
        except (OSError, ValueError):
            current = None
        os.close(self._fd)
        self._fd = None
        on_disk = self.read_owner(self.path)
        mine = {k: (self.owner or {}).get(k) for k in ("run_id", "pid", "process_start_token")}
        if on_disk is not None and all(on_disk.get(k) == v for k, v in mine.items()):
            try:
                self.path.unlink()
            except OSError as error:
                self.events.append({"event": "release_unlink_failed", "error": str(error)})
                return "release_failed"
            return "released"
        self.events.append({"event": "lock_replaced_while_held", "fd_record": current,
                            "on_disk": on_disk})
        return "not_owner_left_untouched"

    def __enter__(self):
        self.acquire()
        return self

    def __exit__(self, *_exc) -> None:
        self.release()
