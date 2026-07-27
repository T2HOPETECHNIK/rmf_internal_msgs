#!/usr/bin/env python3
"""
Poll rmf-web api-server task states and append task timing rows to CSV files.

Watches all dashboard task types (patrol, delivery, linen, CSSD, OT) while the
sim is running. When a task reaches a terminal status (completed, canceled,
killed, failed, etc.), rows are appended to:

  <log_dir>/delivery_timing_all.csv   (default: all robots in one file)

Optional: <log_dir>/<robot_name>.csv with --per-robot

Typical usage (started automatically by start_cgh_sim.sh when DELIVERY_LOG=1):

  python3 simulation/scripts/delivery_task_logger.py \\
    --log-dir simulation/logs/delivery_timing

Manual run:

  python3 SNW-CGH/simulation/scripts/delivery_task_logger.py --log-dir SNW-CGH/simulation/logs/delivery_timing
"""

from __future__ import annotations

import argparse
import csv
import json
import signal
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

ACTIVE_STATUSES = frozenset({
    "uninitialized",
    "queued",
    "standby",
    "underway",
    "delayed",
    "blocked",
})

TERMINAL_STATUSES = frozenset({
    "completed",
    "canceled",
    "killed",
    "failed",
    "skipped",
    "error",
})

FLEET_TO_GROUP = {
    "mir_ed_food": "ed_food",
    "flashbot_medication": "medication",
    "flashbot_portering": "portering",
    "medic": "medication",
    "porter": "portering",
    "mir_mc_linen": "mc_linen",
    "mir_mc_cssd": "mc_cssd",
    "mir": "ot",
    "mir_ot": "ot",
}

# Ignore API tasks requested before this many ms before logger start (clock skew).
SESSION_REQUEST_GRACE_MS = 120_000

# Dashboard allowedTasks in main.json (task_definition_id -> display_name).
TASK_DEFINITION_DISPLAY_NAMES = {
    "patrol": "Patrol Task",
    "delivery": "Delivery",
    "double-compose-delivery": "Linen Delivery",
    "delivery_pickup": "Linen Delivery - 1:1",
    "single_pickup_multi_dropoff": "CSSD Clean Delivery",
    "multi_pickup_single_dropoff": "CSSD Dirty Collection",
    "ot_delivery_pickup": "OT Delivery - 1:1",
    "delivery_area_pickup": "OT Delivery - Area Pickup",
    "delivery_sequential_lot_pickup": "OT Delivery - Sequential Lot Pickup",
}

COMPOSE_TASK_DEFINITION_IDS = frozenset({
    "double-compose-delivery",
    "delivery_pickup",
    "ot_delivery_pickup",
    "delivery_sequential_lot_pickup",
    "delivery_area_pickup",
    "single_pickup_multi_dropoff",
    "multi_pickup_single_dropoff",
})

CSV_COLUMNS = [
    "logged_at_iso",
    "task_id",
    "robot_name",
    "robot_group",
    "fleet_name",
    "status",
    "end_reason",
    "category",
    "task_definition_id",
    "task_display_name",
    "duration_sec",
    "task_start_iso",
    "task_finish_iso",
    "unix_millis_start",
    "unix_millis_finish",
    "first_seen_iso",
    "terminal_at_iso",
    "pickup_label",
    "destination_label",
    "cart_id",
    "requester",
]

DEFAULT_COMBINED_CSV = "delivery_timing_all.csv"


def _iso_now() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


def _ms_to_iso(ms: int | None) -> str:
    if ms is None:
        return ""
    return datetime.fromtimestamp(ms / 1000.0, tz=timezone.utc).astimezone().isoformat(
        timespec="seconds"
    )


def _http_json(url: str, timeout: float = 5.0) -> Any:
    req = urllib.request.Request(url, headers={"Accept": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode())


def _label_lookup(labels: list[str] | None, key: str) -> str:
    if not labels:
        return ""
    prefix = f"{key}="
    for item in labels:
        if item.startswith(prefix):
            return item[len(prefix):]
    return ""


def _stringify_label_value(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, str):
        return value
    if isinstance(value, (int, float, bool)):
        return str(value)
    if isinstance(value, list):
        return "; ".join(_stringify_label_value(item) for item in value if item is not None)
    return str(value)


def _csv_cell(value: str) -> str:
    """Keep each value inside a single CSV column (no raw commas/newlines)."""
    if not value:
        return ""
    return value.replace("\r", " ").replace("\n", " ").replace(",", ";").strip()


def _parse_booking_labels(labels: list[str] | None) -> dict[str, str]:
    """Extract dashboard task fields from JSON (or legacy pickup=/destination=) labels."""
    parsed = {
        "task_definition_id": "",
        "pickup_label": _csv_cell(_label_lookup(labels, "pickup")),
        "destination_label": _csv_cell(_label_lookup(labels, "destination")),
        "cart_id": "",
    }
    if not labels:
        return parsed

    for item in labels:
        if not isinstance(item, str) or not item.startswith("{"):
            continue
        try:
            data = json.loads(item)
        except json.JSONDecodeError:
            continue
        description = data.get("description")
        if not isinstance(description, dict):
            continue

        task_def_id = description.get("task_definition_id")
        if task_def_id:
            parsed["task_definition_id"] = str(task_def_id)

        if description.get("cart_id") is not None:
            parsed["cart_id"] = _csv_cell(_stringify_label_value(description["cart_id"]))

        if description.get("pickup") is not None:
            parsed["pickup_label"] = _csv_cell(_stringify_label_value(description["pickup"]))
        if description.get("destination") is not None:
            parsed["destination_label"] = _csv_cell(
                _stringify_label_value(description["destination"])
            )

        # First valid JSON booking label wins.
        break

    return parsed


def _task_display_name(task_definition_id: str) -> str:
    if not task_definition_id:
        return ""
    return TASK_DEFINITION_DISPLAY_NAMES.get(task_definition_id, task_definition_id)


def _normalize_category(api_category: str, task_definition_id: str) -> str:
    if task_definition_id in COMPOSE_TASK_DEFINITION_IDS:
        return "compose"
    if task_definition_id == "patrol":
        return "patrol"
    if task_definition_id == "delivery":
        return "delivery"
    if api_category in COMPOSE_TASK_DEFINITION_IDS:
        return "compose"
    return api_category or task_definition_id


def _duration_sec(task: dict[str, Any], first_seen_mono: float, terminal_mono: float) -> str:
    start_ms = task.get("unix_millis_start_time")
    finish_ms = task.get("unix_millis_finish_time")
    if isinstance(start_ms, int) and isinstance(finish_ms, int) and finish_ms >= start_ms:
        return f"{(finish_ms - start_ms) / 1000.0:.3f}"
    return f"{terminal_mono - first_seen_mono:.3f}"


class DeliveryTaskLogger:
    def __init__(
        self,
        api_base: str,
        log_dir: Path,
        poll_interval: float,
        page_limit: int,
        dedup_file: Path,
        combined_csv: Path | None,
        per_robot_csv: bool,
    ):
        self.api_base = api_base.rstrip("/")
        self.log_dir = log_dir
        self.poll_interval = poll_interval
        self.page_limit = page_limit
        self.dedup_file = dedup_file
        self.combined_csv = combined_csv
        self.per_robot_csv = per_robot_csv
        self.log_dir.mkdir(parents=True, exist_ok=True)

        self._tracked: dict[str, dict[str, Any]] = {}
        self._logged_ids: set[str] = self._load_logged_ids()
        self._headers_written: set[str] = set()
        self._combined_header_written = self._prepare_combined_csv()
        self._shutting_down = False
        self._session_start_ms = int(time.time() * 1000)
        self._session_request_cutoff_ms = (
            self._session_start_ms - SESSION_REQUEST_GRACE_MS
        )

    def _prepare_combined_csv(self) -> bool:
        if self.combined_csv is None:
            return False
        return not self._csv_needs_header(self.combined_csv)

    def _read_csv_header(self, path: Path) -> list[str] | None:
        """Return the first CSV row, or None if the file is missing or empty."""
        if not path.is_file() or path.stat().st_size == 0:
            return None
        try:
            with path.open(newline="", encoding="utf-8") as fh:
                return next(csv.reader(fh), None)
        except OSError:
            return None

    def _csv_needs_header(self, path: Path) -> bool:
        """True when the file is missing, empty, or its first row is not CSV_COLUMNS."""
        header = self._read_csv_header(path)
        return header != CSV_COLUMNS

    def _rotate_bad_csv(self, path: Path, reason: str) -> None:
        """Move a headerless or schema-mismatched CSV aside before rewriting."""
        if not path.is_file() or path.stat().st_size == 0:
            return
        backup = path.with_name(f"{path.stem}.{reason}{int(time.time())}.csv")
        path.rename(backup)
        print(
            f"[delivery_task_logger] rotated {path.name} -> {backup.name}",
            flush=True,
        )

    def _load_logged_ids(self) -> set[str]:
        if not self.dedup_file.is_file():
            return set()
        try:
            data = json.loads(self.dedup_file.read_text())
            return set(data.get("task_ids", []))
        except (json.JSONDecodeError, OSError):
            return set()

    def _persist_logged_ids(self) -> None:
        self.dedup_file.write_text(
            json.dumps({"task_ids": sorted(self._logged_ids)}, indent=2) + "\n"
        )

    def _fetch_tasks(self) -> list[dict[str, Any]]:
        query = urllib.parse.urlencode({"limit": self.page_limit})
        url = f"{self.api_base}/tasks?{query}"
        data = _http_json(url)
        if not isinstance(data, list):
            return []
        return [t for t in data if isinstance(t, dict)]

    def _task_request_ms(self, task: dict[str, Any]) -> int | None:
        booking = task.get("booking") or {}
        if not isinstance(booking, dict):
            return None
        request_ms = booking.get("unix_millis_request_time")
        return request_ms if isinstance(request_ms, int) else None

    def _is_stale_api_task(self, task: dict[str, Any]) -> bool:
        """True when api-server still lists a task active but it already finished."""
        status = task.get("status") or ""
        finish_ms = task.get("unix_millis_finish_time")
        return status in ACTIVE_STATUSES and isinstance(finish_ms, int)

    def _should_track_task(self, task: dict[str, Any]) -> bool:
        request_ms = self._task_request_ms(task)
        if request_ms is None:
            return False
        if request_ms < self._session_request_cutoff_ms:
            return False
        if self._is_stale_api_task(task):
            return False
        return True

    def _robot_name(self, task: dict[str, Any]) -> str:
        assigned = task.get("assigned_to") or {}
        name = assigned.get("name") if isinstance(assigned, dict) else None
        if name:
            return str(name)
        return "_unassigned"

    def _fleet_name(self, task: dict[str, Any]) -> str:
        assigned = task.get("assigned_to") or {}
        group = assigned.get("group") if isinstance(assigned, dict) else None
        return str(group) if group else ""

    def _robot_group(self, fleet_name: str, robot_name: str) -> str:
        if fleet_name in FLEET_TO_GROUP:
            return FLEET_TO_GROUP[fleet_name]
        if robot_name.startswith("ed_food_"):
            return "ed_food"
        if robot_name.startswith(("medi_", "medic_")):
            return "medication"
        if robot_name.startswith(("port_", "porter_")):
            return "portering"
        if robot_name.startswith("LINDI-"):
            return "mc_linen"
        if robot_name.startswith("STERI-"):
            return "mc_cssd"
        if robot_name.startswith("mir00"):
            return "ot"
        return fleet_name or "unknown"

    def _write_csv_row(self, path: Path, row: dict[str, str], header_written: bool) -> bool:
        del header_written  # header presence is determined from the file each write
        write_header = self._csv_needs_header(path)

        if write_header and path.is_file() and path.stat().st_size > 0:
            first_row = self._read_csv_header(path)
            reason = "schema-mismatch"
            if first_row and first_row[0] != CSV_COLUMNS[0]:
                reason = "headerless"
            self._rotate_bad_csv(path, reason)
            write_header = True

        with path.open("a", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=CSV_COLUMNS, extrasaction="ignore")
            if write_header:
                writer.writeheader()
            writer.writerow(row)
        return True

    def _append_row(self, robot: str, row: dict[str, str]) -> None:
        if self.combined_csv is not None:
            self._combined_header_written = self._write_csv_row(
                self.combined_csv, row, self._combined_header_written
            )
        if not self.per_robot_csv:
            return
        path = self.log_dir / f"{robot}.csv"
        has_header = robot in self._headers_written or not self._csv_needs_header(path)
        wrote_header = self._write_csv_row(path, row, has_header)
        if wrote_header:
            self._headers_written.add(robot)

    def _write_row(
        self,
        task_id: str,
        meta: dict[str, Any],
        *,
        end_reason: str,
        status: str,
    ) -> None:
        if task_id in self._logged_ids:
            return
        task = meta["task"]
        robot = self._robot_name(task)
        fleet = self._fleet_name(task)
        booking = task.get("booking") or {}
        labels = booking.get("labels") if isinstance(booking, dict) else None
        label_fields = _parse_booking_labels(labels)
        task_definition_id = label_fields["task_definition_id"]

        start_ms = task.get("unix_millis_start_time")
        finish_ms = task.get("unix_millis_finish_time")
        api_category = str(task.get("category") or "")
        row = {
            "logged_at_iso": _iso_now(),
            "task_id": _csv_cell(task_id),
            "robot_name": _csv_cell(robot),
            "robot_group": _csv_cell(self._robot_group(fleet, robot)),
            "fleet_name": _csv_cell(fleet),
            "status": _csv_cell(status),
            "end_reason": _csv_cell(end_reason),
            "category": _csv_cell(_normalize_category(api_category, task_definition_id)),
            "task_definition_id": _csv_cell(task_definition_id),
            "task_display_name": _csv_cell(_task_display_name(task_definition_id)),
            "duration_sec": _duration_sec(
                task, meta["first_seen_mono"], meta["last_seen_mono"]
            ),
            "task_start_iso": _ms_to_iso(start_ms) if isinstance(start_ms, int) else "",
            "task_finish_iso": _ms_to_iso(finish_ms) if isinstance(finish_ms, int) else "",
            "unix_millis_start": str(start_ms or ""),
            "unix_millis_finish": str(finish_ms or ""),
            "first_seen_iso": meta.get("first_seen_iso", ""),
            "terminal_at_iso": _iso_now(),
            "pickup_label": label_fields["pickup_label"],
            "destination_label": label_fields["destination_label"],
            "cart_id": label_fields["cart_id"],
            "requester": _csv_cell(
                str(booking.get("requester") or "") if isinstance(booking, dict) else ""
            ),
        }
        self._append_row(robot, row)
        self._logged_ids.add(task_id)
        self._persist_logged_ids()
        print(
            f"[delivery_task_logger] {robot} task {task_id} -> {status} "
            f"({end_reason}, {row['duration_sec']}s)",
            flush=True,
        )

    def _log_terminal_transition(self, task_id: str, meta: dict[str, Any]) -> None:
        status = meta.get("status") or ""
        if status not in TERMINAL_STATUSES:
            return
        end_reason = status
        if status == "completed" and not meta.get("saw_active"):
            end_reason = "completed_stale"
        self._write_row(task_id, meta, end_reason=end_reason, status=status)

    def flush_sim_stopped(self) -> None:
        for task_id, meta in list(self._tracked.items()):
            if task_id in self._logged_ids:
                continue
            if not meta.get("saw_active"):
                continue
            status = meta.get("status") or ""
            if status in TERMINAL_STATUSES:
                continue
            self._write_row(
                task_id,
                meta,
                end_reason="sim_stopped",
                status=status or "underway",
            )

    def poll_once(self) -> None:
        for task in self._fetch_tasks():
            booking = task.get("booking") or {}
            if not isinstance(booking, dict):
                continue
            task_id = booking.get("id")
            if not task_id:
                continue
            task_id = str(task_id)
            if task_id not in self._tracked and not self._should_track_task(task):
                continue
            status = task.get("status") or ""
            now_mono = time.monotonic()
            now_iso = _iso_now()

            if task_id not in self._tracked:
                saw_active = False
                self._tracked[task_id] = {
                    "task": task,
                    "status": status,
                    "first_seen_mono": now_mono,
                    "first_seen_iso": now_iso,
                    "last_seen_mono": now_mono,
                    "saw_active": saw_active,
                    "seen_terminal_at_start": status in TERMINAL_STATUSES,
                }
                if self._tracked[task_id]["seen_terminal_at_start"]:
                    continue
            else:
                meta = self._tracked[task_id]
                prev_status = meta.get("status") or ""
                meta["task"] = task
                meta["status"] = status
                meta["last_seen_mono"] = now_mono
                if status in ACTIVE_STATUSES:
                    meta["saw_active"] = True
                if (
                    prev_status not in TERMINAL_STATUSES
                    and status in TERMINAL_STATUSES
                ):
                    self._log_terminal_transition(task_id, meta)

    def run(self) -> None:
        targets = []
        if self.combined_csv is not None:
            targets.append(str(self.combined_csv))
        if self.per_robot_csv:
            targets.append(f"{self.log_dir}/<robot>.csv")
        print(
            f"[delivery_task_logger] polling {self.api_base}/tasks every "
            f"{self.poll_interval}s -> {', '.join(targets)}",
            flush=True,
        )
        print(
            f"[delivery_task_logger] session start {_ms_to_iso(self._session_start_ms)}; "
            f"only logging tasks requested after "
            f"{_ms_to_iso(self._session_request_cutoff_ms)}",
            flush=True,
        )

        def _handle_stop(signum, _frame):
            if self._shutting_down:
                return
            self._shutting_down = True
            print(
                f"[delivery_task_logger] signal {signum}: flushing in-flight tasks",
                flush=True,
            )
            self.flush_sim_stopped()
            raise SystemExit(0)

        signal.signal(signal.SIGTERM, _handle_stop)
        signal.signal(signal.SIGINT, _handle_stop)

        while not self._shutting_down:
            try:
                self.poll_once()
            except urllib.error.URLError as exc:
                print(f"[delivery_task_logger] api unreachable: {exc}", flush=True)
            except Exception as exc:  # noqa: BLE001 — keep daemon alive
                print(f"[delivery_task_logger] poll error: {exc}", flush=True)
            time.sleep(self.poll_interval)


def main() -> int:
    script_dir = Path(__file__).resolve().parent
    sim_dir = script_dir.parent
    default_log_dir = sim_dir / "logs" / "delivery_timing"

    parser = argparse.ArgumentParser(
        description="Log delivery task timings to combined and/or per-robot CSV"
    )
    parser.add_argument(
        "--api-url",
        default="http://127.0.0.1:8000",
        help="rmf-web api-server base URL",
    )
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=default_log_dir,
        help="Directory for delivery_timing_all.csv (and optional per-robot CSVs)",
    )
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=1.0,
        help="Seconds between polls of GET /tasks",
    )
    parser.add_argument(
        "--limit",
        type=int,
        default=500,
        help="Max tasks returned per poll (api-server pagination)",
    )
    parser.add_argument(
        "--dedup-file",
        type=Path,
        default=None,
        help="JSON file of task IDs already logged (default: <log-dir>/.logged_task_ids.json)",
    )
    parser.add_argument(
        "--combined-file",
        type=Path,
        default=None,
        help=(
            "Single CSV for all robots/fleets (default: "
            f"<log-dir>/{DEFAULT_COMBINED_CSV}). Pass '' to disable."
        ),
    )
    parser.add_argument(
        "--per-robot",
        action="store_true",
        help="Also write separate <robot_name>.csv files (default is combined file only)",
    )
    parser.add_argument(
        "--no-combined",
        action="store_true",
        help="Per-robot CSVs only (requires --per-robot); disables delivery_timing_all.csv",
    )
    parser.add_argument(
        "--fresh-session",
        action="store_true",
        help="Clear dedup index so stale API tasks from prior runs are ignored",
    )
    args = parser.parse_args()

    dedup = args.dedup_file or (args.log_dir / ".logged_task_ids.json")
    if args.fresh_session and dedup.is_file():
        dedup.unlink()
    combined: Path | None
    if args.no_combined:
        combined = None
    elif args.combined_file is not None and str(args.combined_file) == "":
        combined = None
    elif args.combined_file is not None:
        combined = args.combined_file
    else:
        combined = args.log_dir / DEFAULT_COMBINED_CSV

    logger = DeliveryTaskLogger(
        api_base=args.api_url,
        log_dir=args.log_dir,
        poll_interval=args.poll_interval,
        page_limit=args.limit,
        dedup_file=dedup,
        combined_csv=combined,
        per_robot_csv=args.per_robot or args.no_combined,
    )
    try:
        logger.run()
    except (KeyboardInterrupt, SystemExit):
        logger.flush_sim_stopped()
        print("[delivery_task_logger] stopped", flush=True)
        return 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
