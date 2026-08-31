#!/usr/bin/env python3
"""Set one PX4 MAVLink parameter and verify the returned PARAM_VALUE.

This helper is intended for explicit SITL experiments. It does not persist values to
PX4 source files or airframe defaults; a fresh SITL process starts from the normal PX4
configuration again.
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class ParamSetConfig:
    host: str = "0.0.0.0"
    port: int = 14540
    target_system: int = 1
    target_component: int = 1
    source_system: int = 254
    source_component: int = 191
    timeout_s: float = 2.0
    retries: int = 5
    tolerance: float = 1.0e-4

    def validate(self) -> None:
        if not self.host:
            raise ValueError("host must not be empty")
        if self.port <= 0 or self.port > 65535:
            raise ValueError("port must be within [1, 65535]")
        for name, value in (
            ("target_system", self.target_system),
            ("target_component", self.target_component),
            ("source_system", self.source_system),
            ("source_component", self.source_component),
        ):
            if value <= 0 or value > 255:
                raise ValueError(f"{name} must be within [1, 255]")
        if not math.isfinite(self.timeout_s) or self.timeout_s <= 0.0:
            raise ValueError("timeout_s must be finite and positive")
        if self.retries <= 0 or self.retries > 20:
            raise ValueError("retries must be within [1, 20]")
        if not math.isfinite(self.tolerance) or self.tolerance <= 0.0:
            raise ValueError("tolerance must be finite and positive")


def normalized_param_id(value: Any) -> str:
    if isinstance(value, bytes):
        return value.decode("ascii", errors="ignore").rstrip("\x00")
    return str(value).rstrip("\x00")


def validate_parameter(name: str, value: float) -> None:
    if not name or len(name) > 16 or not name.isascii():
        raise ValueError("parameter name must be non-empty ASCII with at most 16 characters")
    if not math.isfinite(value):
        raise ValueError("parameter value must be finite")


def send_gcs_heartbeat(connection: Any, mavutil: Any) -> None:
    connection.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0,
        0,
        mavutil.mavlink.MAV_STATE_ACTIVE,
        3,
    )


def wait_for_parameter(connection: Any, name: str, timeout_s: float) -> float | None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        message = connection.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
        if message is None:
            continue
        if normalized_param_id(message.param_id) == name:
            return float(message.param_value)
    return None


def set_parameter(name: str, value: float, config: ParamSetConfig) -> float:
    config.validate()
    validate_parameter(name, value)
    try:
        from pymavlink import mavutil
    except ImportError as error:
        raise RuntimeError("pymavlink is required for MAVLink PX4 parameter override") from error

    connection = mavutil.mavlink_connection(
        f"udpin:{config.host}:{config.port}",
        source_system=config.source_system,
        source_component=config.source_component,
    )
    try:
        heartbeat = connection.wait_heartbeat(timeout=config.timeout_s * config.retries)
        if heartbeat is None:
            raise RuntimeError(
                f"PX4 MAVLink heartbeat was not received on UDP {config.port}"
            )
        for _ in range(config.retries):
            send_gcs_heartbeat(connection, mavutil)
            connection.mav.param_request_read_send(
                config.target_system,
                config.target_component,
                name.encode("ascii"),
                -1,
            )
            current = wait_for_parameter(connection, name, config.timeout_s)
            if current is None:
                continue
            if abs(current - value) <= config.tolerance:
                return current

            connection.mav.param_set_send(
                config.target_system,
                config.target_component,
                name.encode("ascii"),
                float(value),
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
            returned = wait_for_parameter(connection, name, config.timeout_s)
            if returned is not None and abs(returned - value) <= config.tolerance:
                return returned
        raise RuntimeError(
            f"PX4 did not acknowledge {name}={value:.9g} within "
            f"{config.retries} attempts"
        )
    finally:
        connection.close()


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name")
    parser.add_argument("value", type=float)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=14540)
    parser.add_argument("--target-system", type=int, default=1)
    parser.add_argument("--target-component", type=int, default=1)
    parser.add_argument("--source-system", type=int, default=254)
    parser.add_argument("--source-component", type=int, default=191)
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--retries", type=int, default=5)
    parser.add_argument("--tolerance", type=float, default=1.0e-4)
    parser.add_argument("--dry-run", action="store_true")
    return parser.parse_args()


def main() -> int:
    args = parse_arguments()
    config = ParamSetConfig(
        host=args.host,
        port=args.port,
        target_system=args.target_system,
        target_component=args.target_component,
        source_system=args.source_system,
        source_component=args.source_component,
        timeout_s=args.timeout,
        retries=args.retries,
        tolerance=args.tolerance,
    )
    config.validate()
    validate_parameter(args.name, args.value)
    if args.dry_run:
        print(
            {
                "target": f"udpin:{config.host}:{config.port}",
                "parameter": args.name,
                "value": args.value,
                "target_system": config.target_system,
                "target_component": config.target_component,
            }
        )
        return 0
    returned = set_parameter(args.name, args.value, config)
    print(f"verified {args.name}={returned:.9g}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
