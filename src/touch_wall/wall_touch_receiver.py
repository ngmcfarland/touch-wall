#!/usr/bin/env python3
"""Poll touch nodes, maintain the wall state, and publish OSC deltas.

Install dependencies with:
    uv sync

Example:
    uv run python src/touch_wall/wall_touch_receiver.py
"""

import argparse
import os
import sys
import time
from typing import Iterable, List, Optional, Sequence, Tuple

import serial
from dotenv import load_dotenv
from pythonosc.udp_client import SimpleUDPClient


BOARD_COUNT: int = int(os.getenv("TOUCH_WALL_BOARD_COUNT", "24"))
SENSORS_PER_BOARD: int = 24

UART_BAUDRATE: int = 115200
SOF: int = 0xA5
EOF_MARKER: int = 0x5A
POLL_COMMAND: int = 0x01
RESET_BASELINE_COMMAND: int = 0x02
STOP_READING_COMMAND: int = 0x03
CALIBRATION_START_COMMAND: int = 0x04
CALIBRATION_SAVE_COMMAND: int = 0x05
STATE_COMMAND: int = 0x81
ACK_COMMAND: int = 0x82
ACK_SUCCESS: int = 0x00
ACK_FAILURE: int = 0x01
NORMALIZED_VALUE_MAX: int = 15
CONTROL_COMMANDS: dict[str, int] = {
    "reset": RESET_BASELINE_COMMAND,
    "stop": STOP_READING_COMMAND,
    "calibrate-start": CALIBRATION_START_COMMAND,
    "calibrate-save": CALIBRATION_SAVE_COMMAND,
}

SENSOR_COUNTS: list[int] = [
    24, 24, 24, 24, 24, 8, 24, 24,
    24, 24, 24, 24, 24, 24, 24, 24,
    24, 24, 24, 24, 24, 24, 24, 24,
    24, 24, 24, 24, 24, 24, 24, 24,
]
TOTAL_SENSOR_COUNT: int = sum(SENSOR_COUNTS[:BOARD_COUNT])


def crc8(data: Iterable[int]) -> int:
    """Return the CRC-8/ATM checksum for the provided byte sequence."""
    crc: int = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def expected_sensor_count(board_id: int) -> int:
    """Return the number of sensor channels mounted on a board."""
    if not 0 <= board_id < BOARD_COUNT:
        raise ValueError("board_id must be between 0 and 23")
    return SENSOR_COUNTS[board_id]


def first_global_sensor(board_id: int) -> int:
    """Map a board-local sensor index to its index in the full wall array."""
    if not 0 <= board_id < BOARD_COUNT:
        raise ValueError("board_id must be between 0 and 23")
    return sum(SENSOR_COUNTS[:board_id])


def pack_poll_request(board_id: int) -> bytes:
    """Create the 4-byte poll request understood by the wall touch nodes."""
    body: bytes = bytes((POLL_COMMAND, board_id))
    return bytes((SOF,)) + body + bytes((crc8(body),))


def pack_command_request(command: int, board_id: int) -> bytes:
    """Create a 4-byte addressed control request."""
    if command not in CONTROL_COMMANDS.values():
        raise ValueError("unsupported control command")
    if not 0 <= board_id < BOARD_COUNT:
        raise ValueError("board_id must be between 0 and 23")
    body: bytes = bytes((command, board_id))
    return bytes((SOF,)) + body + bytes((crc8(body),))


def unpack_state_payload(payload: bytes, sensor_count: int) -> List[int]:
    """Unpack two 4-bit normalized sensor values from each payload byte."""
    return [
        (payload[index // 2] >> (4 * (index % 2))) & NORMALIZED_VALUE_MAX
        for index in range(sensor_count)
    ]


def read_state_response(
    port: serial.Serial,
    expected_board_id: int,
    timeout: float,
) -> Optional[Tuple[int, List[int]]]:
    """Read and validate one addressed board response, or return None on timeout."""
    sensor_count: int = expected_sensor_count(expected_board_id)
    payload_size: int = (sensor_count + 1) // 2
    frame_size: int = payload_size + 7
    buffer: bytearray = bytearray()
    deadline: float = time.monotonic() + timeout

    while time.monotonic() < deadline:
        byte = port.read(1)
        if not byte:
            continue
        buffer.extend(byte)

        while buffer:
            if buffer[0] != SOF:
                del buffer[0]
                continue
            if len(buffer) < frame_size:
                break

            frame = bytes(buffer[:frame_size])
            body = frame[1:-2]
            valid = (
                frame[1] == STATE_COMMAND
                and frame[2] == expected_board_id
                and frame[3] == sensor_count
                and frame[-2] == crc8(body)
                and frame[-1] == EOF_MARKER
            )
            if not valid:
                del buffer[0]
                continue

            del buffer[:frame_size]
            sequence: int = frame[4]
            payload: bytes = frame[5:-2]
            return sequence, unpack_state_payload(payload, sensor_count)

    return None


def read_command_ack(
    port: serial.Serial,
    expected_board_id: int,
    expected_command: int,
    timeout: float,
) -> Optional[bool]:
    """Read an acknowledgement for one addressed command, or return None on timeout."""
    buffer: bytearray = bytearray()
    deadline: float = time.monotonic() + timeout

    while time.monotonic() < deadline:
        byte = port.read(1)
        if not byte:
            continue
        buffer.extend(byte)

        while buffer:
            if buffer[0] != SOF:
                del buffer[0]
                continue
            if len(buffer) < 7:
                break

            frame = bytes(buffer[:7])
            body = frame[1:-2]
            valid = (
                frame[1] == ACK_COMMAND
                and frame[2] == expected_command
                and frame[3] == expected_board_id
                and frame[-2] == crc8(body)
                and frame[-1] == EOF_MARKER
            )
            if not valid:
                del buffer[0]
                continue

            del buffer[:7]
            return frame[4] == ACK_SUCCESS

    return None


class WallState:
    """Track the latest state and initialization status of every wall sensor."""

    def __init__(self) -> None:
        """Create an empty state snapshot for the full wall and each board."""
        self.states: List[int] = [0] * TOTAL_SENSOR_COUNT
        self.initialized_boards: List[bool] = [False] * BOARD_COUNT

    def update_board(
        self,
        board_id: int,
        local_states: Sequence[int],
    ) -> List[Tuple[int, int]]:
        """Apply a board's sensor state and return every changed global sensor."""
        expected: int = expected_sensor_count(board_id)
        if len(local_states) != expected:
            raise ValueError(
                f"board {board_id} reported {len(local_states)} sensors; expected {expected}"
            )
        if any(
            not 0 <= value <= NORMALIZED_VALUE_MAX for value in local_states
        ):
            raise ValueError("sensor values must be between 0 and 15")

        first_sensor: int = first_global_sensor(board_id)
        first_update: bool = not self.initialized_boards[board_id]
        changed: List[Tuple[int, int]] = []
        for local_index, value in enumerate(local_states):
            global_index: int = first_sensor + local_index
            if first_update or self.states[global_index] != value:
                changed.append((global_index, value))
            self.states[global_index] = value

        self.initialized_boards[board_id] = True
        return changed


def poll_board(
    port: serial.Serial,
    board_id: int,
    response_timeout: float,
) -> Optional[Tuple[int, List[int]]]:
    """Send a poll request to one board and return its decoded response."""
    request: bytes = pack_poll_request(board_id)
    written: int = port.write(request)  # type: ignore
    if written != len(request):
        raise IOError(
            f"Serial write incomplete for board {board_id} ({written} of {len(request)} bytes)"
        )
    return read_state_response(port, board_id, response_timeout)


def send_board_command(
    port: serial.Serial,
    board_id: int,
    command: int,
    response_timeout: float,
) -> bool:
    """Send an addressed command and return whether the node accepted it."""
    request: bytes = pack_command_request(command, board_id)
    written: int = port.write(request)  # type: ignore
    if written != len(request):
        raise IOError(
            f"Serial write incomplete for board {board_id} ({written} of {len(request)} bytes)"
        )

    acknowledged: Optional[bool] = read_command_ack(
        port,
        board_id,
        command,
        response_timeout,
    )
    if acknowledged is None:
        raise TimeoutError(f"No command acknowledgement from board {board_id}")
    return acknowledged


def parse_bool(value: str) -> bool:
    """Parse a boolean command-line or environment value."""
    normalized: str = value.strip().lower()
    if normalized in ("1", "true", "yes", "on"):
        return True
    if normalized in ("0", "false", "no", "off"):
        return False
    raise argparse.ArgumentTypeError(
        "expected a boolean value (true/false, yes/no, on/off, or 1/0)"
    )


def run(
    port_name: str,
    osc_host: str,
    osc_port: int,
    response_timeout: float,
    send_osc: bool = True,
) -> None:
    """Continuously poll every board and optionally emit per-sensor OSC deltas."""
    wall = WallState()

    with SimpleUDPClient(osc_host, osc_port) as osc_client, serial.Serial(
        port=port_name,
        baudrate=UART_BAUDRATE,
        timeout=0.01,
        write_timeout=1,
    ) as port:
        print(f"Polling {port_name} at {UART_BAUDRATE} baud;")
        if send_osc:
            print(f"Sending OSC deltas to {osc_host}:{osc_port}")
        else:
            print("OSC sending disabled")

        while True:
            for board_id in range(BOARD_COUNT):
                response = poll_board(port, board_id, response_timeout)
                if response is None:
                    print(
                        f"No valid response from board {board_id}",
                        file=sys.stderr,
                    )
                    continue

                sequence, local_values = response
                first_update: bool = not wall.initialized_boards[board_id]
                changes: List[Tuple[int, int]] = wall.update_board(
                    board_id, local_values
                )
                for sensor_index, value in changes:
                    if send_osc:
                        osc_client.send_message(  # type: ignore[no-untyped-call]
                            f"/touch/{sensor_index}",
                            value,
                        )
                    else:
                        print(f"/touch/{sensor_index} {value}")

                if first_update:
                    print(f"Board {board_id} initialized (sequence {sequence})")


def run_control_command(
    port_name: str,
    command: int,
    board_ids: Sequence[int],
    response_timeout: float,
) -> bool:
    """Send a one-shot command to each selected board and report acknowledgements."""
    if command not in CONTROL_COMMANDS.values():
        raise ValueError("unsupported control command")
    succeeded = True
    command_name = next(
        name for name, value in CONTROL_COMMANDS.items() if value == command
    )
    with serial.Serial(
        port=port_name,
        baudrate=UART_BAUDRATE,
        timeout=0.01,
        write_timeout=1,
    ) as port:
        for board_id in board_ids:
            try:
                acknowledged = send_board_command(
                    port,
                    board_id,
                    command,
                    response_timeout,
                )
            except TimeoutError as error:
                print(str(error), file=sys.stderr)
                succeeded = False
                continue

            if acknowledged:
                print(f"Board {board_id} acknowledged {command_name}")
            else:
                print(
                    f"Board {board_id} rejected {command_name}",
                    file=sys.stderr,
                )
                succeeded = False

    return succeeded


def build_parser() -> argparse.ArgumentParser:
    """Create the command-line parser, using environment variables as defaults."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--port",
        default=os.getenv("TOUCH_WALL_PORT"),
        help="USB serial port, e.g. COM3 or /dev/ttyUSB0",
    )
    parser.add_argument(
        "--baudrate",
        type=int,
        default=os.getenv("TOUCH_WALL_BAUDRATE", str(UART_BAUDRATE)),
    )
    parser.add_argument(
        "--osc-host", default=os.getenv("TOUCH_WALL_OSC_HOST", "127.0.0.1")
    )
    parser.add_argument(
        "--osc-port",
        type=int,
        default=os.getenv("TOUCH_WALL_OSC_PORT", "9000"),
    )
    parser.add_argument(
        "--response-timeout",
        type=float,
        default=os.getenv("TOUCH_WALL_RESPONSE_TIMEOUT", "0.25"),
        help="Seconds to wait for each board response",
    )
    parser.add_argument(
        "--send-osc",
        type=parse_bool,
        default=os.getenv("TOUCH_WALL_SEND_OSC", "true"),
        metavar="BOOL",
        help="Send OSC messages (true/false; default: true)",
    )
    parser.add_argument(
        "--command",
        choices=tuple(CONTROL_COMMANDS),
        help="Send a one-shot board command instead of starting the polling loop",
    )
    parser.add_argument(
        "--board-id",
        type=int,
        action="append",
        dest="board_ids",
        help="Board to command; may be supplied more than once",
    )
    parser.add_argument(
        "--all-boards",
        action="store_true",
        help="Send the selected command to boards 0 through 23",
    )
    return parser


def main() -> None:
    """Parse configuration and start the wall receiver loop."""
    load_dotenv()
    parser = build_parser()
    args = parser.parse_args()

    if args.port is None:
        parser.error("provide --port or set TOUCH_WALL_PORT in .env")
    if args.baudrate != UART_BAUDRATE:
        parser.error("baudrate must match the node firmware (115200)")
    if not 0 < args.osc_port <= 65535:
        parser.error("osc-port must be between 1 and 65535")
    if args.response_timeout <= 0:
        parser.error("response-timeout must be greater than zero")

    if args.command is None:
        if args.board_ids is not None or args.all_boards:
            parser.error("--board-id and --all-boards require --command")
    else:
        if args.all_boards and args.board_ids is not None:
            parser.error("use either --board-id or --all-boards with --command")
        if not args.all_boards and args.board_ids is None:
            parser.error("--command requires --board-id or --all-boards")
        if args.board_ids is not None and any(
            not 0 <= board_id < BOARD_COUNT for board_id in args.board_ids
        ):
            parser.error("board IDs must be between 0 and 23")

        board_ids = (
            list(range(BOARD_COUNT))
            if args.all_boards
            else list(dict.fromkeys(args.board_ids))
        )
        if not run_control_command(
            args.port,
            CONTROL_COMMANDS[args.command],
            board_ids,
            args.response_timeout,
        ):
            sys.exit(1)
        return

    run(
        args.port,
        args.osc_host,
        args.osc_port,
        args.response_timeout,
        args.send_osc,
    )


if __name__ == "__main__":
    main()
