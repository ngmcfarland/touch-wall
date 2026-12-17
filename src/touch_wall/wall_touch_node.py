import json
import os
import time


BOARD_ID = int(os.getenv("BOARD_ID", "0"))
SENSOR_COUNT = int(os.getenv("SENSOR_COUNT", "24"))
MAX_TOUCH_DELTA = int(os.getenv("MAX_TOUCH_DELTA", "60"))
TOUCH_CALIBRATION_FILE = "touch_calibration.json"
MAX_ALLOWED_TOUCH_DELTA = 65535

NORMALIZED_VALUE_MAX = 15

UART_BAUDRATE = 115200
# RS-485 breakout's RTS polarity: true means GP2 high while transmitting.
RS485_TX_ENABLE_LEVEL = True
UART_BITS_PER_BYTE = 10  # 8 data bits, start bit, and stop bit
TX_TURNAROUND_MARGIN_SECONDS = 0.001

SOF = 0xA5
EOF_MARKER = 0x5A
POLL_COMMAND = 0x01
RESET_BASELINE_COMMAND = 0x02
STOP_READING_COMMAND = 0x03
CALIBRATION_START_COMMAND = 0x04
CALIBRATION_SAVE_COMMAND = 0x05
STATE_COMMAND = 0x81
ACK_COMMAND = 0x82
ACK_SUCCESS = 0x00
ACK_FAILURE = 0x01

PAYLOAD_SIZE = (SENSOR_COUNT + 1) // 2

if not 0 <= BOARD_ID <= 23:
    raise ValueError("BOARD_ID must be between 0 and 23")
if SENSOR_COUNT < 1 or SENSOR_COUNT > 24:
    raise ValueError("SENSOR_COUNT must be between 1 and 24")
if MAX_TOUCH_DELTA < 1:
    raise ValueError("MAX_TOUCH_DELTA must be greater than 0")

max_touch_deltas = [MAX_TOUCH_DELTA] * SENSOR_COUNT
calibration_max_deltas = [0] * SENSOR_COUNT
calibration_active = False
filesystem_readonly = False


def crc8(data: bytes | bytearray | tuple[int, ...]) -> int:
    """Compute a CRC-8/ATM checksum (polynomial 0x07, initial value 0)."""
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def validate_touch_deltas(values: object) -> list[int]:
    """Validate a saved or newly measured threshold for every sensor."""
    if not isinstance(values, list) or len(values) != SENSOR_COUNT:
        raise ValueError(
            f"touch calibration must contain exactly {SENSOR_COUNT} values"
        )
    if any(
        type(value) is not int or not 1 <= value <= MAX_ALLOWED_TOUCH_DELTA
        for value in values
    ):
        raise ValueError("touch calibration values must be integers from 1 to 65535")
    return values


def load_touch_deltas(path: str = TOUCH_CALIBRATION_FILE) -> list[int]:
    """Load per-sensor thresholds, falling back to the settings.toml default."""
    try:
        with open(path, "r") as calibration_file:
            data = json.load(calibration_file)
    except OSError as error:
        if isinstance(error, FileNotFoundError):
            return [MAX_TOUCH_DELTA] * SENSOR_COUNT
        print(f"Touch calibration could not be read: {error}")
        return [MAX_TOUCH_DELTA] * SENSOR_COUNT
    except (TypeError, ValueError) as error:
        print(f"Touch calibration is invalid: {error}")
        return [MAX_TOUCH_DELTA] * SENSOR_COUNT

    try:
        if not isinstance(data, dict) or "max_touch_deltas" not in data:
            raise ValueError("missing max_touch_deltas")
        return validate_touch_deltas(data["max_touch_deltas"])
    except (TypeError, ValueError) as error:
        print(f"Touch calibration is invalid: {error}")
        return [MAX_TOUCH_DELTA] * SENSOR_COUNT


def save_touch_deltas(
    values: list[int],
    path: str = TOUCH_CALIBRATION_FILE,
) -> None:
    """Persist validated per-sensor thresholds to the node filesystem."""
    validated_values = validate_touch_deltas(values)
    with open(path, "w") as calibration_file:
        json.dump({"max_touch_deltas": validated_values}, calibration_file)


def normalize_raw_value(
    raw_value: int,
    baseline: int,
    max_touch_delta: int = MAX_TOUCH_DELTA,
) -> int:
    """ Normalize the raw value based on the baseline recorded by the MPR121 board.

    When not touched, there is typically a jitter of +/- 2.
    When touched, the raw value drops below the baseline by some delta.
    Find the unsigned difference between the raw value and baseline
    and normalize that using the MAX_TOUCH_DELTA to be between 0 and
    the NORMALIZED_VALUE_MAX value.

    Args:
        raw_value: The current reading from the MPR121 pin
        baseline: The baseline recorded by the MPR121 on initialization

    Returns:
        A normalized value between 0 and NORMALIZED_VALUE_MAX
    """
    touch_delta = baseline - raw_value
    clamped_value = min(max(touch_delta, 0), max_touch_delta)
    return (
        clamped_value * NORMALIZED_VALUE_MAX + max_touch_delta // 2
    ) // max_touch_delta


def pack_values(values: list[int]) -> bytearray:
    """ Pack the list of integers into a bytearray to be sent over RS-485. """
    payload = bytearray(PAYLOAD_SIZE)
    for sensor_index, value in enumerate(values):
        if not 0 <= value <= NORMALIZED_VALUE_MAX:
            raise ValueError(f"sensor values must be between 0 and {NORMALIZED_VALUE_MAX}")
        payload[sensor_index // 2] |= value << (4 * (sensor_index % 2))
    return payload


def send_frame(frame: bytearray) -> None:
    rs485_direction.value = RS485_TX_ENABLE_LEVEL
    try:
        uart.write(frame)
        time.sleep(
            len(frame) * UART_BITS_PER_BYTE / UART_BAUDRATE
            + TX_TURNAROUND_MARGIN_SECONDS
        )
    finally:
        rs485_direction.value = not RS485_TX_ENABLE_LEVEL


def send_state() -> None:
    """ Send the full state of all touch spots over the RS-485 bus. """
    global sequence_number

    body = bytearray((STATE_COMMAND, BOARD_ID, SENSOR_COUNT, sequence_number))
    body.extend(pack_values(sensor_values))

    frame = bytearray((SOF,))
    frame.extend(body)
    frame.append(crc8(body))
    frame.append(EOF_MARKER)

    send_frame(frame)
    sequence_number = (sequence_number + 1) & 0xFF


def send_ack(command: int, status: int) -> None:
    """Acknowledge a command addressed to this node."""
    body = bytearray((ACK_COMMAND, command, BOARD_ID, status))
    frame = bytearray((SOF,))
    frame.extend(body)
    frame.append(crc8(body))
    frame.append(EOF_MARKER)
    send_frame(frame)


request_buffer = bytearray()
reading_enabled = True


def handle_request_byte(value: int) -> None:
    """ Parse the incoming RS-485 message to determine if and how to respond.

    Args:
        value: The latest int value from the RS-485 stream
    """
    global reading_enabled
    global request_buffer
    global calibration_active
    request_buffer.append(value)
    while len(request_buffer) >= 4:
        if request_buffer[0] != SOF:
            request_buffer = request_buffer[1:]
            continue

        request = request_buffer[:4]
        command = request[1]
        if (
            command
            not in (
                POLL_COMMAND,
                RESET_BASELINE_COMMAND,
                STOP_READING_COMMAND,
                CALIBRATION_START_COMMAND,
                CALIBRATION_SAVE_COMMAND,
            )
            or request[3] != crc8(request[1:3])
        ):
            request_buffer = request_buffer[1:]
            continue

        # Slice the buffer to remove the processed 4-byte request
        request_buffer = request_buffer[4:]
        if request[2] != BOARD_ID:
            continue

        if command == POLL_COMMAND:
            send_state()
        elif command == STOP_READING_COMMAND:
            reading_enabled = False
            calibration_active = False
            sensor_values[:] = [0] * SENSOR_COUNT
            send_ack(command, ACK_SUCCESS)
        elif command == RESET_BASELINE_COMMAND:
            calibration_active = False
            reading_enabled = False
            sensor_values[:] = [0] * SENSOR_COUNT
            reset_succeeded = True
            for touch_input in touch_inputs:
                try:
                    touch_input.reset()
                except (OSError, RuntimeError) as error:
                    print(f"MPR121 reset failed: {error}")
                    reset_succeeded = False
            if reset_succeeded:
                reading_enabled = True
            send_ack(
                command,
                ACK_SUCCESS if reset_succeeded else ACK_FAILURE,
            )
        elif command == CALIBRATION_START_COMMAND:
            if not reading_enabled or filesystem_readonly or calibration_active:
                send_ack(command, ACK_FAILURE)
                continue

            try:
                sensors_touched = any(
                    touch_input.touched()
                    & ((1 << min(max(SENSOR_COUNT - index * 12, 0), 12)) - 1)
                    for index, touch_input in enumerate(touch_inputs)
                    if SENSOR_COUNT > index * 12
                )
            except (OSError, RuntimeError) as error:
                print(f"Touch calibration could not check neutral state: {error}")
                send_ack(command, ACK_FAILURE)
                continue

            if sensors_touched:
                send_ack(command, ACK_FAILURE)
                continue

            calibration_max_deltas[:] = [0] * SENSOR_COUNT
            calibration_active = True
            send_ack(command, ACK_SUCCESS)
        else:
            if not calibration_active:
                send_ack(command, ACK_FAILURE)
                continue
            if any(delta == 0 for delta in calibration_max_deltas):
                missing_sensors = [
                    str(index)
                    for index, delta in enumerate(calibration_max_deltas)
                    if delta == 0
                ]
                print(
                    "Touch calibration incomplete for sensor(s): "
                    + ", ".join(missing_sensors)
                )
                send_ack(command, ACK_FAILURE)
                continue

            try:
                save_touch_deltas(calibration_max_deltas)
            except OSError as error:
                print(f"Touch calibration could not be saved: {error}")
                send_ack(command, ACK_FAILURE)
                continue

            max_touch_deltas[:] = calibration_max_deltas
            calibration_active = False
            send_ack(command, ACK_SUCCESS)


def service_uart() -> None:
    """ Read from UART and handle the incoming values if found. """
    while uart.in_waiting:
        received: bytes | None = uart.read(1)
        if received:
            handle_request_byte(received[0])


def handle_loop() -> None:
    """ Loop through the channels and update each with new values while continuously checking for RS-485 messages. """
    global calibration_active
    if not reading_enabled:
        service_uart()
        return

    calibration_touch_masks = None
    if calibration_active:
        try:
            calibration_touch_masks = tuple(
                touch_input.touched() for touch_input in touch_inputs
            )
        except (OSError, RuntimeError) as error:
            print(f"Touch calibration sampling failed: {error}")
            calibration_active = False

    for channel in range(SENSOR_COUNT):
        touch_input_index = 0 if channel < 12 else 1
        touch_input = touch_inputs[touch_input_index]
        pin = channel % 12
        # Read and update the normalized value from MPR121 board
        raw_value = touch_input.filtered_data(pin=pin)
        baseline = touch_input.baseline_data(pin=pin)
        touch_delta = max(baseline - raw_value, 0)
        sensor_values[channel] = normalize_raw_value(
            raw_value=raw_value,
            baseline=baseline,
            max_touch_delta=max_touch_deltas[channel],
        )
        if (
            calibration_active
            and calibration_touch_masks is not None
            and calibration_touch_masks[touch_input_index] & (1 << pin)
        ):
            calibration_max_deltas[channel] = max(
                calibration_max_deltas[channel],
                touch_delta,
            )
        # Check for RS-485 message
        service_uart()
        if not reading_enabled:
            break


def main():
    # Imports done here to allow for unit tests on computers
    from digitalio import DigitalInOut, Direction, Pull
    from mpr121_custom import MPR121
    import board
    import busio
    import storage

    global rs485_direction
    global sequence_number
    global touch_inputs
    global sensor_values
    global uart
    global max_touch_deltas
    global filesystem_readonly

    led = DigitalInOut(board.LED)
    led.direction = Direction.OUTPUT

    filesystem_mode_switch = DigitalInOut(board.GP15)
    filesystem_mode_switch.direction = Direction.INPUT
    filesystem_mode_switch.pull = Pull.DOWN
    filesystem_readonly = filesystem_mode_switch.value
    storage.remount("/", readonly=filesystem_readonly)
    max_touch_deltas[:] = load_touch_deltas()

    rs485_direction = DigitalInOut(board.GP2)
    rs485_direction.direction = Direction.OUTPUT
    rs485_direction.value = not RS485_TX_ENABLE_LEVEL

    i2c = busio.I2C(board.GP5, board.GP4)
    mpr121_a = MPR121(i2c, 0x5A)  # Default address, no modifications to MPR121 breakout board
    mpr121_b = MPR121(i2c, 0x5B)  # Cut trace between ADDR and GND, connect ADDR to 3.3V

    touch_inputs = (mpr121_a, mpr121_b)

    uart = busio.UART(
        tx=board.GP0,
        rx=board.GP1,
        baudrate=UART_BAUDRATE,
        timeout=0,
    )

    # Requests: A5 command board_id crc8(command, board_id)
    # Calibration commands start at neutral and save after each spot is touched.
    # Response: A5 81 board_id sensor_count sequence payload... crc8(body) 5A
    # Acknowledgement: A5 82 command board_id status crc8(body) 5A
    # The payload packs two values per byte, low nibble first. Sensors 0..11
    # are MPR121 A; sensors 12..23 are MPR121 B. Only the host polls; nodes
    # never transmit spontaneously, which prevents collisions on the RS-485 bus.
    sequence_number = 0
    sensor_values = [0] * SENSOR_COUNT

    # Flash the LED to signal the board is ready
    led.value = True
    time.sleep(0.5)
    led.value = False

    while True:
        handle_loop()


if __name__ == "__main__":
    main()
