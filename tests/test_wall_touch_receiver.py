import os
import unittest
from unittest.mock import Mock, patch

from touch_wall import wall_touch_receiver as receiver


class FakeSerial:
    def __init__(self, incoming=b"", write_result=None):
        self.incoming = bytearray(incoming)
        self.writes = []
        self.write_result = write_result

    def read(self, size=1):
        chunk = self.incoming[:size]
        del self.incoming[:size]
        return bytes(chunk)

    def write(self, data):
        self.writes.append(data)
        if self.write_result is not None:
            return self.write_result
        return len(data)


def state_frame(
    board_id,
    sequence,
    payload,
    *,
    checksum=None,
    end=receiver.EOF_MARKER,
):
    body = bytes(
        (
            receiver.STATE_COMMAND,
            board_id,
            receiver.expected_sensor_count(board_id),
            sequence,
        )
    ) + payload
    if checksum is None:
        checksum = receiver.crc8(body)
    return bytes((receiver.SOF,)) + body + bytes((checksum, end))


def ack_frame(command, board_id, status=receiver.ACK_SUCCESS, checksum=None):
    body = bytes((receiver.ACK_COMMAND, command, board_id, status))
    if checksum is None:
        checksum = receiver.crc8(body)
    return bytes((receiver.SOF,)) + body + bytes((checksum, receiver.EOF_MARKER))


class ReceiverTests(unittest.TestCase):
    def test_parser_uses_environment_defaults_and_cli_overrides(self):
        config = {
            "TOUCH_WALL_PORT": "/dev/ttyUSB1",
            "TOUCH_WALL_BAUDRATE": "115200",
            "TOUCH_WALL_OSC_HOST": "192.168.1.10",
            "TOUCH_WALL_OSC_PORT": "9001",
            "TOUCH_WALL_RESPONSE_TIMEOUT": "0.5",
            "TOUCH_WALL_SEND_OSC": "false",
        }
        with patch.dict(os.environ, config):
            args = receiver.build_parser().parse_args([])
            self.assertEqual(args.port, "/dev/ttyUSB1")
            self.assertEqual(args.baudrate, 115200)
            self.assertEqual(args.osc_host, "192.168.1.10")
            self.assertEqual(args.osc_port, 9001)
            self.assertEqual(args.response_timeout, 0.5)
            self.assertFalse(args.send_osc)

            args = receiver.build_parser().parse_args(
                [
                    "--port",
                    "/dev/ttyUSB2",
                    "--osc-port",
                    "9002",
                    "--send-osc",
                    "yes",
                ]
            )
            self.assertEqual(args.port, "/dev/ttyUSB2")
            self.assertEqual(args.osc_port, 9002)
            self.assertTrue(args.send_osc)

    def test_parser_defaults_osc_sending(self):
        with patch.dict(os.environ, {}, clear=True):
            args = receiver.build_parser().parse_args([])
        self.assertTrue(args.send_osc)

    def test_parser_rejects_invalid_send_osc_value(self):
        with self.assertRaises(SystemExit):
            receiver.build_parser().parse_args(["--send-osc", "sometimes"])

    def test_parser_accepts_control_command_targets(self):
        args = receiver.build_parser().parse_args(
            [
                "--command",
                "stop",
                "--board-id",
                "2",
                "--board-id",
                "3",
            ]
        )
        self.assertEqual(args.command, "stop")
        self.assertEqual(args.board_ids, [2, 3])
        self.assertFalse(args.all_boards)

        args = receiver.build_parser().parse_args(
            ["--command", "reset", "--all-boards"]
        )
        self.assertEqual(args.command, "reset")
        self.assertTrue(args.all_boards)

        args = receiver.build_parser().parse_args(
            ["--command", "calibrate-start", "--board-id", "5"]
        )
        self.assertEqual(args.command, "calibrate-start")
        self.assertEqual(args.board_ids, [5])

    def test_main_sends_control_command_instead_of_starting_poll_loop(self):
        with (
            patch.object(receiver, "load_dotenv"),
            patch.object(receiver, "run_control_command", return_value=True) as run_command,
            patch.object(receiver, "run") as run,
            patch(
                "sys.argv",
                [
                    "wall_touch_receiver.py",
                    "--port",
                    "/dev/ttyUSB0",
                    "--command",
                    "stop",
                    "--board-id",
                    "4",
                    "--board-id",
                    "5",
                ],
            ),
        ):
            receiver.main()

        run_command.assert_called_once_with(
            "/dev/ttyUSB0",
            receiver.STOP_READING_COMMAND,
            [4, 5],
            0.25,
        )
        run.assert_not_called()

    def test_run_polls_every_board_without_sending_osc_when_disabled(self):
        osc_client = Mock()
        osc_client.__enter__ = Mock(return_value=osc_client)
        osc_client.__exit__ = Mock(return_value=None)
        port = Mock()
        port.__enter__ = Mock(return_value=port)
        port.__exit__ = Mock(return_value=None)

        with (
            patch.object(receiver, "SimpleUDPClient", return_value=osc_client),
            patch.object(receiver.serial, "Serial", return_value=port),
            patch.object(receiver, "BOARD_COUNT", 2),
            patch.object(
                receiver,
                "poll_board",
                side_effect=[(1, [15] * 24), (1, [15] * 24), KeyboardInterrupt],
            ) as poll_board,
        ):
            with self.assertRaises(KeyboardInterrupt):
                receiver.run("/dev/ttyUSB0", "127.0.0.1", 9000, 0.1, False)

        self.assertEqual(
            [call.args[1] for call in poll_board.call_args_list],
            [0, 1, 0],
        )
        osc_client.send_message.assert_not_called()

    def test_crc_and_poll_request(self):
        self.assertEqual(receiver.crc8(b"123456789"), 0xF4)
        self.assertEqual(
            receiver.pack_poll_request(5),
            bytes((receiver.SOF, receiver.POLL_COMMAND, 5, receiver.crc8((1, 5)))),
        )

    def test_pack_command_request_and_rejects_invalid_target_or_command(self):
        self.assertEqual(
            receiver.pack_command_request(receiver.RESET_BASELINE_COMMAND, 5),
            bytes(
                (
                    receiver.SOF,
                    receiver.RESET_BASELINE_COMMAND,
                    5,
                    receiver.crc8((receiver.RESET_BASELINE_COMMAND, 5)),
                )
            ),
        )
        with self.assertRaises(ValueError):
            receiver.pack_command_request(receiver.POLL_COMMAND, 5)
        with self.assertRaises(ValueError):
            receiver.pack_command_request(receiver.STOP_READING_COMMAND, 24)
        self.assertEqual(
            receiver.pack_command_request(receiver.CALIBRATION_START_COMMAND, 5),
            bytes(
                (
                    receiver.SOF,
                    receiver.CALIBRATION_START_COMMAND,
                    5,
                    receiver.crc8((receiver.CALIBRATION_START_COMMAND, 5)),
                )
            ),
        )

    def test_reads_matching_ack_after_noise_and_wrong_board(self):
        command = receiver.STOP_READING_COMMAND
        port = FakeSerial(
            b"\x00"
            + ack_frame(command, 4)
            + ack_frame(command, 3, checksum=0)
            + ack_frame(command, 3)
        )

        self.assertTrue(receiver.read_command_ack(port, 3, command, 0.1))

    def test_reads_command_failure_ack(self):
        port = FakeSerial(
            ack_frame(
                receiver.RESET_BASELINE_COMMAND,
                3,
                receiver.ACK_FAILURE,
            )
        )

        self.assertFalse(
            receiver.read_command_ack(
                port,
                3,
                receiver.RESET_BASELINE_COMMAND,
                0.1,
            )
        )

    def test_send_board_command_writes_and_waits_for_ack(self):
        command = receiver.RESET_BASELINE_COMMAND
        port = FakeSerial(ack_frame(command, 2))

        self.assertTrue(receiver.send_board_command(port, 2, command, 0.1))
        self.assertEqual(
            port.writes,
            [receiver.pack_command_request(command, 2)],
        )

    def test_send_board_command_raises_when_acknowledgement_times_out(self):
        port = FakeSerial()

        with self.assertRaises(TimeoutError):
            receiver.send_board_command(
                port,
                2,
                receiver.STOP_READING_COMMAND,
                0,
            )

    def test_expected_counts_and_global_offsets(self):
        self.assertEqual(receiver.expected_sensor_count(0), 24)
        self.assertEqual(receiver.expected_sensor_count(22), 24)
        self.assertEqual(receiver.expected_sensor_count(5), 8)
        self.assertEqual(receiver.first_global_sensor(0), 0)
        self.assertEqual(receiver.first_global_sensor(4), 96)
        self.assertEqual(receiver.first_global_sensor(5), 120)
        self.assertEqual(receiver.first_global_sensor(6), 128)
        self.assertEqual(receiver.first_global_sensor(22), 512)
        self.assertEqual(receiver.first_global_sensor(23), 536)
        self.assertEqual(receiver.TOTAL_SENSOR_COUNT, 560)
        with self.assertRaises(ValueError):
            receiver.expected_sensor_count(24)

    def test_unpack_payload_uses_lsb_first_order(self):
        self.assertEqual(
            receiver.unpack_state_payload(bytes((0xF1, 0xA3, 0x75)), 6),
            [1, 15, 3, 10, 5, 7],
        )

    def test_reads_response_after_noise_and_invalid_frame(self):
        payload = bytes((0x21, 0x43, 0x65, 0x87, 0xA9, 0xCB) * 2)
        invalid = state_frame(3, 10, payload, checksum=0)
        valid = state_frame(3, 11, payload)
        port = FakeSerial(b"\x00" + invalid + valid)

        self.assertEqual(
            receiver.read_state_response(port, 3, 0.1),
            (11, receiver.unpack_state_payload(payload, 24)),
        )

    def test_reads_response_for_short_board(self):
        payload = bytes((0xF1,)) * 4
        port = FakeSerial(state_frame(5, 4, payload))

        self.assertEqual(
            receiver.read_state_response(port, 5, 0.1),
            (4, [1, 15] * 4),
        )

    def test_rejects_wrong_board_and_bad_terminator(self):
        payload = bytes(12)
        wrong_board = state_frame(4, 1, payload)
        bad_terminator = state_frame(3, 2, payload, end=0)
        port = FakeSerial(wrong_board + bad_terminator)

        self.assertIsNone(receiver.read_state_response(port, 3, 0.001))

    def test_poll_board_writes_request_and_returns_response(self):
        payload = bytes(12)
        port = FakeSerial(state_frame(2, 7, payload))

        self.assertEqual(receiver.poll_board(port, 2, 0.1), (7, [0] * 24))
        self.assertEqual(port.writes, [receiver.pack_poll_request(2)])

    def test_poll_board_reports_incomplete_write(self):
        port = FakeSerial(write_result=1)

        with self.assertRaises(IOError):
            receiver.poll_board(port, 0, 0.1)

    def test_wall_state_initializes_board_and_reports_only_changes(self):
        wall = receiver.WallState()
        self.assertEqual(
            wall.update_board(5, [0] * 8),
            [(index, 0) for index in range(120, 128)],
        )
        self.assertEqual(wall.update_board(5, [0] * 8), [])

        local_values = [0] * 24
        local_values[0] = 12
        changes = wall.update_board(22, local_values)
        self.assertEqual(changes[0], (512, 12))
        self.assertEqual(changes[1:], [(index, 0) for index in range(513, 536)])
        self.assertEqual(wall.states[512], 12)
        wall.update_board(23, [0] * 24)
        with self.assertRaises(ValueError):
            wall.update_board(24, [0] * 24)

    def test_wall_state_rejects_out_of_range_normalized_values(self):
        wall = receiver.WallState()
        with self.assertRaises(ValueError):
            wall.update_board(0, [16] + [0] * 23)


if __name__ == "__main__":
    unittest.main()
