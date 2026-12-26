"""Synthetic fixtures for gimbal acquisition and replay, without hardware."""
import csv
import json
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np

from tools.gimbal_log import SHORT, SYSI, export_replay, load_log


class GimbalLogTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.hdr = self.root/"header.bin"
        self.buf = self.root/"samples.bin"
        self.path = self.root/"samples.csv"
        self.out = self.root/"replay.csv"

    def write_csv(self, columns, rows):
        with self.path.open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(columns)
            writer.writerows(rows)

    def axis_rows(self):
        # Alternating numerical changes with no motor receive flag.
        return [[i, .001 if i else .00002, i*.001, .2 + i*.001, 1., 4. if i == 4 else .1,
                 3. if i == 4 else .1, (i//2)*.1] for i in range(12)]

    def sysi_rows(self, pitch=True):
        rows = []
        with self.buf.open("wb") as file:
            for i in range(12):
                stage = 1 + i//3
                new = int(i > 0)
                cmd = 2500 if i == 2 else 100
                rate = 100*(2*i+1)*(-1 if pitch else 1)
                flags = stage | (1 << 4) | (new << 5) | (1 << 6)
                file.write(struct.pack("<H6h2H2B", 1000 if i else 25, 20, cmd, 90, i*i,
                                       rate, 0, 31000, flags, 22, 20))
                rows.append([i, i*.001, .001 if i else 0., stage, 1, new, 1, .002,
                             cmd/1000, .09, i*i/10000, rate/1000, 0., 31000, 22, 20])
        self.hdr.write_bytes(struct.pack("<9I4f5I", 0x53595349, 1, int(pitch), 5, 0, 12, 12,
                                         20, 0, .125, -.25, 2.5, .5, 11, 12, 0, 1000, 1000))
        return rows

    def test_axis_units_clamping_and_value_changes_do_not_invent_frames(self):
        self.write_csv(SHORT, self.axis_rows())
        pitch = load_log(self.path, "pitch")
        self.assertEqual(pitch.unit, "A")
        self.assertEqual(pitch.command[4], 3.)
        self.assertEqual(pitch.quality["clipped_count"], 1)
        self.assertEqual(pitch.quality["feedback_changes_even"], 5)
        self.assertTrue(pitch.quality["two_tick_hold_suspected"])
        self.assertIsNone(pitch.fb_new)
        self.assertIsNone(pitch.stage)
        self.assertIsNone(pitch.reference_rad)
        json.dumps(pitch.quality, allow_nan=False)
        export_replay(pitch, self.out)
        with self.out.open() as file:
            rows = list(csv.DictReader(file))
        self.assertEqual([r["feedback_changed"] for r in rows[:3]], ["", "0", "1"])
        for field in ("reference_rad", "fb_new", "stage"):
            self.assertEqual(rows[2][field], "")
        self.assertEqual(rows[4]["clipped"], "1")
        self.assertEqual(rows[4]["unit"], "A")
        with self.assertRaises(FileExistsError):
            export_replay(pitch, self.path)
        with self.assertRaises(ValueError):
            load_log(self.path, "yaw")
        raw = self.axis_rows()
        raw[4][5:7] = [-10., -8.]
        self.write_csv(SHORT, raw)
        yaw = load_log(self.path, "yaw")
        self.assertEqual(yaw.unit, "Nm")
        self.assertEqual(yaw.command[4], -8.)

    def test_csv_buffer_and_frame_flags(self):
        self.write_csv(SYSI, self.sysi_rows())
        a = load_log(self.buf, "pitch", header=self.hdr)
        b = load_log(self.path, "pitch", header=self.hdr)
        c = load_log(self.path, "pitch", start_angle_rad=-.25, torque_limit_nm=2.5)
        self.assertEqual(a.quality["signal_sha256"], b.quality["signal_sha256"])
        self.assertEqual(a.quality["signal_sha256"], c.quality["signal_sha256"])
        self.assertNotEqual(a.quality["sha256"], b.quality["sha256"])
        self.assertEqual(a.unit, "Nm")
        self.assertEqual(a.command[2], -2.5)
        self.assertEqual(a.feedback[2], -.09)
        self.assertEqual(a.velocity_rad_s[2], .5)
        self.assertAlmostEqual(a.angle_rad[2], -.25+.0004)
        self.assertAlmostEqual(a.reference_rad[2], -.25+.002)
        self.assertEqual(a.quality["fb_new_count"], 11)
        self.assertEqual(a.quality["feedback_changes"], 0)
        self.assertAlmostEqual(a.t_s[-1], .011)
        for field in ("stage", "clipped", "fb_new", "reference_rad"):
            np.testing.assert_array_equal(getattr(a, field), getattr(b, field))
        export_replay(a, self.out)
        with self.out.open() as file:
            rows = list(csv.DictReader(file))
        self.assertEqual((rows[4]["fb_new"], rows[4]["feedback_changed"]), ("1", "0"))
        self.assertEqual([r["stage"] for r in rows[2:4]], ["1", "2"])

    def test_yaw_reference_and_measurement_use_same_frame(self):
        self.write_csv(SYSI, self.sysi_rows(pitch=False))
        absolute = load_log(self.buf, "yaw", header=self.hdr)
        relative = load_log(self.path, "yaw", torque_limit_nm=2.5)
        self.assertEqual(absolute.command[2], 2.5)
        self.assertEqual(absolute.angle_rad[0], .125)
        self.assertEqual(relative.quality["angle_frame"], "relative_to_start")
        self.assertEqual(relative.angle_rad[0], 0.)
        np.testing.assert_allclose(relative.reference_rad-relative.angle_rad,
                                   absolute.reference_rad-absolute.angle_rad, atol=1e-14)

    def test_reject_bad_times_invalid_flags_and_nonfinite_values(self):
        for column, value in ((0, 7), (1, .02), (2, .002), (4, float("inf")), (7, float("nan"))):
            rows = self.axis_rows()
            rows[3][column] = value
            self.write_csv(SHORT, rows)
            with self.subTest(column=column), self.assertRaises(ValueError):
                load_log(self.path, "pitch")
        for column, value in ((3, 0), (4, 0), (5, 2), (6, 3), (8, 2.51), (9, .0001), (13, -1)):
            rows = self.sysi_rows()
            rows[4][column] = value
            self.write_csv(SYSI, rows)
            with self.subTest(column=column), self.assertRaises(ValueError):
                load_log(self.path, "pitch", header=self.hdr)

    def test_missing_capture_metadata_and_wrong_axis(self):
        self.write_csv(SYSI, self.sysi_rows())
        for options in ({}, {"torque_limit_nm": 2.5}, {"start_angle_rad": -.25},
                        {"header": self.hdr, "start_angle_rad": 0.}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                load_log(self.path, "pitch", **options)
        with self.assertRaises(ValueError):
            load_log(self.buf, "pitch")
        with self.assertRaises(ValueError):
            load_log(self.buf, "yaw", header=self.hdr)
        with self.assertRaisesRegex(ValueError, "gyro sign"):
            load_log(self.path, "yaw", torque_limit_nm=2.5)

    def test_header_consistency_and_record_size(self):
        self.sysi_rows()
        header = self.hdr.read_bytes()
        for index, value in ((0, 42), (1, 2), (3, 6), (4, 1), (5, 10), (6, 9), (7, 24),
                             (13, 10), (14, 0), (15, 1), (16, 2000), (17, 900)):
            damaged = bytearray(header)
            struct.pack_into("<I", damaged, 4*index, value)
            self.hdr.write_bytes(damaged)
            with self.subTest(field=index), self.assertRaises(ValueError):
                load_log(self.buf, "pitch", header=self.hdr)
        self.hdr.write_bytes(header)
        payload = self.buf.read_bytes()
        for invalid in (payload[:-1], payload+b"\0", payload[:17]+b"\x80"+payload[18:]):
            self.buf.write_bytes(invalid)
            with self.assertRaises(ValueError):
                load_log(self.buf, "pitch", header=self.hdr)


if __name__ == "__main__":
    unittest.main()
