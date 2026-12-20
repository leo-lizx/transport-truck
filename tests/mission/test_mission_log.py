"""使用 C 五站仿真导出的日志，离线验证读数与坐标，测试不连接下载器。"""
import os
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import read_mission_log as reader


class LogTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # 用本次 C 仿真独立打印的用时做对照，调仓角后总时长也会变化。
        with tempfile.TemporaryDirectory() as work:
            path = Path(work) / "simulation.bin"
            env = dict(os.environ, TEMP=work, TMP=work, MISSION_TEST_LOG_BIN=str(path))
            result = subprocess.run([str(Path(__file__).with_name("run_host_tests.bat").resolve())],
                                    env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            if result.returncode:
                raise RuntimeError(result.stdout.decode(errors="replace"))
            cls.expected_ms = int(re.search(rb"race with five camera corrections: (\d+) ms", result.stdout)[1])
            cls.data = path.read_bytes()

    def test_run(self):
        log = reader.decode(self.data)
        self.assertEqual((log.run_ms, log.cross_done, log.skipped), (self.expected_ms, 5, 0))
        self.assertEqual(log.bend[0].y_dmm + log.bar_dmm, 0)
        self.assertTrue(0 < log.bend_count < 120)
        for i, station in enumerate(log.stations):
            dx, dy = reader.error_mm(station.first, field=True)
            self.assertAlmostEqual(dx, -8 if i == 4 else (2.9 if i % 2 else -2.9), delta=.1)
            self.assertAlmostEqual(dy, 14 if i == 4 else -11.64, delta=.1)
            mx, my = reader.delta_mm(station.first.pose, station.pump.pose)
            fx, fy = reader.error_mm(station.pump, field=True)
            self.assertAlmostEqual(mx + fx, dx, delta=.25)
            self.assertAlmostEqual(my + fy, dy, delta=.25)
            self.assertTrue(station.starts and not station.dropped)
        # 车体与场地坐标不同。修改航向以确保没有写死第 5 站的角度。
        first = log.stations[4].first
        self.assertAlmostEqual(reader.error_mm(first, field=False)[0], 8.00, delta=.1)
        first.pose.yaw_cd += 9000
        self.assertEqual(reader.error_mm(first, field=True), (14, 8))

    def test_validation(self):
        for data in (self.data[:-1], self.data + b"x", bytes(9248)):
            with self.assertRaises(ValueError):
                reader.decode(data)
        for offset, value in [(4, 2), (16, 1), (20, 121), (70, 41)]:
            data = bytearray(self.data)
            data[offset] = value
            with self.assertRaises(ValueError):
                reader.decode(data)

    def test_swd_frozen_only(self):
        def read(address, n):
            self.assertEqual(address, 0x2000134C)
            return self.data[:n]

        self.assertEqual(reader.snapshot(read, 0x2000134C), self.data)
        changed = bytearray(self.data[:32])
        changed[8] ^= 1
        with self.assertRaises(ValueError):
            reader.snapshot(lambda a, n: changed if n == 32 else self.data, 0x2000134C)
        changed[16] = 1
        with self.assertRaises(ValueError):
            reader.snapshot(lambda a, n: changed, 0x2000134C)

    def test_map_and_export(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "RT106X.map"
            line = "g_mission_log           0x2000'134c  0x2420  Data  Gb  mission_log.o [1]\n"
            path.write_text(line)
            self.assertEqual(reader.log_address(path), 0x2000134C)
            for text in ("", line * 2, line.replace("2000", "1000"), line.replace("2420", "0100")):
                path.write_text(text)
                with self.assertRaises(ValueError):
                    reader.log_address(path)
            out = Path(tmp) / "run"
            reader.export(self.data, out)
            self.assertEqual((out / "log.bin").read_bytes(), self.data)
            for name in ("stations", "events", "moves", "bend"):
                self.assertGreater(len((out / (name + ".csv")).read_text(encoding="utf-8-sig").splitlines()), 5)
            with self.assertRaises(FileExistsError):
                reader.export(self.data, out)

    def test_pump_after_lost_frame(self):
        log = reader.decode(self.data)
        s = log.stations[0]
        s.pump.area_div8 = 0
        row = reader.summary(s, log)
        self.assertEqual(row["开泵_ms"], s.pump.pose.ms)
        self.assertIsNone(row["开泵残差X_mm"])
        self.assertIsNone(row["核对差Y_mm"])
        self.assertIn("开泵时无有效视觉帧", row["备注"])

    def test_fault_missing_anchor(self):
        log = reader.decode(self.data)
        log.status = 3
        s = log.stations[4]
        s.events = reader.MISSED | reader.SKIP
        s.count = 0
        log.skipped = 1
        self.assertIsNone(reader.summary(s, log)["首帧场地X_mm"])
        self.assertIn("跳站", reader.summary(s, log)["备注"])
        self.assertIn("漏线", reader.summary(s, log)["备注"])
        self.assertIn("故障", reader.summary(s, log)["备注"])


if __name__ == "__main__":
    unittest.main()
