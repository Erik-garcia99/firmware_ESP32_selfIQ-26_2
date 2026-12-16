"""Exercise the real partition migration with durable/faultable host NVS."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CalibrationStorageTests(unittest.TestCase):
    def test_migration_isolation_and_recovery(self):
        with tempfile.TemporaryDirectory(dir="/tmp/opencode") as directory:
            binary = str(Path(directory) / "storage")
            command = [
                os.environ.get("CC", "gcc"), "-std=c11", "-Wall", "-Wextra",
                "-Werror", "-O1", "-g", "-fsanitize=address,undefined",
                "-fno-omit-frame-pointer", "-I", str(ROOT / "main"),
                "-I", str(ROOT / "test/stubs"),
                str(ROOT / "test/storage_runtime.c"), "-o", binary,
            ]
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([binary], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("PASS: calibration partition", result.stdout)

    def test_partitions_preserve_existing_offsets(self):
        partitions = {}
        for line in (ROOT / "partitions.csv").read_text().splitlines():
            if not line.strip() or line.startswith("#"):
                continue
            name, _, _, offset, size, *_ = [s.strip() for s in line.split(",")]
            partitions[name] = (int(offset, 0), int(size, 0))
        self.assertEqual(partitions["nvs"], (0x9000, 0x6000))
        self.assertEqual(partitions["factory"], (0x10000, 0x177000))
        self.assertEqual(partitions["nvs_mqtt"], (0x200000, 0x10000))
        self.assertEqual(partitions["nvs_cal"], (0x210000, 0x80000))
        previous_end = 0
        for offset, size in sorted(partitions.values()):
            self.assertGreaterEqual(offset, previous_end)
            previous_end = offset + size
        self.assertLessEqual(previous_end, 4 * 1024 * 1024)


if __name__ == "__main__":
    unittest.main()
