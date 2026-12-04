"""Run the real ROI/history/calibration stores against durable, faultable NVS."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class RoiRetentionTests(unittest.TestCase):
    def test_rotation_migration_failures_and_bounded_storage(self):
        with tempfile.TemporaryDirectory(dir='/tmp/opencode') as directory:
            temp = Path(directory)
            headers = {
                'freertos/FreeRTOS.h': '''
#pragma once
#define pdTRUE 1
#define portMAX_DELAY 0xffffffffU
#define pdMS_TO_TICKS(ms) (ms)
''',
                'freertos/semphr.h': '''
#pragma once
typedef void *SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateMutex(void);
int xSemaphoreTake(SemaphoreHandle_t, unsigned);
int xSemaphoreGive(SemaphoreHandle_t);
''',
            }
            for name, text in headers.items():
                path = temp / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text)
            command = [
                os.environ.get('CC', 'gcc'), '-std=c11', '-O1', '-g',
                '-D_POSIX_C_SOURCE=200809L', '-Wall', '-Wextra', '-Werror',
                '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                '-I', str(ROOT / 'main'), '-I', str(temp),
                '-I', str(ROOT / 'test/stubs'),
                str(ROOT / 'test/roi_retention_runtime.c'),
                str(ROOT / 'main/modules/roi/roi_core.c'),
                str(ROOT / 'main/modules/roi/roi_store.c'),
                str(ROOT / 'main/modules/roi/roi_history.c'),
                str(ROOT / 'main/modules/calibration/calibration_core.c'),
                str(ROOT / 'main/modules/calibration/calibration_store.c'),
                '-lm', '-o', str(temp / 'retention'),
            ]
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([str(temp / 'retention')], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn('PASS: ROI retention', result.stdout)


if __name__ == '__main__':
    unittest.main()
