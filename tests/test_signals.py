"""Compare portable production DSP with NumPy. The transform uses a host DFT."""
import ctypes
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

import numpy as np


class Signals(unittest.TestCase):
    def test_windows(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            lib = Path(os.getenv("COVERAGE_DIR", tmp)) / ("dsp.dll" if os.name == "nt" else "dsp.so")
            flags = ["-fanalyzer", "--coverage"] if os.getenv("COVERAGE_DIR") else []
            if os.getenv("HOST_SANITIZE"):
                flags += ["-fsanitize=undefined", "-fno-sanitize-recover=all"]
            subprocess.run(["gcc", *flags, "-std=c11", "-O2", "-shared", "-fPIC", "-Wall", "-Werror",
                            "-Itests/reference", "-Ifirmware", "firmware/vibration_dsp.c",
                            "tests/reference/rms.c", "-lm", "-o", str(lib)], check=True, cwd=root)
            dsp = ctypes.CDLL(str(lib))
            axis = np.ctypeslib.ndpointer(dtype=np.int16, ndim=1, flags="C_CONTIGUOUS")
            dsp.vibration_peak.argtypes = [axis, axis, axis, ctypes.c_float]
            dsp.measured_rms.argtypes = [axis, axis, axis]
            dsp.vibration_peak.restype = dsp.measured_rms.restype = ctypes.c_float
            self.assertTrue(dsp.vibration_init())
            try:
                self.compare_windows(dsp)
            finally:
                if os.name == "nt":
                    import _ctypes
                    _ctypes.FreeLibrary(dsp._handle)

    def compare_windows(self, dsp):
        i = np.arange(256)
        hann = np.hanning(257)[:-1]
        noise = np.random.default_rng(67).normal(0, 40, 256)
        def tone(bin_number, amplitude=300):
            return amplitude * np.sin(2*np.pi * bin_number * i / 256 + 0.37)
        for fs in (200, 204.1):
            for name, x, y, z in (
                ("quiet", 0*i, 0*i, 0*i), ("constant", 128+0*i, -80+0*i, 0*i),
                ("sine", tone(18), 0*i, 0*i), ("dc", 400+tone(18), 0*i, 0*i),
                ("multiple axes", tone(18), tone(42, 650), tone(18, 150)),
                ("noise", noise, 0*i, 0*i), ("weak", tone(10, 2), 0*i, 0*i),
                ("saturated", np.clip(tone(20, 2000), -1024, 1023), 0*i, 0*i),
                ("near Nyquist", tone(126), 0*i, 0*i), ("Nyquist", (-1)**i*300, 0*i, 0*i),
                ("alias", tone(160), 0*i, 0*i), ("off bin", tone(23.38), 0*i, 0*i)):
                with self.subTest(window=name, sample_rate=fs):
                    axes = np.rint([x,y,z]).astype(np.int16)
                    ac = axes - axes.mean(axis=1, keepdims=True)
                    reference = np.sqrt(np.mean(np.sum(ac**2, axis=0)))
                    power = np.sum(abs(np.fft.rfft(ac * hann))**2, axis=0)
                    power[1:-1] *= 2
                    peak = 1 + np.argmax(power[1:]) if power[1:].any() else 0
                    self.assertAlmostEqual(dsp.measured_rms(*axes), reference, delta=0.002)
                    self.assertAlmostEqual(dsp.vibration_peak(*axes, fs), peak*fs/256, places=4)

