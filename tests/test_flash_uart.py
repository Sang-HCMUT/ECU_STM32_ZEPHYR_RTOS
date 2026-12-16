"""
Host tests for flash_uart.py: Zephyr image lookup and flash address
(no programmer or board needed).
"""
import io
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import flash_uart  # noqa: E402


def make_zephyr_build(root: Path, config: str | None, image: bytes = b"\x00" * 64) -> Path:
    zdir = root / "zephyr"
    zdir.mkdir(parents=True)
    (zdir / "zephyr.bin").write_bytes(image)
    if config is not None:
        (zdir / ".config").write_text(config, encoding="utf-8")
    return root


class ZephyrImageTest(unittest.TestCase):
    def test_address_from_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            build = make_zephyr_build(Path(tmp), "CONFIG_FLASH_BASE_ADDRESS=0x8000000\n"
                                                 "CONFIG_FLASH_LOAD_OFFSET=0x0\n")
            app_bin, addr = flash_uart.find_zephyr_binary(build)
            self.assertEqual(app_bin, build / "zephyr" / "zephyr.bin")
            self.assertEqual(addr, 0x08000000)

    def test_load_offset_is_added(self):
        # e.g. an image linked behind a bootloader partition
        with tempfile.TemporaryDirectory() as tmp:
            build = make_zephyr_build(Path(tmp), "CONFIG_FLASH_BASE_ADDRESS=0x8000000\n"
                                                 "CONFIG_FLASH_LOAD_OFFSET=0x4000\n")
            _, addr = flash_uart.find_zephyr_binary(build)
            self.assertEqual(addr, 0x08004000)

    def test_missing_config_defaults_to_flash_start(self):
        with tempfile.TemporaryDirectory() as tmp:
            build = make_zephyr_build(Path(tmp), None)
            with redirect_stdout(io.StringIO()):
                _, addr = flash_uart.find_zephyr_binary(build)
            self.assertEqual(addr, 0x08000000)

    def test_missing_image(self):
        with tempfile.TemporaryDirectory() as tmp:
            app_bin, _ = flash_uart.find_zephyr_binary(Path(tmp))
            self.assertIsNone(app_bin)

    def test_default_build_dir_per_node(self):
        self.assertEqual(flash_uart.zephyr_build_dir("ABS", None),
                         flash_uart.ROOT_DIR / "build" / "abs")
        self.assertEqual(flash_uart.zephyr_build_dir("Airbag", None),
                         flash_uart.ROOT_DIR / "build" / "airbag")


class DryRunTest(unittest.TestCase):
    def test_uart_command_uses_bootloader_settings(self):
        out = io.StringIO()
        with redirect_stdout(out):
            rc = flash_uart.flash_uart("STM32_Programmer_CLI", Path("zephyr.bin"), "ABS",
                                       "COM4", 38400, 0x08004000, dry_run=True)
        self.assertEqual(rc, 0)
        line = [l for l in out.getvalue().splitlines() if l.startswith("[DRY-RUN]")][0]
        self.assertIn("port=COM4 br=38400 p=even", line)
        self.assertIn("-w zephyr.bin 0x08004000", line)


if __name__ == "__main__":
    unittest.main(verbosity=2)
