import tempfile
import unittest
from pathlib import Path

from dataloader.ros2_bag_loader import Ros2BagLoader


class LoaderTests(unittest.TestCase):
    def test_missing_bag_does_not_create_database(self):
        with tempfile.TemporaryDirectory() as directory:
            sequence = Path(directory) / "missing"
            sequence.mkdir()
            with self.assertRaises(FileNotFoundError):
                Ros2BagLoader(directory, ["missing"])
            self.assertFalse((sequence / "missing.db3").exists())


if __name__ == "__main__":
    unittest.main()
