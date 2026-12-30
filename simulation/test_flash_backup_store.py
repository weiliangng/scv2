"""Deduplicate complete snapshots, including calibration, without losing recovery data."""
import importlib.util
from contextlib import closing
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest

spec = importlib.util.spec_from_file_location('store', Path(__file__).resolve().parents[1] / 'tools/flash_backup_store.py')
store = importlib.util.module_from_spec(spec)
spec.loader.exec_module(store)


class BackupStoreTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def add(self, name, flash=None):
        run = self.root / name
        run.mkdir()
        backup, image = run / 'before-full-flash.bin', run / 'programmed.bin'
        backup.write_bytes(flash if flash is not None else b'\xff' * 131072)
        image.write_bytes(b'firmware')
        result = store.register(self.root, run, backup, image, consume=True)
        self.assertFalse(backup.exists())
        self.assertFalse(image.exists())
        self.assertEqual(json.loads((run / 'programming.json').read_text()), result)
        return result

    def test_identical_boards_share_contents_but_keep_each_run(self):
        first, second = self.add('a'), self.add('b')
        self.assertEqual(first['full_flash'], second['full_flash'])
        self.assertEqual(len(list((self.root / 'objects').glob('*.bin'))), 2)
        with closing(sqlite3.connect(self.root / 'index.sqlite3')) as db:
            self.assertEqual(db.execute('SELECT count(*) FROM runs').fetchone()[0], 2)

    def test_changed_calibration_never_reuses_stale_full_backup(self):
        first = self.add('a')
        changed = bytearray(b'\xff' * 131072)
        changed[0x1e000] = 0
        second = self.add('b', bytes(changed))
        self.assertNotEqual(first['full_flash'], second['full_flash'])
        self.assertEqual(first['candidate'], second['candidate'])

    def test_corrupt_object_is_rejected_and_input_is_preserved(self):
        first = self.add('a')
        (self.root / first['full_flash']['path']).write_bytes(b'corrupt')
        run = self.root / 'b'
        run.mkdir()
        backup, image = run / 'before-full-flash.bin', run / 'programmed.bin'
        backup.write_bytes(b'\xff' * 131072)
        image.write_bytes(b'firmware')
        with self.assertRaisesRegex(ValueError, 'corrupt'):
            store.register(self.root, run, backup, image, consume=True)
        self.assertEqual(backup.stat().st_size, 131072)


if __name__ == '__main__':
    unittest.main()
