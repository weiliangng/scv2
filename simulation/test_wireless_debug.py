import importlib.util
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
import wireless_debug as guard
TOOLS=Path('C:/ST/STM32CubeCLT_1.22.0/GNU-tools-for-STM32/bin')

@unittest.skipUnless((ROOT/'build/MinSizeRel/test.elf').exists() and TOOLS.exists(),'Build MinSizeRel and install CubeCLT first')
class FlashGuards(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='scv2-flash-guard-');self.addCleanup(self.temp.cleanup)
        self.old_root=guard.ROOT;guard.ROOT=Path(self.temp.name);self.addCleanup(setattr,guard,'ROOT',self.old_root)
        build=guard.ROOT/'build/MinSizeRel';build.mkdir(parents=True)
        shutil.copy2(ROOT/'build/MinSizeRel/test.elf',build/'test.elf');guard.prepare(TOOLS)
        self.run=next((build/'flash-backups').iterdir())
        (self.run/'chip.bin').write_bytes(struct.pack('<I',0x20036468))
        (self.run/'capacity.bin').write_bytes(struct.pack('<H',128))
        (self.run/'uid.bin').write_bytes(struct.pack('<3I',1,2,3))
        for prefix in ('before','after'):
            (self.run/(prefix+'-options-a.bin')).write_bytes(struct.pack('<5I',0xfbeff8aa,0xffffffff,0x7fffc000,0xffc0ffff,0xffc0ffff))
            (self.run/(prefix+'-options-b.bin')).write_bytes(struct.pack('<I',0xfffeff80))
        (self.run/'before-full-flash.bin').write_bytes(b'\xff'*guard.FLASH_SIZE)
    def readback(self):
        m=json.loads((self.run/'programming.json').read_text());data=bytearray(b'\xff'*guard.FLASH_SIZE)
        elf=Path(m['elf']).read_bytes()
        for s in m['sections']:
            start=s['address']-guard.FLASH_BASE;data[start:start+s['size']]=elf[s['offset']:s['offset']+s['size']]
        return data
    def test_good_flash_verification_and_dedup(self):
        guard.before(self.run);(self.run/'after-full-flash.bin').write_bytes(self.readback());guard.after(self.run)
        m=json.loads((self.run/'programming.json').read_text());self.assertTrue(m['programming_verified'])
        self.assertFalse((self.run/'after-full-flash.bin').exists());self.assertEqual(len(list((self.run.parent/'objects').glob('*.bin'))),2)
    def test_wrong_chip_capacity_and_boot_options_stop_before_backup(self):
        for file,data in (('chip.bin',struct.pack('<I',0x413)),('capacity.bin',struct.pack('<H',64)),
                          ('before-options-a.bin',struct.pack('<5I',0xffeff8aa,0,0,0,0))):
            path=self.run/file;original=path.read_bytes();path.write_bytes(data)
            with self.subTest(file=file),self.assertRaises(ValueError):guard.before(self.run)
            path.write_bytes(original)
        self.assertFalse((self.run.parent/'index.sqlite3').exists())
    def test_changed_image_or_truncated_backup_blocks_programming(self):
        path=self.run/'programmed.bin';original=path.read_bytes();path.write_bytes(b'x')
        with self.assertRaises(ValueError):guard.before(self.run)
        path.write_bytes(original);(self.run/'before-full-flash.bin').write_bytes(b'bad')
        with self.assertRaises(ValueError):guard.before(self.run)
    def test_application_reserved_page_and_option_mismatch_are_rejected(self):
        guard.before(self.run);good=self.readback();out=self.run/'after-full-flash.bin'
        for address in (0,guard.APP_SIZE):
            bad=bytearray(good);bad[address]^=1;out.write_bytes(bad)
            with self.subTest(address=address),self.assertRaises(ValueError):guard.after(self.run)
        out.write_bytes(good);(self.run/'after-options-b.bin').write_bytes(b'bad!')
        with self.assertRaises(ValueError):guard.after(self.run)
        self.assertTrue(out.exists())
    def test_elf_changed_after_preparation_is_rejected(self):
        elf=guard.ROOT/'build/MinSizeRel/test.elf';elf.write_bytes(elf.read_bytes()+b'changed')
        with self.assertRaises(ValueError):guard.before(self.run)
    def test_gdb_shell_failure_prevents_following_commands(self):
        (self.run/'chip.bin').write_bytes(struct.pack('<I',0x413))
        script=guard.ROOT/'abort.gdb'
        script.write_text('set logging file build/MinSizeRel/logging-smoke.txt\nset logging enabled on\n'
            'shell cmd.exe /d /c call build\\MinSizeRel\\wireless-flash-before.cmd\n'
            'if $_shell_exitcode != 0\n echo GUARD_BLOCKED\\n\n quit 17\nend\necho UNSAFE_CONTINUATION\\n\n')
        result=subprocess.run([str(TOOLS/'arm-none-eabi-gdb.exe'),'-q','-nx','--batch','-x',str(script)],
            cwd=guard.ROOT,capture_output=True,text=True,timeout=15)
        self.assertEqual(result.returncode,17,result.stdout+result.stderr)
        self.assertIn('GUARD_BLOCKED',result.stdout);self.assertNotIn('UNSAFE_CONTINUATION',result.stdout)
        self.assertTrue((guard.ROOT/'build/MinSizeRel/logging-smoke.txt').exists())

if __name__=='__main__':unittest.main()
