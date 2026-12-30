"""Prepare/guard a single-session Cortex-Debug flash; standard-library only."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
from datetime import datetime
from flash_backup_store import register

ROOT=Path(__file__).resolve().parents[1]
FLASH_BASE=0x08000000
FLASH_SIZE=131072
APP_SIZE=118784

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def exact(path,size):
    data=path.read_bytes()
    if len(data)!=size:raise ValueError(f'{path.name}: expected {size} bytes, got {len(data)}')
    return data
def save(path,value):path.write_text(json.dumps(value,indent=2)+'\n')
def gquote(path):
    # GDB's `set logging file` treats quotes as filename characters on Windows.
    # All generated files live below cwd, so relative paths also avoid drive
    # backslashes being interpreted by Cortex-Debug's MI command conversion.
    return Path(path).resolve().relative_to(ROOT.resolve()).as_posix()

def sections(elf,objdump):
    output=subprocess.check_output([str(objdump),'-h',str(elf)],text=True)
    lines=output.splitlines();found=[]
    for i,line in enumerate(lines[:-1]):
        match=re.match(r'\s*\d+\s+(\S+)\s+([\da-fA-F]+)\s+([\da-fA-F]+)\s+([\da-fA-F]+)\s+([\da-fA-F]+)\s+',line)
        if not match or 'LOAD' not in lines[i+1]:continue
        name,size,_,lma,offset=match.groups();size,lma,offset=[int(x,16) for x in (size,lma,offset)]
        if not size:continue
        if lma<FLASH_BASE or lma+size>FLASH_BASE+APP_SIZE:
            raise ValueError(f'Load section {name} lies outside the application flash region')
        found.append(dict(name=name,address=lma,offset=offset,size=size))
    if not found:raise ValueError('ELF has no application load sections')
    return found

def prepare(toolchain):
    build=ROOT/'build/MinSizeRel';elf=build/'test.elf'
    tools=Path(toolchain)
    layout=sections(elf,tools/'arm-none-eabi-objdump.exe')
    run=build/'flash-backups'/datetime.now().strftime('%Y%m%d-%H%M%S-%f-vscode')
    run.mkdir(parents=True)
    binary=run/'programmed.bin'
    subprocess.run([str(tools/'arm-none-eabi-objcopy.exe'),'-O','binary',str(elf),str(binary)],check=True)
    if not 0<binary.stat().st_size<=APP_SIZE:raise ValueError('Application image exceeds permitted flash range')
    manifest=dict(interface='VS Code Cortex-Debug / ESP32 Wi-Fi SWD',preset='MinSizeRel',
        elf=str(elf),elf_sha256=sha(elf),sha256=sha(binary),bytes=binary.stat().st_size,sections=layout,
        ESP32_COM5_used=False)
    save(run/'programming.json',manifest)
    script=Path(__file__).resolve()
    for step in ('before','after'):
        # Keep the GDB shell entry point relative and space-free. The batch file
        # quotes Python, script and run paths for ordinary Windows install paths.
        for value in (sys.executable,str(script),str(run)):
            if any(ch in value for ch in '\r\n%"'):raise ValueError('Unsupported shell metacharacter in tool/workspace path')
        (build/f'wireless-flash-{step}.cmd').write_text(
            '@echo off\n'+f'"{sys.executable}" "{script}" {step} --run "{run}"\nexit /b %errorlevel%\n')
    commands=[f'set logging file {gquote(run/"wireless-gdb.log")}',
        'set logging overwrite on','set logging enabled on',
        f'dump binary memory {gquote(run/"uid.bin")} 0x1fff7590 0x1fff759c',
        f'dump binary memory {gquote(run/"chip.bin")} 0xe0042000 0xe0042004',
        f'dump binary memory {gquote(run/"capacity.bin")} 0x1fff75e0 0x1fff75e2']
    def option_dump(prefix):return [
        f'dump binary memory {gquote(run/(prefix+"-options-a.bin"))} 0x40022020 0x40022034',
        f'dump binary memory {gquote(run/(prefix+"-options-b.bin"))} 0x40022070 0x40022074']
    def guarded(step):return [f'shell cmd.exe /d /c call build\\MinSizeRel\\wireless-flash-{step}.cmd',
        'if $_shell_exitcode != 0',f'  echo ERROR: wireless flash {step} guard failed; see programming log.\\n','  quit 1','end']
    commands+=option_dump('before')+[
        f'dump binary memory {gquote(run/"before-full-flash.bin")} 0x08000000 0x08020000']
    commands+=guarded('before')+[f'load {gquote(elf)}','compare-sections',
        f'dump binary memory {gquote(run/"after-full-flash.bin")} 0x08000000 0x08020000']
    commands+=option_dump('after')+guarded('after')+['set logging enabled off',
        'source tools/wireless-reset.gdb']
    (build/'wireless-flash-session.gdb').write_text('\n'.join(commands)+'\n')
    print(f'Prepared {binary.stat().st_size}-byte MinSizeRel image; backup/verification run: {run}')

def options(run,prefix):return exact(run/(prefix+'-options-a.bin'),20)+exact(run/(prefix+'-options-b.bin'),4)
def unchanged_elf(manifest):
    elf=Path(manifest['elf'])
    if sha(elf)!=manifest['elf_sha256']:raise ValueError('ELF changed after launch preparation; rebuild and start a new session')
    return elf.read_bytes()

def before(run):
    manifest=json.loads((run/'programming.json').read_text());unchanged_elf(manifest)
    chip=struct.unpack('<I',exact(run/'chip.bin',4))[0]&0xfff
    capacity=struct.unpack('<H',exact(run/'capacity.bin',2))[0]
    if chip!=0x468 or capacity!=128:raise ValueError('Expected STM32G431/441 ID 0x468 and 128 KiB flash')
    words=struct.unpack('<6I',options(run,'before'))
    if words[0]&0x0c800000!=0x08800000:raise ValueError('SCV2 boot options are not provisioned; see docs/WIRELESS_DEBUG.md')
    exact(run/'before-full-flash.bin',FLASH_SIZE)
    candidate=run/'programmed.bin'
    if not 0<candidate.stat().st_size<=APP_SIZE or sha(candidate)!=manifest['sha256']:
        raise ValueError('Prepared candidate changed or exceeds permitted application flash')
    manifest.update(uid=''.join(f'{w:08X}' for w in struct.unpack('<3I',exact(run/'uid.bin',12))),
        chip_id='0x468',options_before=[f'{w:08X}' for w in words])
    save(run/'programming.json',manifest)
    register(run.parent,run,run/'before-full-flash.bin',candidate,consume=True)
    print(f'Identity, options, image and deduplicated full backup verified for UID {manifest["uid"]}.')

def after(run):
    manifest=json.loads((run/'programming.json').read_text());elf=unchanged_elf(manifest)
    root=run.parent;old=exact(root/manifest['full_flash']['path'],FLASH_SIZE)
    if sha(root/manifest['full_flash']['path'])!=manifest['full_flash']['sha256']:
        raise ValueError('Stored pre-flash backup changed')
    new=exact(run/'after-full-flash.bin',FLASH_SIZE)
    for section in manifest['sections']:
        start=section['address']-FLASH_BASE;offset=section['offset'];length=section['size']
        if not 0<=start<APP_SIZE or start+length>APP_SIZE or offset+length>len(elf):
            raise ValueError('Invalid load section bounds in programming manifest')
        if new[start:start+length]!=elf[offset:offset+length]:raise ValueError('Flash verification failed: '+section['name'])
    if new[APP_SIZE:]!=old[APP_SIZE:]:raise ValueError('Calibration/crash-journal pages changed during programming')
    if options(run,'after')!=options(run,'before'):raise ValueError('Option words changed during programming')
    manifest.update(application_sections_verified=len(manifest['sections']),reserved_pages_58_to_63_identical=True,
        options_unchanged=True,readback_sha256=hashlib.sha256(new).hexdigest(),programming_verified=True)
    save(run/'programming.json',manifest)
    # Update the index without retaining a duplicate raw readback file.
    register(root,run,root/manifest['full_flash']['path'],root/manifest['candidate']['path'])
    (run/'after-full-flash.bin').unlink()
    print(f'PASS: {len(manifest["sections"])} load sections, 12 KiB reserved pages and all option words verified.')

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('action',choices=('prepare','before','after'))
    parser.add_argument('--toolchain');parser.add_argument('--run',type=Path);args=parser.parse_args()
    try:
        if args.action=='prepare':
            if not args.toolchain:parser.error('--toolchain is required')
            prepare(args.toolchain)
        else:
            if not args.run:parser.error('--run is required')
            {'before':before,'after':after}[args.action](args.run.resolve())
    except (OSError,ValueError,KeyError,subprocess.SubprocessError) as exc:
        print('WIRELESS FLASH GUARD: '+str(exc),file=sys.stderr);return 1
    return 0
if __name__=='__main__':raise SystemExit(main())
