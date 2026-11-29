"""Atlas fin-control bench menu: test, build, flash, checklist, SD log.

A plain-terminal menu for docs/GROUND_TEST.md section 2c, launched by
"Atlas Fin Bench.cmd". Every action that writes to a board asks first.
Major functions: host_tests, build, flash, dashboard, checklist, convert_log.
"""
from __future__ import annotations
from datetime import datetime
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BUNDLES = Path(os.environ.get('LOCALAPPDATA', '')) / 'stm32cube/bundles'
RESULTS = ROOT / 'bench_results'
IMAGES = {  # menu label -> CMake preset; each builds build/<preset>/Atlas.hex
    'FinGroundTest': 'control bench test (sections 5-6 of the checklist)',
    'ComputeStress': '100 control steps per 10 ms, compute headroom',
    'Release': 'normal flight image (put back after bench work)',
}


def newest(pattern: str) -> Path | None:
    found = sorted(BUNDLES.glob(pattern), reverse=True)
    return found[0] if found else None


def host_gcc() -> str | None:
    gcc = shutil.which('gcc')
    if gcc:
        return gcc
    for base in (Path('C:/ProgramData/MATLAB/SupportPackages'), Path('C:/msys64'), Path('C:/mingw64')):
        found = sorted(base.glob('**/bin/gcc.exe'), reverse=True) if base.is_dir() else []
        if found:
            return str(found[0])
    return None


def ask(prompt: str) -> str:
    try:
        return input(prompt).strip()
    except EOFError:  # input closed (window piped/closed): leave instead of looping
        raise SystemExit(0)


def yes(prompt: str) -> bool:
    return ask(prompt + ' [y/N] ').lower() in ('y', 'yes')


def pick_image() -> str | None:
    names = list(IMAGES)
    for i, name in enumerate(names, 1):
        print(f'  {i}. {name:14s} {IMAGES[name]}')
    choice = ask('Image number (Enter = 1): ') or '1'
    return names[int(choice) - 1] if choice.isdigit() and 1 <= int(choice) <= len(names) else None


# ---------------------------------------------------------------- actions

def host_tests() -> bool:
    gcc = host_gcc()
    if not gcc:
        print('No host gcc found. Install MinGW-w64 or put gcc on PATH.')
        return False
    env = os.environ.copy()
    env['PATH'] = str(Path(gcc).parent) + os.pathsep + env.get('PATH', '')
    out = Path(tempfile.gettempdir()) / 'atlas-fin-bench-tests.exe'
    sources = ['Tests/host/test_fin_control.c', 'Tests/host/test_ekf.c', 'Tests/host/sim_rocket.c',
               'App/control/atlas_fin_control.c', 'App/control/atlas_attitude_controller.c',
               'App/control/atlas_ekf.c']
    print('Compiling control + EKF host tests...')
    if subprocess.run([gcc, '-std=c11', '-O1', '-Wall', '-Wextra', '-Werror', '-IApp/control',
                       *sources, '-lm', '-o', str(out)], cwd=ROOT, env=env).returncode:
        print('COMPILE FAILED')
        return False
    ok = subprocess.run([str(out)], cwd=ROOT, env=env).returncode == 0
    print('\nHOST TESTS ' + ('PASSED' if ok else 'FAILED'))
    return ok


def build(preset: str) -> bool:
    cmake, ninja, gcc = (newest('cmake/*/bin/cmake.exe'), newest('ninja/*/bin/ninja.exe'),
                         newest('gnu-tools-for-stm32/*/bin/arm-none-eabi-gcc.exe'))
    if not (cmake and ninja and gcc):
        print('STM32 tools missing under ' + str(BUNDLES) + ' (need cmake, ninja, gnu-tools-for-stm32).')
        return False
    env = os.environ.copy()
    env['PATH'] = os.pathsep.join(str(p.parent) for p in (cmake, ninja, gcc)) + os.pathsep + env.get('PATH', '')
    if not (ROOT / 'ThirdParty/Fusion/Fusion/FusionAhrs.c').is_file():  # fresh clone without submodules
        print('Fetching the Fusion submodule...')
        if subprocess.run(['git', 'submodule', 'update', '--init'], cwd=ROOT).returncode:
            print('Could not fetch ThirdParty/Fusion. Run: git submodule update --init')
            return False
    print(f'Building {preset}...')
    for args in (['--preset', preset], ['--build', '--preset', preset]):
        if subprocess.run([str(cmake), *args], cwd=ROOT, env=env).returncode:
            print(f'BUILD {preset} FAILED')
            return False
    hexfile = ROOT / 'build' / preset / 'Atlas.hex'
    print(f'\nBUILD OK: {hexfile}  ({datetime.fromtimestamp(hexfile.stat().st_mtime):%H:%M:%S})')
    return True


def flash(preset: str) -> bool:
    hexfile = ROOT / 'build' / preset / 'Atlas.hex'
    if not hexfile.is_file():
        print(f'{hexfile} does not exist. Build it first.')
        return False
    cli = newest('programmer/*/bin/STM32_Programmer_CLI.exe')
    if not cli:
        print('STM32_Programmer_CLI not found. Install STM32CubeProgrammer.')
        return False
    print(f'Image: {hexfile}  (built {datetime.fromtimestamp(hexfile.stat().st_mtime):%Y-%m-%d %H:%M})')
    print('\nBefore flashing:')
    print('  - pyro loads disconnected, J5 open')
    print('  - battery off; hold BOOT0 high; plug USB-C; power the board while BOOT0 is held high')
    ask('Press Enter when the board is in DFU mode...')
    listing = subprocess.run([str(cli), '-l', 'usb'], capture_output=True, text=True, errors='replace')
    lines = [l for l in listing.stdout.splitlines() if 'Device Index' in l or 'Serial number' in l
             or 'USB1' in l or 'No STM32' in l.replace('Not', 'No')]
    print('\n'.join(lines) or listing.stdout[-800:])
    if 'USB1' not in listing.stdout:
        print('No DFU device found. Check BOOT0, the cable and the STM32 DFU driver, then try again.')
        return False
    if not yes(f'Write {preset} to this board?'):
        print('Not flashed.')
        return False
    ok = subprocess.run([str(cli), '-c', 'port=USB1', '-d', str(hexfile), '-v']).returncode == 0
    print('\nFLASH ' + ('VERIFIED. Release BOOT0, unplug USB, power-cycle the battery.' if ok else 'FAILED'))
    return ok


def dashboard() -> None:
    launcher = ROOT / 'Start Atlas Dashboard.cmd'
    print('Opening the dashboard in a new window: Communications -> Connect & monitor, '
          'then Remote Atlas -> Flight state.')
    subprocess.Popen(['cmd', '/c', str(launcher)], cwd=ROOT,
                     creationflags=getattr(subprocess, 'CREATE_NEW_CONSOLE', 0))


CHECKLIST = [
    # (step, what to do, what passes, values to record)
    ('Image', 'Power on nose-up, do not touch. Look at Remote Atlas -> Flight state.',
     'Source shows 2.4.0 · Flight; Flight program shows GROUND TEST', None),
    ('Pad fin check', 'Film from above. Each tab in turn goes to +5° for 1.5 s.',
     'Moving tab steps counterclockwise round the rocket; each trailing edge moves counterclockwise',
     'Order seen (e.g. PWM3,4,5,6) and any tab that moved the wrong way'),
    ('Armed', 'Wait for EKF aligned and control ARMED.',
     'Fin tabs ACTIVE, all within ±0.3°; EKF tilt σ under 2°',
     'Tab angles at rest (4 values), tilt σ, gyro bias'),
    ('Still 60 s', 'Hold still for 60 s.', 'Tabs stay near 0°; body rates near 0', 'Largest tab angle seen'),
    ('CCW turn', 'Turn slowly counterclockwise (from above) at a steady rate.',
     'Roll rate positive; all four tabs equal and positive (≈3.5° at 30 °/s, 8° at 60 °/s, 10° from ~80 °/s)',
     'Roll rate and tab angle at ~3 speeds'),
    ('CW turn', 'Turn clockwise.', 'Same size, all four negative', 'Roll rate and tab angle'),
    ('Stop', 'Stop and hold upright.', 'Tabs return to 0°', None),
    ('Tip to fin 1', 'Tip the nose ~2° toward fin 1 and hold.',
     'Fins 0 and 2 opposite, ≈ ±5° (fin 0 negative, fin 2 positive); fins 1 and 3 near 0',
     'Pair that moved and angles'),
    ('Tip to fin 0', 'Tip ~2° toward fin 0.', 'Fins 1 and 3 opposite; fins 0 and 2 near 0', 'Pair that moved'),
    ('Tip to fins 2, 3', 'Tip toward fin 2, then fin 3.', 'Mirror images of the two tips above', None),
    ('Fast turn', 'Turn quickly (over 180 °/s).', 'Tabs reach 10°, SATURATED shown, no jitter', None),
    ('Moments', 'Turn steadily; read Moment requested and Moment from CFD.',
     'They agree unless SATURATED', 'Requested and CFD roll moment'),
    ('Compute', 'Read the Control compute and Control step rows.',
     'Step, probe and EKF worst all far below 10000 µs', 'Worst cycles: step / probe / EKF'),
    ('Drift 5 min', 'Leave still for 5 minutes.', 'Tabs stay at 0°; tilt σ small; altitude within a few m',
     'Tilt σ and altitude after 5 min'),
    ('Rotate 90°', 'Rotate the rocket 90° about its long axis, hold still, then tip toward the same physical side.',
     'Tabs back to 0° when still; the same physical fin pair responds', None),
]


def checklist() -> None:
    RESULTS.mkdir(exist_ok=True)
    path = RESULTS / f'fin_bench_{datetime.now():%Y%m%d-%H%M}.md'
    tester = ask('Tester initials: ')
    rows = []
    print('\nFor each step: p = pass, f = fail, s = skip, q = stop and save.\n')
    for n, (step, do, passes, record) in enumerate(CHECKLIST, 1):
        print(f'--- {n}/{len(CHECKLIST)}  {step}')
        print(f'  Do:   {do}')
        print(f'  Pass: {passes}')
        result = ''
        while result not in ('p', 'f', 's', 'q'):
            result = ask('  Result [p/f/s/q]: ').lower()[:1]
        if result == 'q':
            break
        value = ask(f'  Record: {record}: ') if record else ''
        note = ask('  Note (Enter for none): ') if result == 'f' else ''
        rows.append((step, {'p': 'PASS', 'f': 'FAIL', 's': 'skipped'}[result], value, note))
        print()
    with path.open('w', encoding='utf-8') as f:
        f.write(f'# Fin control bench test {datetime.now():%Y-%m-%d %H:%M}\n\nTester: {tester}\n\n')
        f.write('| Step | Result | Recorded | Note |\n|---|---|---|---|\n')
        for row in rows:
            f.write('| ' + ' | '.join(c.replace('|', '/') for c in row) + ' |\n')
    fails = [r[0] for r in rows if r[1] == 'FAIL']
    print(f'Saved {path}')
    print('FAILED: ' + ', '.join(fails) if fails else 'No failures recorded.')
    if fails:
        print('See the "If something is wrong" table in docs/GROUND_TEST.md section 2c.')


def convert_log() -> None:
    raw = ask('Path to FLTnnnn.BIN (drag the file here, or a folder/drive like E:\\): ').strip('"')
    src = Path(raw)
    if src.is_dir():
        logs = sorted(src.glob('FLT*.BIN'))
        if not logs:
            print('No FLT*.BIN in ' + str(src))
            return
        src = logs[-1]
    if not src.is_file():
        print('Not found: ' + raw)
        return
    RESULTS.mkdir(exist_ok=True)
    out = RESULTS / (src.stem + '.csv')
    shutil.copy2(src, RESULTS / src.name)
    subprocess.run([sys.executable, '-B', str(Path(__file__).with_name('flight_log.py')),
                    str(RESULTS / src.name), str(out)], cwd=ROOT)
    print(f'Copied the log and wrote {out}')


# ---------------------------------------------------------------- menu

MENU = [
    ('Run laptop tests (control + EKF)', host_tests),
    ('Build an image', lambda: (p := pick_image()) and build(p)),
    ('Flash an image (USB DFU)', lambda: (p := pick_image()) and flash(p)),
    ('Build + flash FinGroundTest', lambda: build('FinGroundTest') and flash('FinGroundTest')),
    ('Open the dashboard (live telemetry)', dashboard),
    ('Guided bench checklist (saves results)', checklist),
    ('Convert SD log to CSV', convert_log),
    ('Open the results folder', lambda: (RESULTS.mkdir(exist_ok=True), os.startfile(RESULTS))),
]


def main() -> int:
    os.chdir(ROOT)
    while True:
        print('\n================ ATLAS FIN CONTROL BENCH ================')
        print('Safety: pyro loads disconnected, J5 open, hands clear of tabs.\n')
        for i, (label, _) in enumerate(MENU, 1):
            print(f'  {i}. {label}')
        print('  0. Quit')
        choice = ask('\nChoose: ')
        if choice in ('0', 'q'):
            return 0
        if choice.isdigit() and 1 <= int(choice) <= len(MENU):
            print()
            try:
                MENU[int(choice) - 1][1]()
            except KeyboardInterrupt:
                print('\nStopped.')
            ask('\nPress Enter for the menu...')


if __name__ == '__main__':
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='backslashreplace', line_buffering=True)
    raise SystemExit(main())
