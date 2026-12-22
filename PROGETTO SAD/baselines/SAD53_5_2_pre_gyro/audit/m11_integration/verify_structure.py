"""Verify the exact M11 global changes and the pinned preflight inputs."""
import argparse
import hashlib
from pathlib import Path
import re
import subprocess
import zipfile


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_manifest(root, manifest, replacement=None):
    for line in manifest.read_text().splitlines():
        expected, name = line.split('  ', 1)
        candidate = root / name
        if replacement and name in replacement[0]:
            candidate = replacement[1] / name
        assert digest(candidate) == expected, str(candidate)


def verify_caller(old, new):
    entry = b'Sensors.Sun = initSunSensors();'
    configured = b"Sensors.Sun = initSunSensors(getenv('SAD53_SUN_MISALIGNMENT'));"
    handler = b'function sun = initSunSensors('
    assert old.count(entry) == new.count(configured) == 1
    old_body, _ = old.split(handler, 1)
    new_body, new_local = new.split(handler, 1)
    assert old_body.replace(entry, configured) == new_body
    assert new_local.startswith(b'mode)\n') and not re.search(rb'\nfunction ', new_local)
    print('Caller: unica chiamata Sun e unica funzione locale Sun.')


def verify_model(original, candidate):
    systems = (983, 1036, 1089, 1142, 1195)
    targets = {f'simulink/systems/system_{sid}.xml': i for i, sid in enumerate(systems, 1)}
    with zipfile.ZipFile(original) as before, zipfile.ZipFile(candidate) as after:
        assert before.namelist() == after.namelist()
        assert before.comment == after.comment
        for member in before.namelist():
            content = before.read(member)
            if member in targets:
                i = targets[member]
                old = f'<P Name="Value">Sensors.Sun.A_SB(:,:,{i})</P>'.encode()
                assert content.count(old) == 1, member
                content = content.replace(old, old.replace(b'A_SB', b'A_SB_real'))
            assert content == after.read(member), member
        assert all(member in after.namelist() for member in targets)
        print(f'SLX: {len(targets)} Value DCM sostituiti su {len(after.namelist())} membri.')
        print('Tutti gli altri contenuti interni, inclusi configurazione e collegamenti, coincidono.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('app', type=Path)
    parser.add_argument('runtime', type=Path)
    args = parser.parse_args()
    app, runtime = args.app.resolve(), args.runtime.resolve()
    clone = app.parents[2]
    pre = runtime / 'pre'
    backup = pre / 'M10_3'
    entrypoints = {'ProjectSimulink_V1.slx', 'SAD53_MAIN_SCRIPT.m'}
    sun_files = {'SUN_SENSORS/SAD53_Sensors_Init.m', 'SUN_SENSORS/SAD53_SunSensor_Testbench.slx'}
    verify_manifest(backup, pre / 'M10_3.sha256')
    verify_manifest(app, app / 'audit/m11/SAD53_M11_sources.sha256')
    verify_manifest(app, pre / 'M11_6_documents.sha256')
    assert digest(app / 'audit/SAD53_sources.sha256') == digest(pre / 'M10_3.sha256')
    verify_manifest(app, pre / 'M10_3.sha256', (entrypoints | sun_files, backup))
    verify_manifest(app, clone / '.runtime/m10.3/pre/incoming.sha256')
    verify_manifest(Path('/'), pre / 'comparators.sha256')
    verify_manifest(clone / '.runtime/m11', clone / '.runtime/m11/SAD53_M11_evidence.sha256')
    verify_caller((backup / 'SAD53_MAIN_SCRIPT.m').read_bytes(), (app / 'SAD53_MAIN_SCRIPT.m').read_bytes())
    verify_model(backup / 'ProjectSimulink_V1.slx', app / 'ProjectSimulink_V1.slx')
    tracked = subprocess.check_output(['git', 'diff', '--name-only', '-z', 'HEAD'], cwd=clone).decode().split('\0')
    prefix = app.relative_to(clone).as_posix() + '/'
    docs = {'README.md', 'SAD53_Local_Workspace.md', 'docs/SAD53_Technical_Baseline.md',
            'docs/SAD53_Verification.md', 'docs/SAD53_Decision_Log.md'}
    allowed = {prefix + item for item in entrypoints | sun_files | docs}
    assert set(filter(None, tracked)) <= allowed
    assert subprocess.run(['git', 'diff', '--cached', '--quiet'], cwd=clone).returncode == 0
    print('Sorgenti storici e M11.6, manifest operativo, incoming e comparatori integri.')
    print('G10 PASS')


if __name__ == '__main__':
    main()
