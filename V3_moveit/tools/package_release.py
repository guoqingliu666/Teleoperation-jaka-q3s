"""Build a portable source release, without workstation credentials or pass gates."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import re
import tarfile

ROOT = Path(__file__).resolve().parents[1]
ROOT_FILES = (
    'AGENTS.md', 'LICENSE', 'THIRD_PARTY_NOTICES.md', 'VERSION', 'README.md',
    'CONTINUE_ON_UBUNTU.md', 'QUICKSTART.md', 'INSTALL_UBUNTU.sh', 'START_TELEOP.sh',
    'START_OPERATOR.sh', 'START_QUEST_WEB.sh', 'START_DH116_FEEDBACK.sh',
    'RUN_SIM.sh', 'RUN_HARDWARE.sh', 'TRY_SYNTHETIC_INPUT.sh',
    'requirements-offline.txt', 'site_ubuntu.yaml', '.gitignore',
)
TREES = ('src', 'tools', 'quest', 'vendor', 'config', 'docs', 'reference', 'outputs/handoffs', '.github')
FIXTURE = 'artifacts/teleop_slow_pose_20261123T125718Z'
FIXTURE_FILES = ('session.urdf', 'session.srdf', 'telemetry.json', 'diagnosis.json',
                 'probe_input.json', 'servo_parameters.yaml')
EVIDENCE = 'artifacts/partitioned_20261125'
EXCLUDED = {'__pycache__', '.git', '.venv', 'node_modules', 'build', 'install',
            '.cache', '.tmp', '.config', 'private', 'certs'}
SECRET = re.compile(rb'-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----|gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{30,}')


def selected_files(root=ROOT):
    files = {root/name for name in ROOT_FILES}
    for name in TREES:
        files.update(p for p in (root/name).rglob('*') if p.is_file())
    files.update(root/FIXTURE/name for name in FIXTURE_FILES)
    # Reproducible algorithm inputs, all result summaries (including failures),
    # final traces and provenance; historical executables/caches are excluded.
    for p in (root/EVIDENCE).rglob('*'):
        if not p.is_file():
            continue
        if p.suffix in ('.json', '.md', '.py', '.yaml', '.patch'):
            files.add(p)
        elif p.suffix in ('.csv', '.log') and ('native_final_verified' in p.parts or p.name == 'snapshot_probe.csv'):
            files.add(p)
    return sorted(p for p in files if not EXCLUDED.intersection(p.relative_to(root).parts)
                  and p.suffix not in ('.pyc', '.pyo', '.pem', '.key'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'artifacts/release_v3_2_20261129/dist')
    parser.add_argument('--list', action='store_true')
    args = parser.parse_args()
    files = selected_files()
    if args.list:
        print(json.dumps([str(p.relative_to(ROOT)) for p in files], ensure_ascii=False))
        return
    from check_distribution import check
    errors = check()
    if errors:
        raise SystemExit('\n'.join(errors))
    output = args.output.resolve()
    if not output.is_relative_to(ROOT):
        raise SystemExit('Release output must remain inside the project')
    output.mkdir(parents=True, exist_ok=True)
    version = (ROOT/'VERSION').read_text().strip()
    manifest = dict(version=version, mode='source; fake by default', files={})
    archive = output/'V3.2-ubuntu24.04-amd64.tar.gz'
    with tarfile.open(archive, 'w:gz', compresslevel=6) as tar:
        for path in files:
            if not path.is_file() or not path.resolve().is_relative_to(ROOT):
                raise SystemExit('Missing or external release input: '+str(path))
            data = path.read_bytes()
            if SECRET.search(data):
                raise SystemExit('Private credential detected: '+str(path.relative_to(ROOT)))
            name = path.relative_to(ROOT).as_posix()
            manifest['files'][name] = dict(sha256=hashlib.sha256(data).hexdigest(), size=len(data))
            info = tarfile.TarInfo('V3_moveit/'+name)
            info.size = len(data)
            info.mode = 0o755 if path.suffix == '.sh' else 0o644
            tar.addfile(info, io.BytesIO(data))
        data = (json.dumps(manifest, ensure_ascii=False, indent=2)+'\n').encode()
        info = tarfile.TarInfo('V3_moveit/release_manifest.json'); info.size = len(data)
        tar.addfile(info, io.BytesIO(data))
    (output/'release_manifest.json').write_bytes(data)
    (output/'SHA256SUMS').write_text(''.join(
        hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n'
        for p in (archive, output/'release_manifest.json')))
    print(json.dumps(dict(archive=str(archive), files=len(files), bytes=archive.stat().st_size)))


if __name__ == '__main__':
    main()
