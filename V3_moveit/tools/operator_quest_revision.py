"""Identify the code loaded by a long-lived Quest service, not just its port."""
import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def service_revision(root=ROOT):
    digest = hashlib.sha256()
    paths = [root/'quest/server.py', root/'quest/index.html', root/'tools/operator_target.py',
             root/'tools/operator_sim_hand.py', root/'tools/operator_hand.py',
             root/'tools/grasp_profiles.py', root/'tools/operator_quest_revision.py']
    paths.extend(sorted((root/'tools/operator_xr').glob('*.py')))
    for path in paths:
        digest.update(str(path.relative_to(root)).encode());digest.update(path.read_bytes())
    return digest.hexdigest()
