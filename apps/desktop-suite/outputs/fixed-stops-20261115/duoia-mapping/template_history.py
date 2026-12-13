"""Read saved planning templates without changing maps or active parameters."""
import hashlib
from pathlib import Path
from standard_track import read_template


def snapshots(root):
    root = Path(root)
    entries, errors = [], []
    sources = [('current', root/'standard_track.json')]
    sources += [('package', p) for p in (root/'planner/packages').glob('*/standard-template.json')]
    sources += [('saved', p) for p in (root/'template_history').glob('standard-*.json')]
    for kind, path in sources:
        try:
            template = read_template(path)
            relative = path.relative_to(root).as_posix()
            entries.append(dict(id=relative, kind=kind,
                                name=path.parent.name if kind == 'package' else path.name,
                                modified=path.stat().st_mtime,
                                sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                                template=template))
        except (OSError, ValueError, KeyError, TypeError) as exc:
            errors.append(dict(name=path.name, error=str(exc)))
    entries.sort(key=lambda e: (e['kind'] == 'current', e['modified'], e['id']), reverse=True)
    return dict(entries=entries, errors=errors)
