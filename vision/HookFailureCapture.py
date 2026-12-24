"""Bounded hook failure evidence; disk IO runs after recognition finishes."""
import json
from pathlib import Path
import uuid

import cv2


class HookFailureCapture:
    def __init__(self):
        self.first = self.changed = self.last = None

    def observe(self, snapshot, result, elapsed):
        if result.get('success') or result.get('reason') == 'in_place':
            return
        entry = (snapshot, dict(result, elapsed_s=elapsed))
        if self.first is None:
            self.first = entry
        elif (self.changed is None and elapsed >= 2. and
              result.get('reason') != self.first[1].get('reason')):
            self.changed = entry
        self.last = entry

    def save(self, directory, metadata):
        entries = []
        for item in (self.first, self.changed, self.last):
            if item is not None and all(item[0]['frame_key'] != e[0]['frame_key'] for e in entries):
                entries.append(item)
        if not entries:
            return []
        folder = Path(directory)
        folder.mkdir(parents=True, exist_ok=True)
        # Only files owned by this recorder are rotated. Existing result
        # images and user data elsewhere are never included.
        previous = sorted(folder.glob('hook_failure_*.json'),
                          key=lambda p:p.stat().st_mtime_ns)
        for old in previous[:max(0,len(previous)+len(entries)-90)]:
            for suffix in ('.jpg','.png','.json'):
                old.with_suffix(suffix).unlink(missing_ok=True)
        task = uuid.uuid4().hex
        paths = []
        for index,(snapshot,result) in enumerate(entries):
            base = folder/('hook_failure_'+task+'_'+str(index))
            written = []
            try:
                for suffix,image in (('.jpg',snapshot['color']),('.png',snapshot['depth'])):
                    ok,encoded = cv2.imencode(suffix,image)
                    if not ok:
                        raise OSError('hook failure image encoding failed')
                    target = base.with_suffix(suffix)
                    written.append(target)
                    encoded.tofile(str(target))
                target = base.with_suffix('.json')
                written.append(target)
                intr = snapshot.get('intrinsics')
                calibration = None if intr is None else {
                    k:getattr(intr,k) for k in ('width','height','fx','fy','ppx','ppy')}
                if intr is not None:
                    calibration.update(model=str(intr.model), coeffs=list(intr.coeffs))
                target.write_text(json.dumps(dict(metadata, result=result,
                    sequence=snapshot['sequence'], depth_scale=snapshot.get('depth_scale'),
                    intrinsics=calibration, camera_settings=snapshot.get('camera_settings'),
                    timestamp_ms=snapshot.get('timestamp_ms'),
                    frame_key=snapshot['frame_key']), ensure_ascii=False,indent=2),encoding='utf-8')
                paths.append(str(target))
            except Exception:
                for path in written:
                    path.unlink(missing_ok=True)
                raise
        return paths
