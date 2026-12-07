"""Save the exact RGB inputs of rejected game observations for human labeling."""
from collections import OrderedDict
from datetime import datetime, timezone
from pathlib import Path
from tempfile import NamedTemporaryFile
from uuid import uuid4
from zipfile import ZipFile
import json

import cv2

from chessboard_detection import square_name
from vision_processing import CROP_SIZE, rectify_board


def png(image):
    ok, encoded = cv2.imencode('.png', image)
    if not ok:
        raise OSError("PNG encoding failed")
    return encoded.tobytes()


class ReviewQueue:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.session = str(uuid4())
        self.recent = OrderedDict()

    def remember(self, request_id, frame, plane, orientation, predicted, checkpoint, timestamp, glare_preprocessing="current"):
        # ROS callbacks run sequentially; the camera supplies a new array per read.
        self.recent[request_id] = (frame, plane, orientation, predicted, checkpoint, timestamp, glare_preprocessing)
        if len(self.recent) > 8:
            self.recent.popitem(last=False)

    def save(self, request):
        source_id = f'{self.session}-{request.id}'
        destination = self.directory / (source_id + '.zip')
        if destination.exists():
            return destination
        frame, plane, orientation, predicted, checkpoint, timestamp, glare_preprocessing = self.recent[request.id]
        rectified = rectify_board(frame, plane)
        meta = dict(capture_session_id=self.session, source_image_id=source_id, request_id=request.id,
                    captured_at_utc=datetime.fromtimestamp(timestamp, timezone.utc).isoformat(),
                    reason=request.reason, predicted_placement=predicted,
                    expected_placement=request.expected_placement or None, label_status="unreviewed",
                    model_checkpoint_sha256=checkpoint, glare_preprocessing=glare_preprocessing, marker_to_image=plane.tolist(), top_left=orientation)
        self.directory.mkdir(parents=True, exist_ok=True)
        with NamedTemporaryFile(dir=self.directory, suffix='.partial', delete=False) as tmp:
            partial = Path(tmp.name)
        try:
            with ZipFile(partial, 'w') as bundle:
                bundle.writestr('metadata.json', json.dumps(meta, indent=2))
                bundle.writestr('frame.png', png(frame))
                for row in range(8):
                    for col in range(8):
                        y, x = row*CROP_SIZE, col*CROP_SIZE
                        square = square_name(row, col, orientation)
                        bundle.writestr(f'squares/{square}.png', png(rectified[y:y+CROP_SIZE, x:x+CROP_SIZE]))
            partial.replace(destination)
        finally:
            partial.unlink(missing_ok=True)
        return destination
