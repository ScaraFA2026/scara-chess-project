"""Read-only browser view of the latest frame processed by the vision node."""
import json
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread

import cv2
import numpy as np

from chessboard_detection import project, square_name


PAGE = b"""<!doctype html><meta charset="utf-8"><title>Chess vision</title>
<style>body{background:#161a20;color:#f5f5f5;font:16px system-ui;margin:2rem}
img{width:min(100%,850px);display:block}code{overflow-wrap:anywhere}</style>
<h1>Chess vision</h1><p id="status">Waiting for a frame</p><img id="frame" alt="Camera and square predictions">
<p>Uppercase = White &nbsp; Lowercase = Black &nbsp; . = empty</p><code id="fen"></code>
<script>
async function update(){try{
const r=await fetch('/status');const s=await r.json();
document.getElementById('status').textContent=s.time+' | '+s.message;
document.getElementById('fen').textContent=s.fen;
const img=document.getElementById('frame');
if(s.frame){img.src='/frame.jpg?t='+encodeURIComponent(s.time);img.hidden=false}
else{img.removeAttribute('src');img.hidden=true}
}catch(e){document.getElementById('status').textContent='Preview disconnected';}
setTimeout(update,1000)}update()
</script>"""


class InferencePreview:
    def __init__(self, port):
        self.latest = ({'time': '', 'message': 'Waiting for camera', 'fen': '', 'frame': False}, b'')
        preview = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split('?')[0]
                status, jpg = preview.latest
                if path == '/':
                    mime, data = 'text/html; charset=utf-8', PAGE
                elif path == '/status':
                    mime, data = 'application/json', json.dumps(status).encode()
                elif path == '/frame.jpg' and jpg:
                    mime, data = 'image/jpeg', jpg
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', mime)
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()

    def update(self, frame, message, *, plane=None, labels=(), orientation='h1', fen=''):
        jpg = b''
        image = None
        if frame is not None:
            image = frame.copy()
            for i, label in enumerate(labels):
                row, col = divmod(i, 8)
                corners = np.rint(project(plane, [(col,row),(col+1,row),(col+1,row+1),(col,row+1)])).astype(np.int32)
                cv2.polylines(image, [corners], True, (115,140,120), 1, cv2.LINE_AA)
                x,y = corners.mean(axis=0).astype(int)
                text = square_name(row,col,orientation) + ' ' + label
                for color, width in [((0,0,0), 3), ((255,255,255), 1)]:
                    cv2.putText(image, text, (x-14,y+3), cv2.FONT_HERSHEY_SIMPLEX, 0.32,
                                color, width, cv2.LINE_AA)
            ok, encoded = cv2.imencode('.jpg', image)
            if ok:
                jpg = encoded.tobytes()
        self.latest = ({'time': datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
                        'message': message, 'fen': fen, 'frame': bool(jpg)}, jpg)
        return image
