"""Fake AtriHord music service for the radio's end-to-end test (loopback only, no real data).
usage: python radio_fake_service.py PORT LOGFILE [MEDIA_DIR [html]]  (MEDIA_DIR: serve its real audio files; "html": answer file requests with a login page, like a gate that rejects the key)   - serves GET /api/music/library and /api/media/file, needs X-API-Key FAKEKEY-123."""
import http.server, json, math, struct, sys

KEY = "FAKEKEY-123"
FIELDS = ["title", "artist", "album", "duration", "root", "path", "video_id", "genre", "added", "cover", "p3", "video",
          "gain", "video_gain", "level", "video_level", "bpm", "cat"]
SONGS = [["Night Drive", "Fake A", "", 30, "music", "a/Night Drive.wav", "", "Electronic", 1, 0, 0, None, None, None, -12, None, 110, "electronic"],
         ["Fast One", "Fake B", "", 30, "music", "b/Fast One.wav", "", "Rock", 1, 0, 0, None, None, None, -9, None, 160, "rock"]]

def wav(hz):
    rate, n = 8000, 8000 * 30
    pcm = b"".join(struct.pack("<h", int(math.sin(2 * math.pi * hz * i / rate) * 8000)) for i in range(n))
    head = b"RIFF" + struct.pack("<I", 36 + len(pcm)) + b"WAVEfmt " + struct.pack("<IHHIIHH", 16, 1, 1, rate, rate * 2, 2, 16) + b"data" + struct.pack("<I", len(pcm))
    return head + pcm

import os, urllib.parse
MEDIA = sys.argv[3] if len(sys.argv) > 3 else ""
HTML = len(sys.argv) > 4 and sys.argv[4] == "html"
if MEDIA:
    SONGS = []
    for dp, _, fns in os.walk(MEDIA):
        for fn in sorted(fns):
            rel = os.path.relpath(os.path.join(dp, fn), MEDIA).replace("\\", "/")
            SONGS.append([os.path.splitext(fn)[0], "Fake", "", 25, "music", rel, "", "Electronic", 1, 0, 0, None, None, None, -12, None, 120, "electronic"])

class H(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def _rec(self):
        with open(sys.argv[2], "a") as f:
            f.write("%s %s key=%s\n" % (self.command, self.path.split("?")[0], "ok" if self.headers.get("X-API-Key") == KEY else "BAD"))
    def do_GET(self):
        self._rec()
        if self.headers.get("X-API-Key") != KEY:
            self.send_response(401); self.end_headers(); return
        if self.path.startswith("/api/music/library"):
            body = json.dumps({"fields": FIELDS, "songs": SONGS, "playlists": [], "channels": [], "mine": []}).encode()
            ctype = "application/json"
        elif self.path.startswith("/api/media/file"):
            q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
            if HTML:
                body = b"<!DOCTYPE html><html><body>Login</body></html>"; ctype = "text/html"
            elif MEDIA:
                try:
                    body = open(os.path.join(MEDIA, q["path"][0]), "rb").read(); ctype = "application/octet-stream"
                except OSError:
                    self.send_response(404); self.end_headers(); return
            else:
                body = wav(440); ctype = "audio/wav"
        else:
            self.send_response(404); self.end_headers(); return
        self.send_response(200); self.send_header("Content-Type", ctype); self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
    def do_POST(self):
        self._rec(); self.send_response(405); self.end_headers()
    do_PUT = do_DELETE = do_POST

http.server.ThreadingHTTPServer(("127.0.0.1", int(sys.argv[1])), H).serve_forever()
