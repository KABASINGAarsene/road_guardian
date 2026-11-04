"""
logger.py - serves the dashboard AND saves every violation to files on this computer.

Put this file in the same folder as dashboard.html (both must have exactly these names), then run:
    python logger.py
and open  http://localhost:8000/dashboard.html  in Chrome or Edge.

Files written next to this script (no internet needed):
    violation_log.jsonl   one JSON record per line (append-only)
    violation_log.csv     the same records, opens in Excel
If an older violation_log.csv with different columns is found, it is renamed to
violation_log_old_<time>.csv and a fresh one is started (nothing is deleted).
"""
import csv
import http.server
import json
import os
import socketserver
import threading
import time

PORT = 8000
FOLDER = os.path.dirname(os.path.abspath(__file__))
JSONL = os.path.join(FOLDER, "violation_log.jsonl")
CSVF = os.path.join(FOLDER, "violation_log.csv")
FIELDS = ["n", "session", "time", "local", "vehicle", "driver", "sign", "detail", "points", "score", "prev", "hash"]
lock = threading.Lock()


def check_csv_header():
    """Keep old CSV files with a different layout instead of mixing columns."""
    if not os.path.exists(CSVF) or os.path.getsize(CSVF) == 0:
        return
    with open(CSVF, "r", encoding="utf-8-sig", newline="") as f:
        first = f.readline().strip()
    if first.split(",") != FIELDS:
        new_name = os.path.join(FOLDER, "violation_log_old_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
        os.rename(CSVF, new_name)
        print("Old CSV had different columns -> kept as", os.path.basename(new_name))


class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=FOLDER, **kwargs)

    def do_POST(self):
        if self.path not in ("/log", "/api/log"):
            self.send_error(404)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            rec = json.loads(self.rfile.read(length).decode("utf-8"))
        except Exception:
            self.send_error(400)
            return
        with lock:
            with open(JSONL, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
                f.flush()
                os.fsync(f.fileno())
            is_new = not os.path.exists(CSVF) or os.path.getsize(CSVF) == 0
            with open(CSVF, "a", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                if is_new:
                    w.writerow(FIELDS)
                w.writerow([rec.get(k, "") for k in FIELDS])
                f.flush()
                os.fsync(f.fileno())
        print("Saved violation #%s: %s %s %s" % (rec.get("n"), rec.get("driver"), rec.get("sign"), rec.get("detail")))
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(b'{"ok":true}')

    def log_message(self, fmt, *args):
        pass  # keep the console quiet; only saved violations are printed


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


if __name__ == "__main__":
    check_csv_header()
    with Server(("127.0.0.1", PORT), Handler) as srv:
        print("Dashboard: http://localhost:%d/dashboard.html" % PORT)
        print("Saving violations to:\n  %s\n  %s" % (JSONL, CSVF))
        print("Press Ctrl+C to stop.")
        try:
            srv.serve_forever()
        except KeyboardInterrupt:
            print("\nStopped.")
