#!/usr/bin/env python3
"""
Ethiopia AI Search — GUI Server
Serves the interactive visualizer on http://localhost:8080
and provides the graph JSON data files.

Usage:
    python3 visualizer.py
"""

import http.server
import json
import os
import webbrowser
import threading

HOST = "localhost"
PORT = 8080
ROOT = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(ROOT, "data")
GUI_DIR  = os.path.join(ROOT, "gui")


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass  # suppress request logs

    def send(self, content: bytes, mime: str, code: int = 200):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(content)

    def do_GET(self):
        path = self.path.split("?")[0]

        # Root → serve GUI
        if path in ("/", "/index.html"):
            f = os.path.join(GUI_DIR, "index.html")
            self.send(open(f, "rb").read(), "text/html; charset=utf-8")

        # Data files
        elif path.startswith("/data/"):
            fname = os.path.basename(path)
            fp = os.path.join(DATA_DIR, fname)
            if os.path.exists(fp):
                self.send(open(fp, "rb").read(), "application/json")
            else:
                self.send(b"Not found", "text/plain", 404)

        else:
            self.send(b"Not found", "text/plain", 404)


def main():
    server = http.server.HTTPServer((HOST, PORT), Handler)
    url = f"http://{HOST}:{PORT}"

    print()
    print("  ╔══════════════════════════════════════════════════╗")
    print("  ║  🇪🇹  Ethiopia AI Search — Interactive Visualizer ║")
    print("  ╠══════════════════════════════════════════════════╣")
    print(f"  ║  URL  : {url:<41}║")
    print("  ║  Stop : Ctrl+C                                   ║")
    print("  ╚══════════════════════════════════════════════════╝")
    print()

    # Open browser after a short delay
    threading.Timer(0.8, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n  Server stopped.")


if __name__ == "__main__":
    main()
