"""The force curves of the machine on a web page, larger than on its display.

The machine sends its curves on UART3 (components/chartlink: P6 pin 21 TX, pin 19 GND) to a 3.3 V
USB-UART adapter on this PC. This program reads the adapter and serves the page:

    python chart_web.py                    the adapter found by itself, page on http://localhost:8080
    python chart_web.py --port COM6        that port
    python chart_web.py --lan              also for other PCs of the network (http://<this PC>:8080)
    python chart_web.py --replay FILE      a recorded stream instead of the machine (test/chart_test FILE)
    python chart_web.py --record FILE      also write every line from the machine to FILE
    python chart_web.py --history DIR      keep the presses in DIR (default D:\\ChartHistory; not with --replay)
    python chart_web.py --no-history       do not keep them

Every run of the machine (a watch, or a Test press) is kept on this PC, for ever: one line per run in
<history>/<day>.jsonl. The page shows them under History, and gives a day as a CSV file for Excel.

Needs pyserial (pip install pyserial) except with --replay. Nothing goes back to the machine.
"""
import argparse
import collections
import json
import os
import queue
import re
import socket
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

HERE = os.path.dirname(os.path.abspath(__file__))
BAUD = 460800  # CHARTLINK_BAUD
ESPRESSIF_VID = 0x303A  # the board's own USB (console, COM8)
CH343_PID = 0x55D3  # the board's USB-UART bridge (UART0), also WCH
USB_UART_VIDS = {0x1A86, 0x10C4, 0x0403, 0x067B}  # WCH CH34x, Silicon Labs CP210x, FTDI, Prolific
HISTORY = 20  # finished presses kept per point
SETTLE_S = 1.5  # after a point is left, its last curve lines are in by then (the machine sends at most every 0.2 s)
DEFAULT_HISTORY = r"D:\ChartHistory"
RUN_V = 1  # version of the run lines in the history
RELOAD_RUNS = 300  # at the start, the earlier presses come from at most this many of the newest runs
DAY_RE = re.compile(r"^\d{4}-\d{2}-\d{2}$")
RES_DONE, RES_FAILED = 1, 2  # inspect_result_t status (chartlink "st")
V_OK, V_NG = 1, 2  # inspect verdict
RUN_RESULT = {"OK": "OK", "NG": "NG", "NOLIM": "NOLIMIT", "MEAS": "MEASURED", "FAIL": "FAILED", "PART": "STOPPED"}
MODE_CLICK, MODE_LINEAR = 0, 1  # inspect_mode_t (chartlink 3 "rmode": of the result); none before 2026-12-08 (zones)


def run_result(o, pts):
    """Result of a run from its points: FAIL, NG, PART (stopped before every point was done), OK, NOLIM or MEAS
    (Linear points are measured only: the others give the result; a run of Linear points only is MEAS; NOLIM:
    a run from before 2026-12-08 with zones without limits)"""
    if any(p["st"] == RES_FAILED for p in pts):
        return "FAIL"
    if any(p["st"] == RES_DONE and p["verdict"] == V_NG for p in pts):
        return "NG"
    if any(p["st"] != RES_DONE for p in pts) or (not o.get("test") and len(pts) < len(o.get("on") or [])):
        return "PART"
    judged = [p for p in pts if p.get("rmode") != MODE_LINEAR]
    if judged and all(p["verdict"] == V_OK for p in judged):
        return "OK"
    return "MEAS" if pts and not judged else "NOLIM"


def run_summary(o):
    """What the list of the page shows of a run line; None if it is not one"""
    if not isinstance(o, dict) or o.get("t") != "run":
        return None
    pts = []
    for p in o.get("pts") or []:
        peak = p.get("peak")  # the machine's, from every sample; else the highest bin of the curve
        if not isinstance(peak, (int, float)) or peak <= 0:
            vals = [v for v in (p.get("press") or []) + (p.get("release") or []) if isinstance(v, (int, float))]
            peak = max(vals) if vals else None
        pts.append({"i": p.get("i"), "name": p.get("name"), "st": p.get("st", 0), "verdict": p.get("verdict", 0),
                    "peak": peak, "nc": p.get("nc", 0), "rmode": p.get("rmode")})
    return {"start": o.get("start"), "end": o.get("end"), "model": o.get("model"), "test": o.get("test", 0),
            "res": run_result(o, pts), "pts": pts}


class Store:
    """The runs kept on this PC: <dir>/<day>.jsonl, one line per run, never removed:
    {"t":"run","v":1,"start":"2026-12-07 15:30:12","end":...,"model":...,"test":0|1,"on":[...],"pts":[<pt line>...]}.
    The index of a day (where each run starts in its file, and its summary) is read once, then only what
    was added since."""

    def __init__(self, path):
        self.dir = path
        self.lock = threading.Lock()
        self.ix = {}  # day -> {"size": bytes read, "offs": [(offset, length)], "rows": [summary]}

    def path(self, day):
        return os.path.join(self.dir, day + ".jsonl")

    def _index(self, day):
        """The index of a day, brought up to date (under self.lock)"""
        ix = self.ix.setdefault(day, {"size": 0, "offs": [], "rows": []})
        try:
            with open(self.path(day), "rb") as f:
                f.seek(ix["size"])
                data = f.read()
        except OSError:
            return ix
        end = data.rfind(b"\n") + 1  # whole lines only
        off = ix["size"]
        for ln in data[:end].split(b"\n")[:-1]:
            try:
                row = run_summary(json.loads(ln))
            except ValueError:
                row = None
            if row is not None:  # a broken line (the PC went off while writing it) is left out
                row["k"] = len(ix["rows"])
                ix["offs"].append((off, len(ln)))
                ix["rows"].append(row)
            off += len(ln) + 1
        ix["size"] += end
        return ix

    def add(self, day, text):
        """A run at the end of its day; its number in that day"""
        with self.lock:
            os.makedirs(self.dir, exist_ok=True)
            with open(self.path(day), "ab") as f:
                f.write(text.encode("utf-8") + b"\n")
            return len(self._index(day)["rows"]) - 1

    def days(self):
        """The days with runs, newest first, and how many each has"""
        try:
            names = os.listdir(self.dir)
        except OSError:
            return []
        out = []
        for nm in sorted(names, reverse=True):
            day = nm[:-len(".jsonl")]
            if not nm.endswith(".jsonl") or not DAY_RE.match(day):
                continue
            with self.lock:
                if day in self.ix:
                    n = len(self._index(day)["rows"])
                else:  # not read yet: its lines are enough
                    try:
                        with open(self.path(day), "rb") as f:
                            n = f.read().count(b"\n")
                    except OSError:
                        continue
            out.append({"day": day, "n": n})
        return out

    def rows(self, day):
        with self.lock:
            return list(self._index(day)["rows"])

    def get(self, day, k):
        """Run k of a day, as its line; None if there is none"""
        with self.lock:
            ix = self._index(day)
            if not 0 <= k < len(ix["offs"]):
                return None
            off, n = ix["offs"][k]
            with open(self.path(day), "rb") as f:
                f.seek(off)
                return f.read(n).decode("utf-8")

    def recent(self, limit):
        """The newest runs, newest first, as objects"""
        out = []
        for d in self.days():
            for r in reversed(self.rows(d["day"])):
                if len(out) >= limit:
                    return out
                line = self.get(d["day"], r["k"])
                if line:
                    out.append(json.loads(line))
        return out

    def csv(self, day):
        """A day for Excel: one row per run, for each point its result, peak, contact and travel past it,
        and of a Click point A, B, (A - B) / A and where A and B were; runs from before 2026-12-08 the force
        of each zone instead (the same commas and decimal points as the result file of the machine)"""
        rows = self.rows(day)
        runs = [json.loads(self.get(day, r["k"]) or "{}") for r in rows]
        cols = {}  # point -> [name, zones (runs from before 2026-12-08), Click that day]
        for o in runs:
            for p in o.get("pts") or []:
                c = cols.setdefault(p["i"], [p.get("name") or "P%d" % (p["i"] + 1), 0, False])
                c[1] = max(c[1], p.get("nz") or 0)
                c[2] = c[2] or p.get("rmode") == MODE_CLICK
        num = lambda v, d=1: ("%.*f" % (d, v)) if isinstance(v, (int, float)) else ""
        text = lambda s: '"%s"' % s.replace('"', '""') if any(ch in s for ch in ',"\r\n') else s
        head = ["Date", "Time", "Model", "Test", "Result"]
        for i in sorted(cols):
            name, nz, ck = cols[i]
            head += [name, name + " peak gf", name + " contact mm", name + " travel mm"]
            head += ["%s Z%d gf" % (name, z + 1) for z in range(nz)]
            if ck:  # the click: A, B, the ratio, where A and B were (mm past Start)
                head += [name + s for s in (" A gf", " B gf", " click %", " A mm", " B mm")]
        out = [",".join(text(h) for h in head)]
        for o, r in zip(runs, rows):
            date, _, tm = (o.get("start") or "").partition(" ")
            line = [date, tm, text(o.get("model") or ""), "Test" if o.get("test") else "", RUN_RESULT[r["res"]]]
            by = {p["i"]: p for p in o.get("pts") or []}
            for i in sorted(cols):
                nz = cols[i][1]
                p = by.get(i)
                ck = cols[i][2]
                if not p:
                    line += [""] * (4 + nz + (5 if ck else 0))
                    continue
                res = ("FAILED" if p.get("st") == RES_FAILED else
                       {V_OK: "OK", V_NG: "NG"}.get(p.get("verdict"), "NOLIMIT") if p.get("st") == RES_DONE else "")
                if p.get("st") == RES_DONE and p.get("nc"):
                    res = "NOT TOUCHED"
                elif res == "NOLIMIT" and p.get("rmode") == MODE_LINEAR:
                    res = "MEASURED"
                zgf = p.get("zgf") or []
                line += [res, num(next(s["peak"] for s in r["pts"] if s["i"] == i)),
                         "" if p.get("nc") else num(p.get("cmm"), 3), "" if p.get("nc") else num(p.get("tmm"), 3)]
                line += [num(zgf[z]) if z < len(zgf) else "" for z in range(nz)]
                if ck:
                    clk = p.get("rmode") == MODE_CLICK
                    line += [num(p.get("ca")) if clk else "", num(p.get("cb")) if clk else "",
                             num(p.get("cpct")) if clk else "", num(p.get("camm"), 3) if clk else "",
                             num(p.get("cbmm"), 3) if clk else ""]
            out.append(",".join(line))
        return "\ufeff" + "\r\n".join(out) + "\r\n"


class Hub:
    """The latest line of each kind, the finished presses of each point, and the pages that listen.

    A press is finished when the sequence leaves its point (another point, or the run ends): SETTLE_S
    later the latest pt line of that point goes into its history as {"t":"hist","i":<i>,"n":<count>,
    "pt":<the pt line>}. A run lasts while the hb lines say busy; its finished presses are kept in the
    Store when it ends, and the pages are told with {"t":"saved","day":<day>,"k":<number in the day>}."""

    def __init__(self):
        self.lock = threading.Lock()
        self.latest = {}  # "hb", "pt:<i>", "link" -> line
        self.hist = collections.defaultdict(lambda: collections.deque(maxlen=HISTORY))  # point -> hist lines
        self.n_hist = 0
        self.current = -1  # point being pressed, from the hb lines
        self.run = None  # the run in progress: start, model, test, on, pts (point -> its last pt line)
        self.store = None
        self.subs = []
        self.link = {"t": "link", "mode": "serial", "port": None, "open": False, "err": None,
                     "age_ms": None, "lines": 0, "bad": 0}
        self.last_rx = None
        self.record = None

    def reload(self):
        """The earlier presses of each point again, from the newest runs kept"""
        runs = self.store.recent(RELOAD_RUNS)
        keep = set()
        count = collections.Counter()
        for o in runs:  # newest first: the newest HISTORY of each point
            for p in o.get("pts") or []:
                if isinstance(p.get("i"), int) and count[p["i"]] < HISTORY:
                    count[p["i"]] += 1
                    keep.add(id(p))
        for o in reversed(runs):
            for p in o.get("pts") or []:
                if id(p) in keep:
                    self.n_hist += 1
                    self.hist[p["i"]].append('{"t":"hist","i":%d,"n":%d,"pt":%s}' % (
                        p["i"], self.n_hist, json.dumps(p, separators=(",", ":"))))
        return len(runs)

    def publish(self, key, line):
        """A state line: kept as the latest of its kind, and sent to the pages."""
        with self.lock:
            if key:
                self.latest[key] = line
            for q in self.subs:
                try:
                    q.put_nowait(line)
                except queue.Full:
                    pass  # a page that does not read: it gets the latest again when it reconnects

    def subscribe(self):
        q = queue.Queue(maxsize=200)
        with self.lock:
            self.subs.append(q)
            first = [ln for d in self.hist.values() for ln in d]
            first.sort(key=lambda ln: json.loads(ln)["n"])
            return q, first + list(self.latest.values())

    def finished(self, i, run):
        """Point i was left SETTLE_S ago: its curve as it is now goes into the history, and into its run."""
        with self.lock:
            line = self.latest.get("pt:%d" % i)
        if not line or '"press":[' not in line:
            return
        o = json.loads(line)
        if all(v is None for v in o["press"]):
            return
        if run is not None:
            run["pts"][i] = line
        self.n_hist += 1
        h = '{"t":"hist","i":%d,"n":%d,"pt":%s}' % (i, self.n_hist, line)
        with self.lock:
            self.hist[i].append(h)
        self.publish(None, h)  # kept in the history, not as a state line

    def save(self, run):
        """The run ended SETTLE_S ago and its last press is in: into the Store"""
        if self.store is None or not run["pts"]:
            return
        day = time.strftime("%Y-%m-%d", run["start"])
        text = '{"t":"run","v":%d,"start":%s,"end":%s,"model":%s,"test":%d,"on":%s,"pts":[%s]}' % (
            RUN_V, json.dumps(time.strftime("%Y-%m-%d %H:%M:%S", run["start"])),
            json.dumps(time.strftime("%Y-%m-%d %H:%M:%S", run["end"])), json.dumps(run["model"]), run["test"],
            json.dumps(run["on"]), ",".join(run["pts"][i] for i in sorted(run["pts"])))
        try:
            k = self.store.add(day, text)
        except OSError as e:
            print("history: cannot write in %s: %s" % (self.store.dir, e))
            return
        self.publish(None, json.dumps({"t": "saved", "day": day, "k": k}))

    def follow(self, hb):
        busy = bool(hb.get("busy"))
        cur = hb.get("point", -1) if busy else -1
        if busy and self.run is None:
            self.run = {"start": time.localtime(), "model": hb.get("model") or "", "test": 1 if hb.get("test") else 0,
                        "on": hb.get("on") or [], "pts": {}}
        if self.current >= 0 and cur != self.current:
            threading.Timer(SETTLE_S, self.finished, args=(self.current, self.run)).start()
        self.current = cur
        if not busy and self.run is not None:
            self.run["end"] = time.localtime()
            threading.Timer(SETTLE_S + 0.5, self.save, args=(self.run,)).start()
            self.run = None

    def unsubscribe(self, q):
        with self.lock:
            if q in self.subs:
                self.subs.remove(q)

    def line(self, raw):
        """One line from the machine."""
        try:
            text = raw.decode("utf-8").strip()
            if not text:
                return
            o = json.loads(text)
            kind = o.get("t")
        except (UnicodeDecodeError, ValueError, AttributeError):
            self.link["bad"] += 1
            return
        if kind == "hb":
            key = "hb"
            self.follow(o)
        elif kind == "pt" and isinstance(o.get("i"), int):
            key = "pt:%d" % o["i"]
        else:
            return
        self.last_rx = time.monotonic()
        self.link["lines"] += 1
        if self.record:
            self.record.write(text + "\n")
            self.record.flush()
        self.publish(key, text)

    def set_link(self, **kw):
        self.link.update(kw)
        self.tick()

    def tick(self):
        self.link["age_ms"] = None if self.last_rx is None else int((time.monotonic() - self.last_rx) * 1000)
        self.publish("link", json.dumps(self.link))


def find_port():
    from serial.tools import list_ports
    found = [p for p in list_ports.comports()
             if p.vid in USB_UART_VIDS and not (p.vid == 0x1A86 and p.pid == CH343_PID)]
    if len(found) == 1:
        return found[0].device, None
    others = ", ".join("%s (%s)" % (p.device, p.description) for p in list_ports.comports() if p.vid != ESPRESSIF_VID)
    if not found:
        return None, "No USB-UART adapter found" + (" (ports: %s)" % others if others else "")
    return None, "Several adapters: %s - start with --port" % ", ".join(p.device for p in found)


def serial_loop(hub, port, baud):
    import serial
    while True:
        dev, err = (port, None) if port else find_port()
        if not dev:
            hub.set_link(open=False, port=None, err=err)
            time.sleep(2)
            continue
        try:
            s = serial.Serial(dev, baud, timeout=0.2)
        except (serial.SerialException, OSError) as e:
            hub.set_link(open=False, port=dev, err="%s: %s" % (dev, e))
            time.sleep(2)
            continue
        hub.set_link(open=True, port=dev, err=None)
        print("reading %s at %d baud" % (dev, baud))
        buf = b""
        try:
            while True:
                buf += s.read(8192)
                *lines, buf = buf.split(b"\n")
                for ln in lines:
                    hub.line(ln)
                if len(buf) > 65536:  # no line end: not our data (baud?)
                    buf = b""
                    hub.link["bad"] += 1
        except (serial.SerialException, OSError) as e:
            hub.set_link(open=False, port=dev, err="%s lost: %s" % (dev, e))
            print("%s lost: %s" % (dev, e))
        finally:
            try:
                s.close()
            except Exception:
                pass
        time.sleep(1)


def replay_loop(hub, path, speed):
    hub.set_link(mode="replay", open=True, port=os.path.basename(path), err=None)
    hb = None
    while True:
        with open(path, "rb") as f:
            for raw in f:
                if b'"t":"wait"' in raw:
                    left = json.loads(raw)["ms"] / 1000.0 / speed
                    while left > 0:  # the hb goes on during a long wait, as from the machine
                        time.sleep(min(left, 0.5))
                        left -= 0.5
                        if hb and left > 0:
                            hub.line(hb)
                else:
                    if b'"t":"hb"' in raw:
                        hb = raw
                    hub.line(raw)


def tick_loop(hub):
    while True:
        time.sleep(1)
        hub.tick()


class Server(ThreadingHTTPServer):
    daemon_threads = True
    # On Windows SO_REUSEADDR lets a second chart_web take the same port without an error: the page then
    # still talks to the first one. One port, one copy: the second one stops with a message.
    allow_reuse_address = os.name != "nt"

    def server_bind(self):
        if os.name == "nt":
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def handler(hub):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def send(self, body, ctype, extra=None):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(body)))
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def history(self, path, q):
            """/history/days, /history/list?day=, /history/run?day=&k=, /history/csv?day="""
            store = hub.store
            if path == "/history/days":
                days = store.days() if store else []
                return self.send(json.dumps({"dir": store.dir if store else None, "days": days}).encode(),
                                 "application/json")
            day = q.get("day", [""])[0]
            if store is None or not DAY_RE.match(day):
                return self.send_error(404)
            if path == "/history/list":
                return self.send(json.dumps({"day": day, "rows": store.rows(day)}).encode(), "application/json")
            if path == "/history/run":
                try:
                    line = store.get(day, int(q.get("k", ["-1"])[0]))
                except ValueError:
                    line = None
                return self.send(line.encode(), "application/json") if line else self.send_error(404)
            if path == "/history/csv":
                return self.send(store.csv(day).encode("utf-8"), "text/csv; charset=utf-8",
                                 {"Content-Disposition": 'attachment; filename="presses_%s.csv"' % day})
            self.send_error(404)

        def do_GET(self):
            u = urlsplit(self.path)
            path = u.path
            if path.startswith("/history/"):
                return self.history(path, parse_qs(u.query))
            if path in ("/", "/index.html"):
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    body = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif path == "/events":
                self.events()
            elif path == "/state":
                q, first = hub.subscribe()
                hub.unsubscribe(q)
                body = ("[" + ",".join(first) + "]").encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_error(404)

        def events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            q, first = hub.subscribe()
            try:
                for line in first:
                    self.wfile.write(b"data: " + line.encode() + b"\n\n")
                self.wfile.flush()
                while True:
                    try:
                        line = q.get(timeout=15)
                        self.wfile.write(b"data: " + line.encode() + b"\n\n")
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            finally:
                hub.unsubscribe(q)

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", help="COM port of the adapter (default: the USB-UART adapter found)")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--http", type=int, default=8080, help="port of the web page")
    ap.add_argument("--lan", action="store_true", help="serve other PCs of the network too")
    ap.add_argument("--replay", metavar="FILE", help="a recorded stream instead of the machine")
    ap.add_argument("--speed", type=float, default=1.0, help="--replay: faster (2) or slower (0.5)")
    ap.add_argument("--record", metavar="FILE", help="write every line from the machine to FILE")
    ap.add_argument("--history", metavar="DIR",
                    help="keep every run in DIR (default %s; with --replay only if given)" % DEFAULT_HISTORY)
    ap.add_argument("--no-history", action="store_true", help="do not keep the runs")
    ap.add_argument("--no-browser", action="store_true", help="do not open the page")
    a = ap.parse_args()

    hub = Hub()
    host = "0.0.0.0" if a.lan else "127.0.0.1"
    try:  # first, so a second copy stops before it touches the COM port or the history
        srv = Server((host, a.http), handler(hub))
    except OSError as e:
        print("Port %d is taken (%s): chart_web is already running." % (a.http, e.strerror or e))
        print("Close the other chart_web window first (only one can read the machine), then start this again.")
        raise SystemExit(1)
    if a.record:
        hub.record = open(a.record, "a", encoding="utf-8")
    keep = None if a.no_history else a.history or (None if a.replay else DEFAULT_HISTORY)
    if keep:
        try:
            os.makedirs(keep, exist_ok=True)
            hub.store = Store(keep)
            print("history: %s (%d runs read back for the earlier presses)" % (keep, hub.reload()))
        except OSError as e:
            print("history: cannot use %s: %s - the runs are not kept" % (keep, e))
    if a.replay:
        threading.Thread(target=replay_loop, args=(hub, a.replay, a.speed), daemon=True).start()
    else:
        try:
            import serial  # noqa: F401
        except ImportError:
            raise SystemExit("pyserial is missing: pip install pyserial")
        threading.Thread(target=serial_loop, args=(hub, a.port, a.baud), daemon=True).start()
    threading.Thread(target=tick_loop, args=(hub,), daemon=True).start()

    url = "http://localhost:%d" % a.http
    print("page: %s%s" % (url, "  (other PCs: http://<this PC's IP>:%d)" % a.http if a.lan else ""))
    print("Ctrl+C to stop")
    if not a.no_browser:
        webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
