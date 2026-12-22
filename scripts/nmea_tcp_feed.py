"""Serve the receiver's NMEA from the Pi logger's file to TCP clients (live view from another machine).

scripts/pi_monitor.py owns the serial port and writes '<UTC ISO> <sentence>' lines to
~/glonassl1/logs/monitor_<UTC date>.log.  This follows the newest such file (across the UTC-midnight
switch), strips the timestamp and sends every '$...' line to each connected client, so a viewer elsewhere
can connect:   python scripts/nmea_map.py --tcp <pi>:10110

    python3 scripts/nmea_tcp_feed.py [--bind HOST] [--port 10110] [--backlog-from HH:MM:SS] [--logs GLOB]

--bind defaults to the Pi's Tailscale address (tailscale ip -4) so the stream stays on the tailnet.
--backlog-from sends the current file's lines from that UTC time on to each new client first.
--logs follows the newest file (by modification time) matching GLOB instead, e.g. '~/logs/receiver_*.log'
(same '<UTC ISO> <sentence>' lines; a new file after a reboot is picked up).
"""
import argparse, glob, os, select, shutil, socket, subprocess, threading, time

LOGS = os.path.expanduser("~/glonassl1/logs")
PATTERN = [None]  # --logs: a glob, newest by modification time (None: LOGS/monitor_*.log, newest by name)
PRUNE_S = 5.0  # while the log is quiet: how often viewers that have gone away are dropped
clients, lock = [], threading.Lock()


def newest():
    if PATTERN[0]:
        files = glob.glob(os.path.expanduser(PATTERN[0]))
        return max(files, key=os.path.getmtime) if files else None
    files = sorted(glob.glob(os.path.join(LOGS, "monitor_*.log")))
    return files[-1] if files else None


def sentence(line):
    i = line.find("$")
    return (line[i:].rstrip("\r\n") + "\r\n").encode("ascii", "replace") if i >= 0 else None


def broadcast(data):
    with lock:
        for c in list(clients):
            try:
                c.sendall(data)
            except OSError:
                clients.remove(c)
                c.close()


def prune():
    """Drop the clients that have gone away.  Viewers never send (whatever one sends is discarded), so a readable
    socket that gives b'' or an error is closed.  A broadcast finds them too, but a quiet log broadcasts nothing:
    a viewer reconnecting through a relay then left one open connection per attempt until accept() failed with
    'Too many open files'."""
    with lock:
        if not clients:
            return
        readable, _, _ = select.select(clients, [], [], 0)
        for c in readable:
            try:
                gone = c.recv(4096) == b""
            except OSError:
                gone = True
            if gone:
                clients.remove(c)
                c.close()


def follow():
    path, fh = None, None
    pruned = time.monotonic()
    while True:
        p = newest()
        if p != path:
            if fh:
                fh.close()
            path, fh = p, open(p, "r", encoding="ascii", errors="replace") if p else None
            if fh and path == first_path[0]:
                fh.seek(0, os.SEEK_END)  # the file that existed at start: only new lines
        line = fh.readline() if fh else ""
        if not line:
            if time.monotonic() - pruned > PRUNE_S:
                prune()
                pruned = time.monotonic()
            time.sleep(0.2)
            continue
        s = sentence(line)
        if s:
            broadcast(s)


def backlog(t0):
    out = []
    p = newest()
    if not (p and t0):
        return out
    for line in open(p, "r", encoding="ascii", errors="replace"):
        if line[11:19] >= t0:
            s = sentence(line)
            if s:
                out.append(s)
    return out


def start():
    """Follow the newest log from its current end on (a thread)."""
    first_path[0] = newest()
    threading.Thread(target=follow, daemon=True).start()


def accept_loop(srv, backlog_from=None):
    while True:
        c, addr = srv.accept()
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            for s in backlog(backlog_from):
                c.sendall(s)
        except OSError:
            c.close()
            continue
        prune()
        with lock:
            clients.append(c)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bind")
    ap.add_argument("--port", type=int, default=10110)
    ap.add_argument("--backlog-from")
    ap.add_argument("--logs", help="follow the newest file matching this glob (by modification time)")
    a = ap.parse_args()
    PATTERN[0] = a.logs
    if not a.bind and not shutil.which("tailscale"):
        ap.error("--bind HOST is needed without Tailscale: this stream has no password, so pick a private address")
    host = a.bind or subprocess.run(["tailscale", "ip", "-4"], capture_output=True, text=True).stdout.split()[0]
    start()
    srv = socket.create_server((host, a.port))
    print(f"serving NMEA on {host}:{a.port}", flush=True)
    accept_loop(srv, a.backlog_from)


first_path = [None]
if __name__ == "__main__":
    main()
