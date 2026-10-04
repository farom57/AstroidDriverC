#!/usr/bin/env python3
"""Client INDI qui enregistre les messages du driver (LOG_*, messages des propriétés).

Usage : sniff.py <port indiserver> <fichier de sortie> <durée max en s>
"""
import socket, sys, re, time
s = socket.create_connection(("localhost", int(sys.argv[1])))
s.sendall(b'<getProperties version="1.7"/>')
buf = b""; out = open(sys.argv[2], "w")
s.settimeout(1)
end = time.time() + float(sys.argv[3])
while time.time() < end:
    try: d = s.recv(65536)
    except socket.timeout: continue
    if not d: break
    buf += d
    for m in re.findall(rb'message="([^"]*)"', buf): out.write(m.decode(errors="replace") + "\n")
    out.flush(); buf = buf[buf.rfind(b">")+1:]
