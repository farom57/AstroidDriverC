#!/usr/bin/env python3
"""Émulateur minimal du firmware Astroid sur un port série (pty).

Reproduit le protocole de AstroidFirmware/Astroid/com.ino : statut toutes les 100 ms (préambule
0x55 + 56 octets), commandes de 32 octets, trame incomplète jetée après RX_TIMEOUT, trame au
mauvais checksum ignorée. Intègre la position des axes à partir des vitesses reçues.

Usage : fake_fw.py <pty> [--fast] [--boot-delay=<s>] [--state=<fichier>]
  --fast : écrit chaque statut d'un bloc au lieu de l'envoyer octet par octet au rythme de
           9600 bauds (le rythme réel est nécessaire pour tester la resynchronisation des trames).
  --boot-delay : reste muet pendant <s> secondes, comme la vraie carte qui démarre 5 à 6 s
           après le relâchement de DTR à l'ouverture du port USB.
  --state : reprend la position et l'horloge enregistrées dans <fichier> à l'arrêt précédent (SIGTERM),
           comme une carte qui n'a pas redémarré entre deux connexions (UART du Raspberry Pi).
Au démarrage, comme le firmware : compteurs à 0, suivi sidéral en AH, puissances à 1.
Sortie : une ligne par commande reçue, horodatée (« <t> CMD#n ha=… de=… focus=… »).
"""
import os, sys, struct, time, select, termios, tty, json, signal

RX_TIMEOUT = 100 / 2047  # RX_TIMEOUT ticks à UPDATE_FREQ
SIDERAL_RATE = 144 * 3 * 200 / 4 / 86164.  # pas/s à vitesse 1
dev = sys.argv[1]
fast = "--fast" in sys.argv[2:]
boot_delay = next((float(a.split("=", 1)[1]) for a in sys.argv[2:] if a.startswith("--boot-delay=")), 0.)
state_file = next((a.split("=", 1)[1] for a in sys.argv[2:] if a.startswith("--state=")), None)
fd = os.open(dev, os.O_RDWR | os.O_NOCTTY)
tty.setraw(fd)
time.sleep(boot_delay)
termios.tcflush(fd, termios.TCIFLUSH)   # ce qui arrive pendant le démarrage est perdu

pos = {"ha": 0., "de": 0., "focus": 0.}          # en micro-pas (1/64 de pas)
cmd = dict(speed_ha=1., speed_de=0., power_ha=1., power_de=1.,
           aux=(0, 0, 0), bulb=0, speed_focus=0., power_focus=0.)
t0 = last = last_status = time.time()
if state_file and os.path.exists(state_file):
    with open(state_file) as f:
        st = json.load(f)
    pos, t0 = st["pos"], st["t0"]
    cmd.update(speed_ha=st["speed_ha"], speed_de=st["speed_de"])
    # la monture a continué à sa dernière vitesse pendant l'arrêt de l'émulateur
    pos["ha"] += cmd["speed_ha"] * SIDERAL_RATE * 64 * (last - st["saved"])
    pos["de"] += cmd["speed_de"] * SIDERAL_RATE * 64 * (last - st["saved"])

def save_state(*_):
    if state_file:
        with open(state_file, "w") as f:
            json.dump(dict(pos=pos, t0=t0, saved=time.time(),
                           speed_ha=cmd["speed_ha"], speed_de=cmd["speed_de"]), f)
    sys.exit(0)
signal.signal(signal.SIGTERM, save_state)
rx = b""; last_rx = 0.
ncmd = nbad = 0

def status():
    def frac(u): return float((u & 0x3F) << 4)
    u = {k: int(v // 1) for k, v in pos.items()}
    b = struct.pack(">iiiffffffHHHBiff",
                    int((time.time() - t0) * 1000),
                    u["ha"] >> 6, u["de"] >> 6,
                    frac(u["ha"]), frac(u["de"]),
                    cmd["speed_ha"], cmd["speed_de"], cmd["power_ha"], cmd["power_de"],
                    *cmd["aux"], cmd["bulb"],
                    u["focus"] >> 6, frac(u["focus"]), cmd["speed_focus"])
    assert len(b) == 55
    return b"\x55" + b + bytes([sum(b) & 0xFF])

while True:
    r, _, _ = select.select([fd], [], [], 0.01)
    now = time.time()
    dt = now - last; last = now
    pos["ha"] += cmd["speed_ha"] * SIDERAL_RATE * 64 * dt
    pos["de"] += cmd["speed_de"] * SIDERAL_RATE * 64 * dt
    pos["focus"] += cmd["speed_focus"] * 64 * dt
    if r:
        rx += os.read(fd, 256); last_rx = now
    if rx and now - last_rx > RX_TIMEOUT:   # trame incomplète jetée, comme le firmware
        rx = b""
    while len(rx) >= 32:
        f, rx = rx[:32], rx[32:]
        if sum(f[:31]) & 0xFF != f[31]:
            nbad += 1; print(f"checksum NOK #{nbad}", flush=True); continue
        sh, sd, ph, pd, a1, a2, a3, bulb, sf, pf = struct.unpack(">ffffHHHBff", f[:31])
        cmd.update(speed_ha=sh, speed_de=sd, power_ha=ph, power_de=pd,
                   aux=(a1, a2, a3), bulb=bulb, speed_focus=sf, power_focus=pf)
        ncmd += 1
        print(f"{time.time():.3f} CMD#{ncmd} ha={sh:g} de={sd:g} focus={sf:g} pwr={ph:g}/{pd:g}/{pf:g} aux={a1},{a2},{a3}", flush=True)
    if now - last_status >= 0.1:
        last_status = now
        if not fast:   # octet par octet, ~1,04 ms chacun comme à 9600 bauds
            for byte in status():
                os.write(fd, bytes([byte])); time.sleep(0.00104)
        else:
            os.write(fd, status())
