# Fonctions communes aux tests du driver contre l'émulateur du firmware (à sourcer).
#
# Variables :
#   DRIVER  binaire du driver (par défaut : le plus récent de ../build et ../../.claude/build/driver)
#   PORT    port de l'indiserver de test (par défaut 7650)
#   FAST=1  émulateur sans rythme 9600 bauds (plus rapide, ne teste pas la resynchronisation)
# Les journaux (fw*.log, msgs.log, srv.log) restent dans $OUT, affiché à la fin.

TOOLS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(dirname "$TOOLS")
if [ -z "$DRIVER" ]; then
    DRIVER=$(ls -t "$REPO/build/indi_astroidc_telescope" "$REPO/../.claude/build/driver/indi_astroidc_telescope" 2>/dev/null | head -1)
    [ -n "$DRIVER" ] && DRIVER=$(realpath "$DRIVER")
fi
[ -x "$DRIVER" ] || { echo "Driver introuvable : compiler, ou passer DRIVER=<binaire>"; exit 2; }
for cmd in socat indiserver indi_setprop indi_getprop python3; do
    command -v $cmd >/dev/null || { echo "$cmd introuvable"; exit 2; }
done

PORT=${PORT:-7650}
OUT=$(mktemp -d /tmp/astroid-test.XXXXXX)
# Config du driver (Astroid_config.xml) dans un HOME temporaire : les tests ne lisent ni ne modifient
# celle de l'utilisateur (le driver l'enregistre, par exemple quand on change la zone autorisée)
export HOME=$OUT/home; mkdir -p $HOME/.indi
DEV=Astroid
S="indi_setprop -p $PORT"
G="indi_getprop -p $PORT -1"
FAILS=0
FW_OPTS=$([ -n "$FAST" ] && echo --fast)

cleanup() {
    kill $SOCAT $FW $SRV $SNIFF 2>/dev/null
    wait 2>/dev/null
    echo "Journaux : $OUT"
}
trap cleanup EXIT

step()  { echo "== $1"; }
ok()    { echo "   OK     $1"; }
fail()  { echo "   ÉCHEC  $1"; FAILS=$((FAILS + 1)); }
check() { if eval "$2"; then ok "$1"; else fail "$1"; fi; }   # check <description> <condition>

# Paire de pty : l'émulateur sur ttyFW, le driver sur ttyDRV. Le driver ouvre le port en mode
# exclusif (TIOCEXCL), qui survit à la fermeture d'un pty : il faut une nouvelle paire pour
# chaque connexion.
start_fw() {   # start_fw <fichier de log> [options de fake_fw.py]
    socat pty,raw,echo=0,link=$OUT/ttyFW pty,raw,echo=0,link=$OUT/ttyDRV & SOCAT=$!
    for i in $(seq 20); do [ -e "$OUT/ttyFW" ] && break; sleep 0.1; done
    python3 "$TOOLS/fake_fw.py" "$OUT/ttyFW" $FW_OPTS "${@:2}" > "$1" 2>&1 & FW=$!
    sleep 0.3
}
stop_fw() { kill $FW $SOCAT 2>/dev/null; wait $FW $SOCAT 2>/dev/null; rm -f "$OUT/ttyFW" "$OUT/ttyDRV"; }

start_server() {   # start_server <durée max d'écoute des messages en s>
    echo "Driver : $DRIVER"
    indiserver -p $PORT "$DRIVER" > "$OUT/srv.log" 2>&1 & SRV=$!
    sleep 1.5
    if [ -z "$($G "$DEV.CONNECTION.CONNECT" 2>/dev/null)" ]; then
        echo "Le driver ne démarre pas :"; grep -vE "startup|listening|snooping" "$OUT/srv.log" | head -5
        exit 2
    fi
    python3 "$TOOLS/sniff.py" $PORT "$OUT/msgs.log" "$1" & SNIFF=$!
    $S "$DEV.DEVICE_AUTO_SEARCH.INDI_DISABLED=On"
    $S "$DEV.DEVICE_PORT.PORT=$OUT/ttyDRV"
}

connect() {
    $S "$DEV.CONNECTION.CONNECT=On"
    # Pendant le Handshake, le driver ne répond pas : indi_getprop échoue, sans gravité
    for i in $(seq 40); do [ "$($G $DEV.CONNECTION.CONNECT 2>/dev/null)" = On ] && return 0; sleep 0.5; done
    return 1
}

enable_debug() {
    $S "$DEV.DEBUG.ENABLE=On"
    $S "$DEV.DEBUG_LEVEL.DBG_DEBUG=On"
    $S "$DEV.LOGGING_LEVEL.LOG_DEBUG=On"
    $S "$DEV.LOG_OUTPUT.CLIENT_DEBUG=On"
}

state() { $G "$DEV.$1._STATE"; }                     # état d'une propriété : Idle/Ok/Busy/Alert
last_cmd() { grep CMD "$1" | tail -1; }               # dernière commande reçue par l'émulateur
cmd_field() { sed -E "s/.* $2=([^ ]+).*/\1/" <<< "$1"; }   # cmd_field "<ligne CMD>" ha|de|focus

finish() {
    echo
    if [ $FAILS -eq 0 ]; then echo "Tous les tests sont passés"; else echo "$FAILS test(s) en échec"; fi
    exit $((FAILS > 0))
}
