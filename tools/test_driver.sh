#!/usr/bin/env bash
# Test de bout en bout du driver contre l'émulateur du firmware (environ 2 min).
# Voir common.sh pour les variables (DRIVER, PORT, FAST).
source "$(dirname "$0")/common.sh"

start_fw "$OUT/fw.log" --boot-delay=6
start_server 220

step "Connexion (carte muette 6 s au démarrage, comme sur l'USB)"
check "connecté" "connect"
check "suivi sidéral à la connexion" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ]'
check "4 vitesses de déplacement" '[ $($G "$DEV.TELESCOPE_SLEW_RATE.*" | wc -l) -eq 4 ]'
enable_debug
# Lieu non réglé : les cibles des GOTO peuvent être sous l'horizon (voir test_limits.sh)
$S "$DEV.LIMITS_PROTECTION.LIMITS_OFF=On"

step "AUX"
$S "$DEV.AUX.AUX_1=10;AUX_2=20;AUX_3=0"; sleep 1
check "AUX appliqué" 'grep -q "aux=10,20,0" $OUT/fw.log && [ "$(state AUX)" = Ok ]'
check "le suivi continue" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ]'

step "Octet 0x55 dans chaque trame (AUX_1 = 85)"
$S "$DEV.AUX.AUX_1=85;AUX_2=20;AUX_3=0"; sleep 8
check "lectures valides" '[ "$(state EQUATORIAL_EOD_COORD)" = Ok ] && [ "$(state AUX)" = Ok ]'

step "Déplacement manuel"
$S "$DEV.TELESCOPE_SLEW_RATE.SLEW_CENTERING=On"
$S "$DEV.TELESCOPE_MOTION_NS.MOTION_NORTH=On"; sleep 1
check "DE à 10x" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 10 ] || [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = -10 ]'
$S "$DEV.TELESCOPE_MOTION_NS.MOTION_NORTH=Off"; sleep 0.5
check "arrêt" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'

step "Sync"
$S "$DEV.ON_COORD_SET.SYNC=On"; $S "$DEV.EQUATORIAL_EOD_COORD.RA=5;DEC=20"; sleep 1.5
check "DEC = 20" '[ "$($G $DEV.EQUATORIAL_EOD_COORD.DEC)" = 20 ]'

# goto <RA h> <DEC °> <délai max s> : attend « GOTO successful » et vérifie la position (< 20")
goto() {
    local n=$(grep -c "GOTO successful" $OUT/msgs.log) t
    $S "$DEV.EQUATORIAL_EOD_COORD.RA=$1;DEC=$2"
    for t in $(seq $3); do
        sleep 1
        [ $(grep -c "GOTO successful" $OUT/msgs.log) -gt $n ] && break
    done
    local ra=$($G $DEV.EQUATORIAL_EOD_COORD.RA) de=$($G $DEV.EQUATORIAL_EOD_COORD.DEC)
    check "terminé en ${t}s (max $3), écart RA/DEC < 20\"" \
        "[ $(grep -c 'GOTO successful' $OUT/msgs.log) -gt $n ] && awk 'BEGIN{exit !((($ra-$1)*15*3600)^2 < 400 && (($de-$2)*3600)^2 < 400)}'"
}
step "GOTO court (30')"
$S "$DEV.ON_COORD_SET.TRACK=On"
goto 5 20.5 30
step "GOTO de 30°"
goto 6 40 60

step "Guidage"
$S "$DEV.TELESCOPE_TIMED_GUIDE_NS.TIMED_GUIDE_N=500"; sleep 1.5
$S "$DEV.TELESCOPE_TIMED_GUIDE_WE.TIMED_GUIDE_W=500"; sleep 1.5
check "impulsions terminées" '[ "$(state TELESCOPE_TIMED_GUIDE_NS)" = Idle ] && [ "$(state TELESCOPE_TIMED_GUIDE_WE)" = Idle ]'
check "retour au suivi" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'
# Issue #1 : sans relecture bloquante, une impulsion de 70 ms ne doit plus durer ~200 ms
for p in 70 70 70; do $S "$DEV.TELESCOPE_TIMED_GUIDE_WE.TIMED_GUIDE_E=$p"; sleep 0.7; done
# Durée vue par le driver (fin d'envoi du début → fin d'envoi de la fin) : l'émulateur lit les
# commandes entre deux trames de statut, ses horodatages ont ~60 ms de gigue
check "impulsions de 70 ms : 60 à 100 ms" \
    "grep -o 'RA axis stopped, pulse lasted [0-9]* ms' $OUT/msgs.log | tail -3 | awk '{d=\$(NF-1); printf \"%s ms \", d; if(d<60||d>100) bad=1; n++} END{print \"\"; exit bad || n<3}' >&2"
check "retour au suivi après les impulsions courtes" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ]'

step "Focuser : 100 pas à 50 pas/s"
$S "$DEV.FOCUS_MOTION.FOCUS_OUTWARD=On"
$S "$DEV.REL_FOCUS_POSITION.FOCUS_RELATIVE_POSITION=100"; sleep 3
dur=$(grep CMD $OUT/fw.log | awk '/focus=-50/{t=$1} t && /focus=0 /{print $1-t; exit}')
check "durée ${dur:-?}s (2 s attendues)" "[ -n '$dur' ] && awk 'BEGIN{exit !($dur > 1.8 && $dur < 2.3)}'"
check "REL_FOCUS_POSITION à Ok" '[ "$(state REL_FOCUS_POSITION)" = Ok ]'

step "Focuser : sens inversé et abort"
$S "$DEV.FOCUS_REVERSE_MOTION.INDI_ENABLED=On"
$S "$DEV.REL_FOCUS_POSITION.FOCUS_RELATIVE_POSITION=1000"; sleep 1
check "sens inversé" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" focus)" = 50 ]'
$S "$DEV.FOCUS_ABORT_MOTION.ABORT=On"; sleep 1
check "arrêt" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" focus)" = 0 ]'
$S "$DEV.FOCUS_REVERSE_MOTION.INDI_DISABLED=On"

step "Déconnexion pendant un GOTO"
$S "$DEV.EQUATORIAL_EOD_COORD.RA=10;DEC=60"; sleep 3
$S "$DEV.CONNECTION.DISCONNECT=On"; sleep 2
check "déconnecté" '[ "$($G $DEV.CONNECTION.CONNECT)" = Off ]'
check "GOTO arrêté, suivi conservé" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'

step "Reconnexion"
stop_fw; start_fw "$OUT/fw2.log"
check "connecté" "connect"
sleep 3
check "le GOTO ne reprend pas" 'grep -q CMD $OUT/fw2.log && ! grep CMD $OUT/fw2.log | grep -vq "ha=1 de=0 "'
check "monture au repos (pas en SLEWING)" '[ "$(state EQUATORIAL_EOD_COORD)" != Busy ]'
$S "$DEV.CONNECTION.DISCONNECT=On"; sleep 1

step "Journal du driver"
check "aucun warning ni erreur" '[ -s $OUT/msgs.log ] && ! grep -iE "\[(WARNING|ERROR)\]" $OUT/msgs.log | grep -v "Collision protection off" | grep -q .'
[ -z "$FAST" ] && echo "   (resynchronisations de trame : $(grep -c 'resync' $OUT/msgs.log))"

finish
