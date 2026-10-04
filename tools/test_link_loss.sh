#!/usr/bin/env bash
# Perte de liaison : l'émulateur est figé pendant que le driver est connecté. Les commandes doivent
# passer en Alert, puis l'arrêt doit être renvoyé quand la liaison revient (environ 30 s).
# Voir common.sh pour les variables (DRIVER, PORT, FAST).
PORT=${PORT:-7651}
source "$(dirname "$0")/common.sh"

start_fw "$OUT/fw.log"
start_server 60
check "connecté" "connect"
enable_debug

step "Émulateur figé"
kill -STOP $FW
$S "$DEV.TELESCOPE_MOTION_NS.MOTION_NORTH=On"; sleep 3
check "déplacement en Alert" '[ "$(state TELESCOPE_MOTION_NS)" = Alert ]'
$S "$DEV.TELESCOPE_TIMED_GUIDE_NS.TIMED_GUIDE_N=500"; sleep 4
check "impulsion en Alert" '[ "$(state TELESCOPE_TIMED_GUIDE_NS)" = Alert ]'
check "vitesse de suivi en Alert" '[ "$(state TELESCOPE_TRACK_RATE)" = Alert ]'

step "Émulateur relancé"
kill -CONT $FW; sleep 4
check "commande renvoyée" 'grep -q "Resending the last command" $OUT/msgs.log'
check "monture arrêtée, suivi conservé" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'
check "vitesse de suivi à Ok" '[ "$(state TELESCOPE_TRACK_RATE)" = Ok ]'

finish
