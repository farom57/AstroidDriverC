#!/usr/bin/env bash
# Test de bout en bout du suivi de satellites contre l'émulateur du firmware (environ 9 min).
# Voir common.sh pour les variables (DRIVER, PORT, FAST).
#
# Le lieu d'observation est choisi pour que l'ISS (éléments de tools/sat_data, quelle que soit leur
# date) y passe au méridien peu après le début de chaque partie : le test ne dépend pas de l'heure.
source "$(dirname "$0")/common.sh"

SC=$(dirname "$DRIVER")/sat_check
[ -x "$SC" ] || { echo "sat_check introuvable à côté du driver ($SC)"; exit 2; }
DATA=$TOOLS/sat_data

step "Calcul SGP4 (sans le driver)"
check "jeu de vérification de Vallado" "$SC verify $DATA/SGP4-VER.TLE $DATA/tcppver.out > $OUT/verify.log"
check "même orbite en TLE, OMM KVN, XML et JSON (< 1 m)" "$SC same $DATA/iss.tle $DATA/iss.kvn $DATA/iss.xml $DATA/iss.json > $OUT/same.log"

start_fw "$OUT/fw.log"
start_server 700
check "connecté" "connect"
enable_debug
# Le lieu change à chaque partie, parfois dans l'hémisphère sud : les changements de côté du pilier y
# passent sous l'horizon (près du pôle nord). La zone autorisée est testée par test_limits.sh.
$S "$DEV.LIMITS_PROTECTION.LIMITS_OFF=On"
check "propriétés satellite définies" '[ -n "$($G $DEV.SAT_TRACKING_STAT.SAT_TRACK)" ] && [ -n "$($G $DEV.SAT_SEGMENT.SAT_BEFORE_MERIDIAN)" ]'

num() { $G "$DEV.$1"; }
near() { awk "BEGIN{d=($1)-($2); exit !(d < 0 ? -d <= $3 : d <= $3)}"; }   # near <a> <b> <tolérance>
iso() { date -u -d "@$(( $(date +%s) + $1 ))" +%Y-%m-%dT%H:%M:%S; }       # iso <secondes à partir de maintenant>

# set_site <secondes avant le méridien> : place l'observateur, puis synchronise la monture sur la
# position du satellite 30 s plus tard (le pré-positionnement est alors court)
set_site() {
    read LAT LON <<< "$($SC site-for-pass $DATA/iss.json $1 3)"
    $S "$DEV.GEOGRAPHIC_COORD.LAT=$LAT;LONG=$LON;ELEV=100"; sleep 1
    local l=$($SC look $DATA/iss.json $LAT $LON 100 "$(iso 30)")
    local ra=$(sed -E 's/.* ra=([^ ]+).*/\1/' <<< "$l") de=$(sed -E 's/.* de=([^ ]+).*/\1/' <<< "$l")
    $S "$DEV.ON_COORD_SET.SYNC=On"; $S "$DEV.EQUATORIAL_EOD_COORD.RA=$ra;DEC=$de"; sleep 1
    PASS=$($SC pass $DATA/iss.json $LAT $LON 100 "$(iso 0)")
    echo "   lieu $LAT $LON : $(head -1 <<< "$PASS")"
}
# wait_msg <motif> <délai max s> : attend un message du driver
wait_msg() { local t; for t in $(seq $2); do grep -q "$1" $OUT/msgs.log && return 0; sleep 1; done; return 1; }
# max_error <durée s> : plus grand écart de suivi (arcmin) relevé chaque seconde
max_error() {
    local m=0 e i
    for i in $(seq $1); do e=$(num SAT_INFO.SAT_ERROR); m=$(awk "BEGIN{print ($e > $m) ? $e : $m}"); sleep 1; done
    echo $m
}

step "Erreurs"
$S "$DEV.SAT_TLE_TEXT.TLE=ceci n'est pas une orbite"; sleep 1
check "orbite invalide refusée (Alert)" '[ "$(state SAT_TLE_TEXT)" = Alert ]'
$S "$DEV.SAT_TRACKING_STAT.SAT_TRACK=On"; sleep 1
check "suivi impossible sans orbite (Alert)" '[ "$(state SAT_TRACKING_STAT)" = Alert ]'

step "Avant le méridien, orbite en OMM JSON (séquence de KStars : orbite, fenêtre, suivi)"
set_site 120
$S "$DEV.SAT_SEGMENT.SAT_BEFORE_MERIDIAN=On"
$S "$DEV.SAT_TLE_TEXT.TLE=$(tr -d '\n' < $DATA/iss.json)"; sleep 1
check "orbite acceptée (Ok)" '[ "$(state SAT_TLE_TEXT)" = Ok ] && grep -q "loaded (OMM JSON)" $OUT/msgs.log'
SET_S=$(grep -oE 'set_s=[-0-9.]+' <<< "$PASS" | cut -d= -f2)
$S "$DEV.SAT_PASS_WINDOW.SAT_PASS_WINDOW_START=$(iso $(( ${SET_S%.*} + 60 )));SAT_PASS_WINDOW_END=$(iso $(( ${SET_S%.*} + 120 )))"; sleep 1
$S "$DEV.SAT_TRACKING_STAT.SAT_TRACK=On"; sleep 2
check "aucun passage dans la fenêtre (Alert)" '[ "$(state SAT_TRACKING_STAT)" = Alert ] && grep -q "no pass of" $OUT/msgs.log'
$S "$DEV.SAT_PASS_WINDOW.SAT_PASS_WINDOW_START=$(iso 0);SAT_PASS_WINDOW_END=$(iso 60)"; sleep 1
check "fenêtre acceptée (Ok)" '[ "$(state SAT_PASS_WINDOW)" = Ok ]'
$S "$DEV.SAT_TRACKING_STAT.SAT_TRACK=On"; sleep 1
check "suivi démarré (Busy), pilier ouest ou est" '[ "$(state SAT_TRACKING_STAT)" = Busy ] && grep -qE "Tracking ISS .*\(meridian\), pier (west|east)" $OUT/msgs.log'
check "le satellite arrive au point de départ" 'wait_msg "is at the start point" 60'
sleep 10
err=$(max_error 20)
check "écart de suivi ${err}' (< 6')" "near $err 0 6"
spd=$(num SAT_INFO.SAT_SPEED)
check "vitesse apparente ${spd}°/s plausible pour l'ISS" "near $spd 0.6 0.55"
ra=$(num EQUATORIAL_EOD_COORD.RA); de=$(num EQUATORIAL_EOD_COORD.DEC)
l=$($SC look $DATA/iss.json $LAT $LON 100 "$(iso 0)")
lra=$(sed -E 's/.* ra=([^ ]+).*/\1/' <<< "$l"); lde=$(sed -E 's/.* de=([^ ]+).*/\1/' <<< "$l")
check "position de la monture = position calculée par sat_check (< 1°)" \
    "awk 'BEGIN{d=(($ra)-($lra))*15; d-=360*int(d/360); if(d>180)d-=360; if(d<-180)d+=360; exit !(d*d*cos(($lde)*3.14159/180)^2 + (($de)-($lde))^2 < 1)}'"
check "arrêt au méridien" 'wait_msg "stopped: meridian reached" 150'
sleep 1
check "SAT_TRACKING_STAT revenu à Halt" '[ "$($G $DEV.SAT_TRACKING_STAT.SAT_HALT)" = On ] && [ "$(state SAT_TRACKING_STAT)" = Idle ]'
check "retour au suivi sidéral" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'

step "Après le méridien, orbite en TLE (3 lignes séparées par des retours à la ligne)"
set_site 90
MARK=$(( $(wc -l < $OUT/msgs.log) + 1 ))
wait_msg2() { local t; for t in $(seq $2); do tail -n +$MARK $OUT/msgs.log | grep -q "$1" && return 0; sleep 1; done; return 1; }
$S "$DEV.SAT_SEGMENT.SAT_AFTER_MERIDIAN=On"
# indi_setprop coupe les valeurs au premier retour à la ligne : envoi direct, comme KStars
python3 - $PORT "$DEV" $DATA/iss.tle <<'PY'
import socket, sys
from xml.sax.saxutils import escape
s = socket.create_connection(("localhost", int(sys.argv[1])))
s.sendall(('<newTextVector device="%s" name="SAT_TLE_TEXT"><oneText name="TLE">%s</oneText></newTextVector>'
           % (sys.argv[2], escape(open(sys.argv[3]).read().strip()))).encode())
s.close()
PY
sleep 1
check "TLE accepté (Ok)" '[ "$(state SAT_TLE_TEXT)" = Ok ] && grep -q "loaded (TLE)" $OUT/msgs.log'
$S "$DEV.SAT_PASS_WINDOW.SAT_PASS_WINDOW_START=$(iso 0);SAT_PASS_WINDOW_END=$(iso 60)"; sleep 1
$S "$DEV.SAT_TRACKING_STAT.SAT_TRACK=On"; sleep 1
check "suivi démarré (Busy)" '[ "$(state SAT_TRACKING_STAT)" = Busy ] && tail -n +$MARK $OUT/msgs.log | grep -q "(set), pier"'
# changement de côté du pilier depuis la partie précédente : jusqu'à ~180° à parcourir
check "pré-positionné, en attente" 'wait_msg2 "in position, waiting" 150'
sleep 2
c1=$(last_cmd $OUT/fw.log)
# en place à 3' près, la fin de l'approche se fait à quelques fois la vitesse sidérale au plus
check "quasi immobile pendant l'attente (< 10x)" '[ "$(num SAT_INFO.SAT_START | cut -d. -f1)" -gt 0 ] && near "$(cmd_field "$c1" ha)" 0 10 && near "$(cmd_field "$c1" de)" 0 10'
check "suivi démarré juste après le méridien" 'wait_msg2 "is at the start point" 120'
sleep 10
err=$(max_error 10)
check "écart de suivi ${err}' (< 6')" "near $err 0 6"

step "Corrections pendant le suivi : mode AH/DE"
$S "$DEV.SAT_CORRECTION_MODE.SAT_CORR_AXES=On"
$S "$DEV.GUIDE_RATE.GUIDE_RATE_WE=0.5;GUIDE_RATE_NS=0.5"
$S "$DEV.TELESCOPE_TIMED_GUIDE_NS.TIMED_GUIDE_N=1000"; sleep 1.5
$S "$DEV.TELESCOPE_TIMED_GUIDE_WE.TIMED_GUIDE_W=1000"; sleep 1.5
# 1 s à 0,5x sidéral = 7,52" = 0,125'
check "DE +0,125' ($(num SAT_OFFSETS.SAT_OFF_DE))" 'near "$(num SAT_OFFSETS.SAT_OFF_DE)" 0.125 0.0125'
check "AH +0,125' ($(num SAT_OFFSETS.SAT_OFF_HA))" 'near "$(num SAT_OFFSETS.SAT_OFF_HA)" 0.125 0.0125'
check "impulsions terminées" '[ "$(state TELESCOPE_TIMED_GUIDE_NS)" = Idle ] && [ "$(state TELESCOPE_TIMED_GUIDE_WE)" = Idle ]'
check "suivi satellite toujours actif" '[ "$(state SAT_TRACKING_STAT)" = Busy ]'
$S "$DEV.SAT_OFFSETS_RESET.SAT_OFFSETS_RESET=On"; sleep 1
check "remise à zéro" 'for e in HA DE CLOCK PLANE; do near "$(num SAT_OFFSETS.SAT_OFF_$e)" 0 0.0001 || exit 1; done'

step "Corrections pendant le suivi : mode orbite (joystick O = avance)"
$S "$DEV.SAT_CORRECTION_MODE.SAT_CORR_ORBIT=On"
$S "$DEV.TELESCOPE_SLEW_RATE.SLEW_CENTERING=On"
spd=$(num SAT_INFO.SAT_SPEED)
t1=$(date +%s.%N); $S "$DEV.TELESCOPE_MOTION_WE.MOTION_WEST=On"; sleep 2
$S "$DEV.TELESCOPE_MOTION_WE.MOTION_WEST=Off"; t2=$(date +%s.%N); sleep 1
# 10x sidéral en AH = 0,0418°·cos(DE)/s sur le ciel, converti en secondes d'horloge à la vitesse
# apparente du satellite ; ouest = en avance
dec=$(num EQUATORIAL_EOD_COORD.DEC)
expect=$(awk "BEGIN{print ($t2-$t1) * 10 * 15.041/3600 * cos(($dec)*3.14159265/180) / $spd}")
clk=$(num SAT_OFFSETS.SAT_OFF_CLOCK)
check "horloge +${expect}s attendues ($clk) à 20 %" 'near "$clk" $expect "$(awk "BEGIN{print 0.2*$expect}")"'
check "AH/DE inchangés" 'near "$(num SAT_OFFSETS.SAT_OFF_HA)" 0 0.0001 && near "$(num SAT_OFFSETS.SAT_OFF_DE)" 0 0.0001'
$S "$DEV.TELESCOPE_TIMED_GUIDE_NS.TIMED_GUIDE_N=2000"; sleep 3
check "N : plan décalé ($(num SAT_OFFSETS.SAT_OFF_PLANE) km)" '! near "$(num SAT_OFFSETS.SAT_OFF_PLANE)" 0 0.0005'
sleep 3
err=$(max_error 5)
check "le suivi reste précis après les corrections (${err}' < 6')" "near $err 0 6"
$S "$DEV.SAT_OFFSETS_RESET.SAT_OFFSETS_RESET=On"; sleep 1

step "Corrections pendant le suivi : mode hybride (AH/DE projetés sur l'orbite)"
$S "$DEV.SAT_CORRECTION_MODE.SAT_CORR_HYBRID=On"
$S "$DEV.TELESCOPE_TIMED_GUIDE_NS.TIMED_GUIDE_N=2000"; sleep 2.5
$S "$DEV.TELESCOPE_TIMED_GUIDE_WE.TIMED_GUIDE_W=2000"; sleep 2.5
check "AH/DE inchangés" 'near "$(num SAT_OFFSETS.SAT_OFF_HA)" 0 0.0001 && near "$(num SAT_OFFSETS.SAT_OFF_DE)" 0 0.0001'
check "horloge et plan modifiés ($(num SAT_OFFSETS.SAT_OFF_CLOCK) s, $(num SAT_OFFSETS.SAT_OFF_PLANE) km)" \
    '! near "$(num SAT_OFFSETS.SAT_OFF_CLOCK)" 0 0.0001 && ! near "$(num SAT_OFFSETS.SAT_OFF_PLANE)" 0 0.0001'

step "Halt"
$S "$DEV.SAT_TRACKING_STAT.SAT_HALT=On"; sleep 1.5
check "suivi satellite arrêté" '[ "$(state SAT_TRACKING_STAT)" = Idle ] && tail -n +$MARK $OUT/msgs.log | grep -q "stopped: halted"'
check "retour au suivi sidéral" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'
check "décalages conservés pour le même objet" '! near "$(num SAT_OFFSETS.SAT_OFF_CLOCK)" 0 0.0001'

step "Perte de liaison pendant le suivi"
NOERR=$(wc -l < $OUT/msgs.log)   # les erreurs de liaison qui suivent sont attendues
$S "$DEV.SAT_PASS_WINDOW.SAT_PASS_WINDOW_START=$(iso 0);SAT_PASS_WINDOW_END=$(iso 86400)"; sleep 1
$S "$DEV.SAT_TRACKING_STAT.SAT_TRACK=On"; sleep 3
check "suivi démarré" '[ "$(state SAT_TRACKING_STAT)" = Busy ]'
kill -STOP $FW; sleep 5
check "suivi arrêté en Alert" '[ "$(state SAT_TRACKING_STAT)" = Alert ] && grep -q "stopped: no status from the mount" $OUT/msgs.log'
kill -CONT $FW; sleep 4
check "vitesse sidérale renvoyée au retour de la liaison" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'

step "Déconnexion pendant le suivi"
$S "$DEV.SAT_TRACKING_STAT.SAT_TRACK=On"; sleep 2
$S "$DEV.CONNECTION.DISCONNECT=On"; sleep 2
check "déconnecté, suivi sidéral" '[ "$($G $DEV.CONNECTION.CONNECT)" = Off ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'

step "Journal du driver"
check "aucune erreur inattendue" '! head -n $NOERR $OUT/msgs.log | grep -E "\[(WARNING|ERROR)\]" | grep -vE "Invalid orbit|no orbit loaded|no pass of|days old|Collision protection off" | grep -q .'

finish
