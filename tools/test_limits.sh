#!/usr/bin/env bash
# Zone autorisée (protection contre les collisions), environ 2 min : protection inactive avant la
# sync, relevé d'un point, GOTO refusés (cible ou trajet hors de la zone), arrêt sur la limite pendant
# un déplacement manuel, dégagement, persistance du contour.
# indi_setprop coupe les valeurs sur « ; » : les points sont séparés ici par des virgules.
# Voir common.sh pour les variables (DRIVER, PORT, FAST).
PORT=${PORT:-7653}
source "$(dirname "$0")/common.sh"

# lst : temps sidéral local (h) à la longitude du driver
lst() {
    python3 -c "import time; jd=time.time()/86400+2440587.5; print(((18.697374558+24.06570982441908*(jd-2451545)+$($G $DEV.GEOGRAPHIC_COORD.LONG)/15)%24))"
}
ra_at() { python3 -c "print(($(lst) - ($1)) % 24)"; }     # ra_at <HA h> : RA qui est à cet angle horaire
dec() { $G $DEV.EQUATORIAL_EOD_COORD.DEC; }
msgs() { grep -c "$1" $OUT/msgs.log; }
between() { awk "BEGIN{exit !($1 >= $2 && $1 <= $3)}"; }

start_fw "$OUT/fw.log"
start_server 200
check "connecté" "connect"
$S "$DEV.GEOGRAPHIC_COORD.LAT=45;LONG=5;ELEV=100"; sleep 0.5
enable_debug

step "Avant la première sync"
check "protection inactive (Idle)" '[ "$(state LIMITS_STATUS)" = Idle ]'
$S "$DEV.LIMITS_PROTECTION.LIMITS_OFF=On"; sleep 0.5
$S "$DEV.LIMITS_ACTION.LIMITS_ADD=On"; sleep 0.5
check "point refusé sans sync" 'grep -q "sync the mount first" $OUT/msgs.log && [ "$($G $DEV.LIMITS_STATUS.LIMITS_STATUS_POINTS)" = 0 ]'

step "Relevé d'un point (protection coupée)"
# HA -2 h, DEC 30°, pilier Ouest : HA/DE mécaniques = -2 h / 30°
$S "$DEV.TARGET_PIER_SIDE.PIER_WEST=On"
$S "$DEV.ON_COORD_SET.SYNC=On"; $S "$DEV.EQUATORIAL_EOD_COORD.RA=$(ra_at -2);DEC=30"; sleep 1.5
$S "$DEV.LIMITS_ACTION.LIMITS_ADD=On"; sleep 0.5
pt=$($G $DEV.LIMITS_CONTOUR.LIMITS_POINTS)
check "1 point ajouté : « $pt »" '[ "$($G $DEV.LIMITS_STATUS.LIMITS_STATUS_POINTS)" = 1 ] && python3 -c "h,d=map(float,\"$pt\".split()); exit(not(abs(h+2)<0.01 and abs(d-30)<0.05))"'
$S "$DEV.LIMITS_ACTION.LIMITS_CLEAR=On"; sleep 0.5
check "contour effacé" '[ "$($G $DEV.LIMITS_STATUS.LIMITS_STATUS_POINTS)" = 0 ]'

step "Contour saisi : HA -3,5 à -0,5 h, DEC 10 à 60°, protection active"
$S "$DEV.LIMITS_CONTOUR.LIMITS_POINTS=-3.5 10, -0.5 10, -0.5 60, -3.5 60"
$S "$DEV.LIMITS_PROTECTION.LIMITS_ON=On"; sleep 1.5
check "4 points" '[ "$($G $DEV.LIMITS_STATUS.LIMITS_STATUS_POINTS)" = 4 ]'
check "dans la zone (Ok), à 20° de la limite" '[ "$(state LIMITS_STATUS)" = Ok ] && between $($G $DEV.LIMITS_STATUS.LIMITS_STATUS_CLEARANCE) 19.8 20.2'
$S "$DEV.LIMITS_ACTION.LIMITS_ADD=On"; sleep 0.5
check "ajout refusé protection active" 'grep -q "turn the protection off" $OUT/msgs.log && [ "$($G $DEV.LIMITS_STATUS.LIMITS_STATUS_POINTS)" = 4 ]'

step "GOTO"
$S "$DEV.ON_COORD_SET.TRACK=On"
n=$(msgs "GOTO refused")
$S "$DEV.EQUATORIAL_EOD_COORD.RA=$(ra_at 1);DEC=30"; sleep 1.5
check "cible hors de la zone refusée" '[ $(msgs "GOTO refused: the target .* is outside") -gt $n ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'
$S "$DEV.EQUATORIAL_EOD_COORD.RA=$(ra_at -1);DEC=59.5"; sleep 1.5
check "cible dans la marge refusée" '[ $(msgs "GOTO refused: the target .* too close") -gt 0 ]'
n=$(msgs "GOTO successful")
$S "$DEV.EQUATORIAL_EOD_COORD.RA=$(ra_at -1.5);DEC=40"
for t in $(seq 40); do sleep 1; [ $(msgs "GOTO successful") -gt $n ] && break; done
check "GOTO dans la zone réussi (${t} s)" '[ $(msgs "GOTO successful") -gt $n ] && between $(dec) 39.99 40.01'

step "Déplacement manuel vers la limite (DEC 60°, marge 1°)"
$S "$DEV.TELESCOPE_SLEW_RATE.SLEW_MAX=On"
$S "$DEV.TELESCOPE_MOTION_NS.MOTION_NORTH=On"
for t in $(seq 40); do sleep 1; grep -q "Allowed zone limit reached" $OUT/msgs.log && break; done
sleep 1
d=$(dec)
check "arrêt sur la limite en ${t} s, DEC $d entre 58,5 et 59,2°" "grep -q 'Allowed zone limit reached' $OUT/msgs.log && between $d 58.5 59.2"
check "ralenti avant la limite (10x au plus près)" 'grep CMD $OUT/fw.log | grep -qE " de=(10|1[0-9](\.[0-9]+)?) "'
check "moteurs arrêtés, suivi coupé" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 0 ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ] && [ "$($G $DEV.TELESCOPE_TRACK_STATE.TRACK_OFF)" = On ]'
check "état Alert, un seul message d'arrêt" '[ "$(state LIMITS_STATUS)" = Alert ] && [ $(msgs "Allowed zone limit reached") = 1 ]'
sleep 1
check "pas de mouvement depuis" "between \$(dec) $d-0.001 $d+0.001"

step "Dégagement"
$S "$DEV.TELESCOPE_MOTION_NS.MOTION_NORTH=On"; sleep 1.5
check "vers la limite : refusé" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ] && grep -q "Motion refused" $OUT/msgs.log'
$S "$DEV.TELESCOPE_MOTION_NS.MOTION_NORTH=Off"
$S "$DEV.TELESCOPE_SLEW_RATE.SLEW_FIND=On"
$S "$DEV.TELESCOPE_MOTION_NS.MOTION_SOUTH=On"; sleep 4
$S "$DEV.TELESCOPE_MOTION_NS.MOTION_SOUTH=Off"; sleep 1
check "vers l'intérieur : accepté (DEC $(dec))" 'between $(dec) 50 58.4'
$S "$DEV.TELESCOPE_TRACK_STATE.TRACK_ON=On"; sleep 1.5
check "suivi relancé, état Ok" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ] && [ "$(state LIMITS_STATUS)" = Ok ]'

step "GOTO dont le trajet sort de la zone (encoche HA -2,5 à -1,5 h au-dessus de DEC 30°)"
n=$(msgs "GOTO successful")
$S "$DEV.EQUATORIAL_EOD_COORD.RA=$(ra_at -3);DEC=50"
for t in $(seq 40); do sleep 1; [ $(msgs "GOTO successful") -gt $n ] && break; done
check "placé en HA -3 h, DEC 50°" '[ $(msgs "GOTO successful") -gt $n ]'
$S "$DEV.LIMITS_CONTOUR.LIMITS_POINTS=-3.5 10, -0.5 10, -0.5 60, -1.5 60, -1.5 30, -2.5 30, -2.5 60, -3.5 60"; sleep 0.5
n=$(msgs "the path leaves")
$S "$DEV.EQUATORIAL_EOD_COORD.RA=$(ra_at -1);DEC=50"; sleep 1.5
check "trajet à travers l'encoche refusé" '[ $(msgs "the path leaves") -gt $n ]'
check "aucun mouvement" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'

step "Contour gardé après redémarrage du driver"
$S "$DEV.CONNECTION.DISCONNECT=On"; sleep 1
kill $SRV $SNIFF 2>/dev/null; wait $SRV $SNIFF 2>/dev/null
mv $OUT/msgs.log $OUT/msgs1.log   # start_server repart d'un journal vide
stop_fw; start_fw "$OUT/fw2.log"
start_server 300
check "connecté" "connect"
sleep 1
check "8 points relus de la config" '[ "$($G $DEV.LIMITS_STATUS.LIMITS_STATUS_POINTS)" = 8 ]'
check "protection inactive jusqu'à la sync" '[ "$(state LIMITS_STATUS)" = Idle ] && grep -q "inactive until the first sync" $OUT/msgs.log'

step "Satellite : départ sur l'entrée dans la zone, arrêt avant la limite (environ 2 min)"
# L'ISS passe au méridien dans 120 s. La zone autorisée ne couvre que sa position de t+50 s à t+100 s :
# la monture doit l'attendre à l'entrée (vers t+50 s) et s'arrêter avant la sortie (avant t+100 s).
SC=$(dirname "$DRIVER")/sat_check; DATA=$TOOLS/sat_data
iso() { date -u -d "@$(( $(date +%s) + $1 ))" +%Y-%m-%dT%H:%M:%S; }
wait_msg() { local t; for t in $(seq $2); do grep -q "$1" $OUT/msgs.log && return 0; sleep 1; done; return 1; }
read LAT LON <<< "$($SC site-for-pass $DATA/iss.json 120 3)"
$S "$DEV.GEOGRAPHIC_COORD.LAT=$LAT;LONG=$LON;ELEV=100"; sleep 1
look() { $SC look $DATA/iss.json $LAT $LON 100 "$(iso $1)"; }
field() { sed -E "s/.* $1=([^ ]+).*/\1/" <<< " $2"; }
# mech <ligne look> : HA (h) et DE mécaniques, pilier selon le côté du méridien (comme le driver)
mech() { python3 -c "
ha, de = $(field ha "$1"), $(field de "$1")
if ha >= 0: ha, de = (ha - 180 + 180) % 360 - 180, 180 - de
print(f'{ha/15:.4f} {de:.3f}')"; }
T0=$(date +%s)
read H50 D50 <<< "$(mech "$(look 50)")"; read H100 D100 <<< "$(mech "$(look 100)")"
DLO=$(python3 -c "print(min($D50,$D100)-30)"); DHI=$(python3 -c "print(max($D50,$D100)+30)")
echo "   zone : HA $H50 à $H100 h, DE $DLO à $DHI°"
l=$(look 30)
$S "$DEV.TARGET_PIER_SIDE.PIER_AUTO=On"
$S "$DEV.ON_COORD_SET.SYNC=On"; $S "$DEV.EQUATORIAL_EOD_COORD.RA=$(field ra "$l");DEC=$(field de "$l")"; sleep 1
$S "$DEV.LIMITS_CONTOUR.LIMITS_POINTS=$H50 $DLO, $H100 $DLO, $H100 $DHI, $H50 $DHI"; sleep 0.5
$S "$DEV.SAT_SEGMENT.SAT_BEFORE_MERIDIAN=On"
$S "$DEV.SAT_TLE_TEXT.TLE=$(tr -d '\n' < $DATA/iss.json)"; sleep 1
$S "$DEV.SAT_PASS_WINDOW.SAT_PASS_WINDOW_START=$(iso 0);SAT_PASS_WINDOW_END=$(iso 60)"; sleep 1
$S "$DEV.SAT_TRACKING_STAT.SAT_TRACK=On"; sleep 1
check "suivi démarré, départ reporté à l'entrée dans la zone" '[ "$(state SAT_TRACKING_STAT)" = Busy ] && grep -q "start at the allowed zone limit" $OUT/msgs.log'
wait_msg "is at the start point" 90
t=$(( $(date +%s) - T0 ))
check "départ à t+${t} s (entrée vers t+50 s)" "wait_msg 'is at the start point' 1 && [ $t -ge 48 ] && [ $t -le 60 ]"
wait_msg "Satellite tracking stopped" 90
t=$(( $(date +%s) - T0 ))
check "arrêt propre avant la limite à t+${t} s (sortie à t+100 s, méridien à t+120 s)" "grep -q 'Satellite tracking stopped: end of the allowed zone' $OUT/msgs.log && [ $t -ge 90 ] && [ $t -le 100 ]"
sleep 1
check "moteurs arrêtés" '[ "$(cmd_field "$(last_cmd $OUT/fw2.log)" ha)" = 0 ] && [ "$(cmd_field "$(last_cmd $OUT/fw2.log)" de)" = 0 ]'
check "monture encore dans la zone" "python3 -c 'exit(not ($($G $DEV.LIMITS_STATUS.LIMITS_STATUS_CLEARANCE) > 0))'"

step "Satellite : le contour remplace le méridien (environ 2 min 30)"
# Nouveau passage au méridien dans 130 s. Segment « avant le méridien », mais la zone couvre la
# position de t+110 s à t+150 s, donc 20 s au-delà du méridien, côté pilier d'avant le méridien :
# le suivi doit continuer après le méridien et s'arrêter avant la sortie de la zone.
read LAT LON <<< "$($SC site-for-pass $DATA/iss.json 130 3)"
$S "$DEV.TELESCOPE_ABORT_MOTION.ABORT=On"; sleep 0.5
$S "$DEV.GEOGRAPHIC_COORD.LAT=$LAT;LONG=$LON;ELEV=100"; sleep 1
# mechp <ligne look> <HA de référence> : coordonnées mécaniques du côté du pilier de la référence
mechp() { python3 -c "
ha, de, ref = $(field ha "$1"), $(field de "$1"), $2
if ref >= 0: ha, de = ha - 180, 180 - de
ha = (ha + 270) % 360 - 270
print(f'{ha/15:.4f} {de:.3f}')"; }
T0=$(date +%s)
REF=$(field ha "$(look 100)")
read H1 D1 <<< "$(mechp "$(look 110)" $REF)"; read H2 D2 <<< "$(mechp "$(look 150)" $REF)"; read HM DM <<< "$(mechp "$(look 130)" $REF)"
DLO=$(python3 -c "print(min($D1,$D2,$DM)-30)"); DHI=$(python3 -c "print(max($D1,$D2,$DM)+30)")
echo "   zone : HA $H1 à $H2 h (méridien à $HM h), DE $DLO à $DHI°"
l=$(look 90)
$S "$DEV.ON_COORD_SET.SYNC=On"; $S "$DEV.EQUATORIAL_EOD_COORD.RA=$(field ra "$l");DEC=$(field de "$l")"; sleep 1
$S "$DEV.LIMITS_CONTOUR.LIMITS_POINTS=$H1 $DLO, $H2 $DLO, $H2 $DHI, $H1 $DHI"; sleep 0.5
$S "$DEV.SAT_PASS_WINDOW.SAT_PASS_WINDOW_START=$(iso 0);SAT_PASS_WINDOW_END=$(iso 60)"; sleep 1
N=$(wc -l < $OUT/msgs.log)
$S "$DEV.SAT_TRACKING_STAT.SAT_TRACK=On"; sleep 1
check "segment prolongé jusqu'à la sortie de la zone" "tail -n +$N $OUT/msgs.log | grep -q 'segment extended to the allowed zone' && tail -n +$N $OUT/msgs.log | grep -q '(allowed zone limit)'"
wait_msg_from() { local t; for t in $(seq $3); do tail -n +$1 $OUT/msgs.log | grep -q "$2" && return 0; sleep 1; done; return 1; }
wait_msg_from $N "is at the start point" 120
t=$(( $(date +%s) - T0 ))
check "départ à t+${t} s (entrée vers t+110 s)" "[ $t -ge 108 ] && [ $t -le 120 ]"
wait_msg_from $N "Satellite tracking stopped" 60
t=$(( $(date +%s) - T0 ))
check "arrêt à t+${t} s, après le méridien (t+130 s), avant la sortie (t+150 s)" "tail -n +$N $OUT/msgs.log | grep -q 'Satellite tracking stopped: end of the allowed zone' && [ $t -ge 140 ] && [ $t -le 150 ]"
check "pas d'arrêt au méridien ni de blocage" "! tail -n +$N $OUT/msgs.log | grep -qE 'meridian reached|past the meridian|Allowed zone limit reached'"
$S "$DEV.CONNECTION.DISCONNECT=On"; sleep 1

finish
