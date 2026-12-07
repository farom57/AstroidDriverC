#!/usr/bin/env bash
# Park et recalage de la position au démarrage (issue #3), environ 3 min.
# Le fichier ParkData.xml et la config du driver vont dans un HOME temporaire.
# Voir common.sh pour les variables (DRIVER, PORT, FAST).
PORT=${PORT:-7652}
source "$(dirname "$0")/common.sh"
export HOME=$OUT/home; mkdir -p $HOME/.indi
FWSTATE=$OUT/fw_state.json

# lst : temps sidéral local (h) à la longitude du driver
lst() {
    python3 -c "import time; jd=time.time()/86400+2440587.5; print(((18.697374558+24.06570982441908*(jd-2451545)+$($G $DEV.GEOGRAPHIC_COORD.LONG)/15)%24))"
}
# at_park <tolérance en ″> : position affichée = park (HA mécanique 2 h, DEC 60°, pilier Ouest)
at_park() {
    local ra=$($G $DEV.EQUATORIAL_EOD_COORD.RA) de=$($G $DEV.EQUATORIAL_EOD_COORD.DEC) l=$(lst)
    python3 -c "
d_ha=((($l-$ra)-2+12)%24-12)*15*3600; d_de=($de-60)*3600
print(f'      écart HA {d_ha:.0f}\", DEC {d_de:.0f}\"')
exit(not (abs(d_ha)<$1 and abs(d_de)<$1))"
}
parked() { [ "$($G $DEV.TELESCOPE_PARK.PARK)" = On ] && [ "$(state TELESCOPE_PARK)" = Ok ]; }
restart_server() {   # restart_server <log de l'émulateur>
    $S "$DEV.CONNECTION.DISCONNECT=On"; sleep 1
    kill $SRV $SNIFF 2>/dev/null; wait $SRV $SNIFF 2>/dev/null
    start_server 60
}

start_fw "$OUT/fw.log" --state=$FWSTATE
start_server 150
check "connecté" "connect"
enable_debug
check "pas de park enregistré : non parquée, suivi" '[ "$($G $DEV.TELESCOPE_PARK.UNPARK)" = On ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 1 ]'

step "Park (HA mécanique 2 h, DEC 60°)"
$S "$DEV.TELESCOPE_PARK_POSITION.PARK_HA=2;PARK_DEC=60"
$S "$DEV.TELESCOPE_PARK.PARK=On"
for t in $(seq 90); do sleep 1; parked && break; done
check "parquée en ${t}s" parked
check "moteurs arrêtés" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" ha)" = 0 ] && [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'
sleep 3
check "à la position de park, sans suivi" 'at_park 20'
check "état enregistré" 'grep -A1 "<parkstatus>" $HOME/.indi/ParkData.xml | grep -q true && grep -q PARK_FW_MS $HOME/.indi/Astroid_config.xml'
check "GOTO refusé" '$S "$DEV.EQUATORIAL_EOD_COORD.RA=5;DEC=20"; sleep 2; [ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'
$S "$DEV.TELESCOPE_TIMED_GUIDE_NS.TIMED_GUIDE_N=500"; sleep 1
check "impulsion refusée" '[ "$(cmd_field "$(last_cmd $OUT/fw.log)" de)" = 0 ]'

step "Redémarrage du driver, carte non redémarrée"
restart_server
stop_fw; start_fw "$OUT/fw2.log" --state=$FWSTATE
check "connecté" "connect"
sleep 2
check "toujours parquée" parked
check "carte vue comme non redémarrée" 'grep -q "mount controller not restarted" $OUT/msgs.log'
check "position retrouvée" 'at_park 20'

step "Carte redémarrée (compteurs à 0, suivi au démarrage)"
$S "$DEV.CONNECTION.DISCONNECT=On"; sleep 1
stop_fw; rm -f $FWSTATE; start_fw "$OUT/fw3.log"
sleep 4   # la carte suit pendant ce temps : ~1′ à recaler par les compteurs
check "connecté" "connect"
sleep 2
check "toujours parquée" parked
check "carte vue comme redémarrée" 'grep -q "restarted at the park position" $OUT/msgs.log'
check "suivi arrêté" '[ "$(cmd_field "$(last_cmd $OUT/fw3.log)" ha)" = 0 ]'
# la carte a suivi ~6 s avant l'arrêt : position = park + suivi, comptée par les pas
check "position = park + suivi depuis le démarrage (< 3′)" 'at_park 180'

step "Déparquage"
$S "$DEV.TELESCOPE_PARK.UNPARK=On"; sleep 1.5
check "déparquée" '[ "$($G $DEV.TELESCOPE_PARK.UNPARK)" = On ]'
check "suivi repris" '[ "$(cmd_field "$(last_cmd $OUT/fw3.log)" ha)" = 1 ]'
$S "$DEV.CONNECTION.DISCONNECT=On"; sleep 1

step "Journal du driver (depuis le redémarrage)"
check "aucune erreur" '[ -s $OUT/msgs.log ] && ! grep -qiE "\[ERROR\]" $OUT/msgs.log'

finish
