/*******************************************************************************
 Copyright(c) 2019 Jasem Mutlaq. All rights reserved.

 This library is free software; you can redistribute it and/or
 modify it under the terms of the GNU Library General Public
 License version 2 as published by the Free Software Foundation.
 .
 This library is distributed in the hope that it will be useful,
 but WITHOUT ANY WARRANTY; without even the implied warranty of
 MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 Library General Public License for more details.
 .
 You should have received a copy of the GNU Library General Public License
 along with this library; see the file COPYING.LIB.  If not, write to
 the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
 Boston, MA 02110-1301, USA.
*******************************************************************************/

#include "libastro.h"

#include "indi_astroidc_telescope.h"

#include "indicom.h"
#include "connectionplugins/connectionserial.h"


//#include <libnova/sidereal_time.h>
//#include <libnova/transform.h>
#include <libnova/julian_day.h>

#include <termios.h>
#include <cmath>
#include <cstring>
#include <memory>
#include <unistd.h>
#include <sys/time.h>
#include <sys/ioctl.h>
#include <sys/timex.h>
#include <time.h>

// Délai après l'envoi d'une commande sans relecture avant de la vérifier dans ReadScopeStatus :
// une trame de statut dure ~60 ms à 9600 bauds et part toutes les 100 ms
#define CMD_CHECK_DELAY 0.3

static double monotonicNow()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

// Single unique pointer to the driver.
static std::unique_ptr<Astroid> telescope_sim(new Astroid());

Astroid::Astroid() : GI(this), FI(this)
{


    // Let's specify the driver version
    setVersion(1, 0);

    // Set capabilities supported by the mount.
    // The last parameters is the number of slew rates available.
    SetTelescopeCapability(TELESCOPE_CAN_SYNC | TELESCOPE_CAN_GOTO | TELESCOPE_CAN_ABORT | TELESCOPE_HAS_PIER_SIDE |
                           TELESCOPE_HAS_TIME | TELESCOPE_HAS_TRACK_MODE | TELESCOPE_CAN_CONTROL_TRACK | TELESCOPE_HAS_TRACK_RATE | TELESCOPE_HAS_LOCATION |
                           TELESCOPE_CAN_TRACK_SATELLITE | TELESCOPE_CAN_PARK,
                           4);
    setTelescopeConnection(CONNECTION_SERIAL);

    // Set focusercapabilities
    SetCapability(FOCUSER_CAN_REL_MOVE | FOCUSER_CAN_ABORT | FOCUSER_HAS_VARIABLE_SPEED | FOCUSER_CAN_REVERSE);
}

const char *Astroid::getDefaultName()
{
    return "Astroid";
}

bool Astroid::initProperties()
{
    // Make sure to init parent properties first
    INDI::Telescope::initProperties();
    FI::initProperties(FOCUS_TAB);

    FocusSpeedNP[0].setMin(1);
    FocusSpeedNP[0].setValue(50);

    // How fast do we guide compared to sidereal rate
    GuideRateNP[AXIS_RA].fill("GUIDE_RATE_WE", "W/E Rate", "%.1f", 0, 10, 0.1, 0.5);
    GuideRateNP[AXIS_DE].fill("GUIDE_RATE_NS", "N/S Rate", "%.1f", 0, 10, 0.1, 0.5);
    GuideRateNP.fill(getDeviceName(), "GUIDE_RATE", "Guiding Rate", MOTION_TAB, IP_RW, 0, IPS_IDLE);
    GuideRateNP.load();

    // Fill the slex rates
    SlewRateSP[SLEW_GUIDE].fill("SLEW_GUIDE", "1x", ISS_OFF);
    SlewRateSP[SLEW_CENTERING].fill("SLEW_CENTERING", "10x", ISS_OFF);
    SlewRateSP[SLEW_FIND].fill("SLEW_FIND", "50x", ISS_OFF);
    SlewRateSP[SLEW_MAX].fill("SLEW_MAX", "400x", ISS_ON);
    SlewRateSP.fill(getDeviceName(), "TELESCOPE_SLEW_RATE", "Slew Rate", MOTION_TAB,
                    IP_RW, ISR_1OFMANY, 0, IPS_IDLE);

    // Add Tracking Modes. If you have SOLAR, LUNAR..etc, add them here as well.
    AddTrackMode("TRACK_SIDEREAL", "Sidereal", true);
    AddTrackMode("TRACK_SOLAR", "Solar");
    AddTrackMode("TRACK_LUNAR", "Lunar");
    AddTrackMode("TRACK_CUSTOM", "Custom");

    // Target Pier sidereal
    TargetPierSideSP[PIER_WEST].fill("PIER_WEST", "West (pointing east)", ISS_OFF);
    TargetPierSideSP[PIER_EAST].fill("PIER_EAST", "East (pointing west)", ISS_OFF);
    TargetPierSideSP[PIER_AUTO].fill("PIER_AUTO", "Auto", ISS_ON);
    TargetPierSideSP[PIER_CURRENT].fill("PIER_CURRENT", "Current", ISS_OFF);
    TargetPierSideSP.fill(getDeviceName(), "TARGET_PIER_SIDE", "Target Pier Side", MAIN_CONTROL_TAB,
                          IP_RW, ISR_ATMOST1, 60, IPS_IDLE);


    // Aux port for light or heaters
    AuxNP[0].fill("AUX_1", "1 / red", "%.0f", 0., 255., 1., 0.);
    AuxNP[1].fill("AUX_2", "2 / blue", "%.0f", 0., 255., 1., 0.);
    AuxNP[2].fill("AUX_3", "3 / green", "%.0f", 0., 255., 1., 0.);
    AuxNP.fill(getDeviceName(), "AUX", "Aux", "Aux", IP_RW, 0, IPS_IDLE);

    // Suivi de satellites : les propriétés standard (SAT_TLE_TEXT, SAT_PASS_WINDOW, SAT_TRACKING_STAT)
    // sont créées par INDI::Telescope ; celles-ci sont propres au driver
    SatSegmentSP[SAT_BEFORE_MERIDIAN].fill("SAT_BEFORE_MERIDIAN", "Rise to meridian", ISS_ON);
    SatSegmentSP[SAT_AFTER_MERIDIAN].fill("SAT_AFTER_MERIDIAN", "Meridian to set", ISS_OFF);
    SatSegmentSP.fill(getDeviceName(), "SAT_SEGMENT", "Pass segment", SATELLITE_TAB, IP_RW, ISR_1OFMANY, 60, IPS_IDLE);
    SatSegmentSP.load();

    SatCorrectionSP[SAT_CORR_AXES].fill("SAT_CORR_AXES", "HA/DE", ISS_OFF);
    SatCorrectionSP[SAT_CORR_ORBIT].fill("SAT_CORR_ORBIT", "Orbit: W/E clock ahead/behind, N/S plane", ISS_OFF);
    SatCorrectionSP[SAT_CORR_HYBRID].fill("SAT_CORR_HYBRID", "HA/DE projected on orbit", ISS_ON);
    SatCorrectionSP.fill(getDeviceName(), "SAT_CORRECTION_MODE", "Guide/move as", SATELLITE_TAB, IP_RW, ISR_1OFMANY, 60,
                         IPS_IDLE);
    SatCorrectionSP.load();

    SatOffsetsNP[SAT_OFF_HA].fill("SAT_OFF_HA", "HA (arcmin)", "%.2f", -600, 600, 0.1, 0);
    SatOffsetsNP[SAT_OFF_DE].fill("SAT_OFF_DE", "DE (arcmin)", "%.2f", -600, 600, 0.1, 0);
    SatOffsetsNP[SAT_OFF_CLOCK].fill("SAT_OFF_CLOCK", "Clock ahead (s)", "%.2f", -600, 600, 0.1, 0);
    SatOffsetsNP[SAT_OFF_PLANE].fill("SAT_OFF_PLANE", "Plane (km)", "%.3f", -1000, 1000, 0.1, 0);
    SatOffsetsNP.fill(getDeviceName(), "SAT_OFFSETS", "Offsets", SATELLITE_TAB, IP_RW, 60, IPS_IDLE);

    SatOffsetsResetSP[0].fill("SAT_OFFSETS_RESET", "Reset offsets", ISS_OFF);
    SatOffsetsResetSP.fill(getDeviceName(), "SAT_OFFSETS_RESET", "Offsets", SATELLITE_TAB, IP_RW, ISR_ATMOST1, 60, IPS_IDLE);

    SatInfoNP[SAT_INFO_ALT].fill("SAT_ALT", "Altitude (deg)", "%.2f", -90, 90, 0, 0);
    SatInfoNP[SAT_INFO_AZ].fill("SAT_AZ", "Azimuth (deg)", "%.2f", 0, 360, 0, 0);
    SatInfoNP[SAT_INFO_ERROR].fill("SAT_ERROR", "Tracking error (arcmin)", "%.2f", 0, 1e4, 0, 0);
    SatInfoNP[SAT_INFO_SPEED].fill("SAT_SPEED", "Speed (deg/s)", "%.3f", 0, 100, 0, 0);
    SatInfoNP[SAT_INFO_START].fill("SAT_START", "Start in (s)", "%.0f", -1e6, 1e6, 0, 0);
    SatInfoNP[SAT_INFO_END].fill("SAT_END", "End in (s)", "%.0f", -1e6, 1e6, 0, 0);
    SatInfoNP.fill(getDeviceName(), "SAT_INFO", "Satellite", SATELLITE_TAB, IP_RO, 60, IPS_IDLE);

    // Park en coordonnées mécaniques, pour distinguer les deux côtés du pilier
    SetParkDataType(PARK_HA_DEC);
    ParkPositionNP[AXIS_RA].fill("PARK_HA", "Mech. HA (hh:mm:ss)", "%010.6m", -12, 12, 0, 0);
    ParkPositionNP[AXIS_DE].fill("PARK_DEC", "Mech. DEC (>90: pier East)", "%010.6m", -90, 270, 0, 0);

    ParkStateNP[PARK_STATE_STEP_HA].fill("PARK_STEP_HA", "HA steps", "%.2f", -1e9, 1e9, 0, 0);
    ParkStateNP[PARK_STATE_STEP_DE].fill("PARK_STEP_DE", "DE steps", "%.2f", -1e9, 1e9, 0, 0);
    ParkStateNP[PARK_STATE_FW_MS].fill("PARK_FW_MS", "Firmware clock (ms)", "%.0f", -1, 1e10, 0, -1);
    ParkStateNP[PARK_STATE_TIME].fill("PARK_TIME", "System time (s)", "%.0f", 0, 1e11, 0, 0);
    ParkStateNP.fill(getDeviceName(), "ASTROID_PARK_STATE", "Last park", SITE_TAB, IP_RO, 60, IPS_IDLE);
    ParkStateNP.load();

    // The mount is initially in TRACKING state.
    TrackState = SCOPE_TRACKING;
    setPierSide(PIER_EAST);


    // Let init the pulse guiding properties
    GI::initProperties(MOTION_TAB);
    syncDriverInfo();

    // Add debug controls
    addDebugControl();

    // Set the driver interface to indicate that we can also do pulse guiding & focus
    setDriverInterface(getDriverInterface() | GUIDER_INTERFACE | FOCUSER_INTERFACE);

    // We want to query the mount every 100ms by default. The user can override this value.
    setDefaultPollingPeriod(100);



    return true;
}

bool Astroid::updateProperties()
{
    INDI::Telescope::updateProperties();
    INDI::FocuserInterface::updateProperties();
    GI::updateProperties();

    if (isConnected())
    {
        defineProperty(GuideRateNP);
        defineProperty(TargetPierSideSP);
        defineProperty(AuxNP);
        defineProperty(SatSegmentSP);
        defineProperty(SatCorrectionSP);
        defineProperty(SatOffsetsNP);
        defineProperty(SatOffsetsResetSP);
        defineProperty(SatInfoNP);
        defineProperty(ParkStateNP);

        if (InitPark())
        {
            SetAxis1ParkDefault(PARK_DEFAULT_HA);
            SetAxis2ParkDefault(PARK_DEFAULT_DE);
        }
        else
        {
            SetAxis1Park(PARK_DEFAULT_HA);
            SetAxis2Park(PARK_DEFAULT_DE);
            SetAxis1ParkDefault(PARK_DEFAULT_HA);
            SetAxis2ParkDefault(PARK_DEFAULT_DE);
        }
        if (isParked())
            restoreParkSync();
        else
            TrackState = SCOPE_TRACKING; // InitPark passe à IDLE : la monture suit dès la connexion
        if (!updateSpeed())
            LOG_WARN("Cannot send the park state to the mount");
    }
    else
    {
        deleteProperty(GuideRateNP);
        deleteProperty(TargetPierSideSP);
        deleteProperty(AuxNP);
        deleteProperty(SatSegmentSP);
        deleteProperty(SatCorrectionSP);
        deleteProperty(SatOffsetsNP);
        deleteProperty(SatOffsetsResetSP);
        deleteProperty(SatInfoNP);
        deleteProperty(ParkStateNP);
    }

    return true;
}

bool Astroid::Handshake()
{

    // Sur l'USB de la carte (FTDI), DTR ou RTS actif maintient le microcontrôleur en reset, et
    // tty_connect les active à l'ouverture : les relâcher. La carte démarre alors en 5 à 10 s.
    // Sans effet sur un UART sans lignes de contrôle (/dev/ttyS0 du Raspberry Pi).
    int lines = TIOCM_DTR | TIOCM_RTS;
    if(ioctl(PortFD, TIOCMBIC, &lines) != 0){
        LOGF_DEBUG("Cannot clear DTR/RTS: %s", strerror(errno));
    }

    // Un GOTO interrompu par une déconnexion ne doit pas reprendre tout seul
    goto_active = false;
    if(TrackState == SCOPE_SLEWING){
        TrackState = SCOPE_TRACKING;
    }
    slew_RA_speed = 0;
    slew_DE_speed = 0;
    slew_focus_speed = 0;

    // Les lectures ratées pendant le démarrage de la carte sont normales : pas de warning
    status_warnings = false;
    struct timeval start, now;
    gettimeofday(&start, nullptr);
    bool ok = false, waiting_logged = false;
    while(!(ok = readStatus())){
        gettimeofday(&now, nullptr);
        double elapsed = now.tv_sec - start.tv_sec + (now.tv_usec - start.tv_usec) / 1e6;
        if(elapsed > HANDSHAKE_TIMEOUT){
            break;
        }
        if(!waiting_logged && elapsed > 1){
            LOG_INFO("Waiting for the mount to start...");
            waiting_logged = true;
        }
        usleep(200000);
    }
    status_warnings = true;

    if(ok){
        LOG_INFO("Connection sucessful");

        // Reset sync
        sync_coord_HA = get_local_sidereal_time(m_Location.longitude);
        sync_step_HA = 0;
        sync_coord_DE = 0;
        sync_step_DE = 0;

        // Envoie l'état courant (suivi, puissances) : sinon la première commande
        // envoyée (AUX par exemple) partirait avec les vitesses à 0 de Cmd_message
        if(!updateSpeed()){
            LOG_WARN("Cannot send the initial command");
        }

        return true;
    }

    LOGF_ERROR("No status received from the mount in %d s: check the port, the baud rate and the mount power", HANDSHAKE_TIMEOUT);
    return false;
}

bool Astroid::Disconnect()
{
    stopTimers();
    stopSatellite("disconnection", IPS_IDLE, false);

    // Arrête GOTO, déplacements et impulsions ; le suivi continue (comme l'état affiché)
    goto_active = false;
    if(TrackState == SCOPE_SLEWING){
        TrackState = SCOPE_TRACKING;
    }
    if(TrackState == SCOPE_PARKING){
        TrackState = SCOPE_IDLE; // park interrompu : arrêt
    }
    slew_RA_speed = 0;
    slew_DE_speed = 0;
    slew_focus_speed = 0;
    if(!updateSpeed()){
        LOG_WARN("Cannot stop the motions before disconnecting");
    }

    // Sinon elles seraient redéfinies en BUSY à la reconnexion
    GuideNSNP.setState(IPS_IDLE);
    GuideWENP.setState(IPS_IDLE);
    FocusTimerNP.setState(IPS_IDLE);
    FocusRelPosNP.setState(IPS_IDLE);
    MovementNSSP.reset();
    MovementNSSP.setState(IPS_IDLE);
    MovementWESP.reset();
    MovementWESP.setState(IPS_IDLE);

    bool rc = INDI::Telescope::Disconnect();
    if(rc){
        PortFD = -1;
    }
    return rc;
}

void Astroid::stopTimers()
{
    if (GuideNSTID >= 0)
    {
        IERmTimer(GuideNSTID);
        GuideNSTID = -1;
    }
    if (GuideWETID >= 0)
    {
        IERmTimer(GuideWETID);
        GuideWETID = -1;
    }
    sat_guide_ns = sat_guide_we = false;
    sat_rate_n_guide = sat_rate_w_guide = 0;
    if (FocusTID >= 0)
    {
        IERmTimer(FocusTID);
        FocusTID = -1;
    }
}

bool Astroid::ReadScopeStatus()
{
    // Une lecture bloque jusqu'à ~160 ms (attente d'une trame complète) : pendant une impulsion,
    // elle retarderait d'autant le timer d'arrêt et allongerait l'impulsion
    if(pulseActive()){
        return true;
    }

    if(!readStatus()){
        // Commande de guidage envoyée sans relecture et liaison perdue : même signalement qu'un
        // envoi raté, et renvoi de la commande quand la liaison revient
        if(command_unchecked){
            command_unchecked = false;
            resend_needed = true;
            TrackRateNP.setState(IPS_ALERT);
            TrackRateNP.apply("Guiding command not confirmed by the mount");
            for(auto guide : {GuideNSNP, GuideWENP}){ // copies partageant la même propriété
                if(guide.getState() == IPS_IDLE){
                    guide.setState(IPS_ALERT);
                    guide.apply();
                }
            }
        }
        // Le firmware garde la dernière vitesse : pendant un suivi satellite (jusqu'à MAX_SPEED),
        // on ne peut pas attendre le retour de la liaison. Vitesse sidérale envoyée sans relecture,
        // puis renvoyée avec vérification dès que la liaison revient.
        if(sat_active && ++sat_read_failures >= SAT_MAX_READ_FAILURES){
            stopSatellite("no status from the mount", IPS_ALERT, false);
            updateSpeed(false);
            resend_needed = true;
        }
        return false;
    }
    sat_read_failures = 0;

    if(sat_active){
        processSatellite();
    }else if(goto_active){
        processGoto();
    }else if(resend_needed){
        // Typiquement un arrêt (fin de GOTO, Abort, fin d'impulsion) dont l'envoi a échoué
        LOG_INFO("Resending the last command");
        updateSpeed();
    }else if(command_unchecked && monotonicNow() - command_time > CMD_CHECK_DELAY){
        // Commande de guidage envoyée sans relecture : la vérifier maintenant
        if(commandApplied()){
            command_unchecked = false;
        }else{
            LOG_WARN("Guiding command not applied by the mount, resending");
            updateSpeed();
        }
    }

    return true;
}

// Cherche le préambule 0x55 en lisant au plus 3 trames : tty_read_section n'a pas de limite de
// taille et déborderait le tampon si le port émet autre chose (mauvais port, mauvais débit)
bool Astroid::findPreamble()
{
    uint8_t c;
    int nbytes = 0, rc = 0;
    for(int i = 0; i < 3 * (Status_message::SIZE + 1); i++){
        if ((rc = tty_read_expanded(PortFD, (char *)&c, 1, 0, 250000, &nbytes)) != TTY_OK)
        {
            DEBUGF(statusLogLevel(), "Preamble not found, result: %d", rc);
            return false;
        }
        if (c == 0x55){
            LOGF_DEBUG("discarded %d bytes", i);
            return true;
        }
    }
    DEBUG(statusLogLevel(), "Preamble not found in 3 frames: wrong port or baud rate?");
    return false;
}

// Le firmware envoie des fractions de pas égales à (ustep & 0x3F) << 4 : multiples de 16 dans
// 0..1008. Filtre les trames mal alignées que le checksum 8 bits laisse passer (1 sur 256).
bool Astroid::isPlausible(const Status_message &status)
{
    for (float f : {status.ustep_ha, status.ustep_de, status.ustep_focus}){
        if (!(f >= 0 && f <= 1008 && fmod(f, 16.) == 0)){
            return false;
        }
    }
    return true;
}

bool Astroid::readStatus()
{

    uint8_t buf[Status_message::SIZE];
    int nbytes = 0, rc = 0;

    // Le firmware envoie un statut toutes les 100 ms : jeter ceux accumulés depuis la dernière
    // lecture, sinon on lirait le plus ancien (jusqu'à une période de scrutation de retard)
    tcflush(PortFD, TCIFLUSH);

    if (!findPreamble()){
        return false;
    }
    if ((rc = tty_read_expanded (PortFD, (char *)buf, Status_message::SIZE, 0, 250000, &nbytes)) != TTY_OK)
    {
        DEBUGF(statusLogLevel(), "Error reading. Result: %d nbytes: %d", rc, nbytes);
        return false;
    }

    // Après le vidage, la lecture peut reprendre au milieu d'une trame et prendre un octet 0x55
    // des données pour le préambule. On essaie alors le 0x55 suivant *dans* les octets déjà lus :
    // relire après eux sauterait le vrai préambule et retomberait sur le même octet parasite.
    Status_message status;
    int shifts = 0;
    while (!(status.set_buf(buf) && isPlausible(status)))
    {
        int k = 0;
        while (k < Status_message::SIZE && buf[k] != 0x55){
            k++;
        }
        if (k == Status_message::SIZE || ++shifts > 3 * Status_message::SIZE){
            DEBUG(statusLogLevel(), "No valid status frame");
            return false;
        }
        LOGF_DEBUG("Invalid frame, resync on byte %d", k);
        memmove(buf, buf + k + 1, Status_message::SIZE - k - 1);
        if ((rc = tty_read_expanded (PortFD, (char *)buf + Status_message::SIZE - k - 1, k + 1, 0, 250000, &nbytes)) != TTY_OK)
        {
            DEBUGF(statusLogLevel(), "Error reading. Result: %d nbytes: %d", rc, nbytes);
            return false;
        }
    }

    char hex[Status_message::SIZE * 3 + 1];
    hexDump(hex, buf, Status_message::SIZE);
    LOGF_DEBUG("Message: %s", hex);

    last_status = status;

    double de = mod360((last_status.getDE() - sync_step_DE) / STEP_BY_TURN * 360. + sync_coord_DE +90)-90;
    double ha = mod24((last_status.getHA() - sync_step_HA) / STEP_BY_TURN * 24. + sync_coord_HA);
    double ra = mod24(get_local_sidereal_time(m_Location.longitude)-ha);

    char de_str[20], ha_str[20], ra_str[20];
    fs_sexa(de_str,de,4,360000);
    fs_sexa(ha_str,ha,4,360000);
    fs_sexa(ra_str,ra,4,360000);
    LOGF_DEBUG("DE:%s HA:%s RA:%s", de_str,ha_str,ra_str);

    _ra = ra;
    _de = de;
    _ha = ha;

    //normalize_ra_de(&ra, &de);
    TelescopePierSide pier_side = (normalize_ra_de(&ra, &de) ? PIER_WEST : PIER_EAST);
    setPierSide(pier_side);

    fs_sexa(de_str,de,4,360000);
    fs_sexa(ha_str,ha,4,360000);
    fs_sexa(ra_str,ra,4,360000);
    if(pier_side == PIER_WEST){
        LOGF_DEBUG("--> Pier West (pointing east) DE:%s HA:%s RA:%s", de_str,ha_str,ra_str);
    }else{
        LOGF_DEBUG("--> Pier East (pointing west) DE:%s HA:%s RA:%s", de_str,ha_str,ra_str);
    }

    NewRaDec(ra, de);

    return true;
}



void Astroid::processGoto(){

    if(!goto_active){
        return;
    }

    /*
    char de_sync_str[20], ha_sync_str[20];
    fs_sexa(de_sync_str,sync_coord_DE,4,360000);
    LOGF_INFO("sync_step_DE:%f sync_coord_DE:%s", sync_step_DE, last_status.getDE(), de_sync_str);
    LOGF_INFO("step_de:%d ustep_de:%f last_status.getDE():%f",last_status.step_de, last_status.ustep_de, last_status.getDE());
    fs_sexa(ha_sync_str,sync_coord_HA,4,360000);
    LOGF_INFO("sync_step_HA:%f last_status.getHA():%f sync_coord_HA:%s", sync_step_HA, last_status.getHA(), ha_sync_str);
    LOGF_INFO("step_ha:%d ustep_ha:%f last_status.getHA():%f",last_status.step_ha, last_status.ustep_ha, last_status.getHA());*/

    /*static struct timeval ltv { 0, 0 };
    struct timeval tv { 0, 0 };
    double dt;
    // update elapsed time since last poll, don't presume exactly POLLMS
    gettimeofday(&tv, nullptr);
    if (ltv.tv_sec == 0 && ltv.tv_usec == 0)
        ltv = tv;

    dt  = tv.tv_sec - ltv.tv_sec + (tv.tv_usec - ltv.tv_usec) / 1e6;
    ltv = tv;*/


    // Temps réellement écoulé depuis le dernier passage : c'est la durée pendant laquelle
    // la vitesse calculée ici va s'appliquer
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    double now = tv.tv_sec + tv.tv_usec / 1e6;
    double dt = now - last_goto_time;
    if(last_goto_time == 0 || dt <= 0 || dt > 10){
        dt = getCurrentPollingPeriod() / 1000.;
    }
    last_goto_time = now;

    bool ra_done = false, de_done = false;

    // DE
    double distance_DE = remainder(goto_target_DE - _de, 360.);
    if (fabs(distance_DE) < GOTO_STOP_DISTANCE){
        slew_DE_speed = 0;
        de_done = true;
    }else{
        slew_DE_speed = gotoSpeed(distance_DE, dt);
    }

    // RA
    double lst = get_local_sidereal_time(m_Location.longitude);
    if(TrackState == SCOPE_PARKING){
        // Le park vise un angle horaire fixe, sans suivi
        goto_target_RA = range24(lst - GetAxis1Park());
    }
    double target_HA, current_HA;
    //if(goto_target_DE < 90.){
        target_HA = rangeHA(lst - goto_target_RA);
    //    LOGF_INFO("goto_target_DE=%f < 90 target_HA=rangeHA(lst - goto_target_RA)=%f lst=%f goto_target_RA=%f",goto_target_DE,target_HA,lst,goto_target_RA);
    //}else{
    //    target_HA = rangeHA(lst - goto_target_RA + 12.);
    //    LOGF_INFO("goto_target_DE=%f >= 90 target_HA=rangeHA(lst - goto_target_RA + 12.)=%f lst=%f goto_target_RA=%f",goto_target_DE,target_HA,lst,goto_target_RA);
    //}
    //if(_de < 90.){
        current_HA = rangeHA(lst - _ra);
    //}else{
    //    current_HA = rangeHA(lst - _ra + 12.);
    //}

    double distance_RA = rangeHA(target_HA - current_HA) * -15.; // between -180 and 180
    if (fabs(distance_RA) < GOTO_STOP_DISTANCE){
        slew_RA_speed = 0;
        ra_done=true;
    }else{
        slew_RA_speed = gotoSpeed(distance_RA, dt);
    }
    LOGF_DEBUG("GOTO: dt=%.2f dRA=%f sRA=%f dDE=%f sDE=%f tHA=%f cHA=%f tDE=%f cDE=%f lst=%f tRA=%f cRA=%f", dt, distance_RA,slew_RA_speed, distance_DE,slew_DE_speed,target_HA,current_HA, goto_target_DE, _de, lst,goto_target_RA, _ra);

    goto_active = !(ra_done && de_done);
    if(ra_done && de_done){
        goto_active = false;
        last_goto_time = 0;
        if(TrackState == SCOPE_PARKING){
            SetParked(true); // TrackState = SCOPE_PARKED : updateSpeed arrête le suivi
            recordParkState();
        }else{
            EqNP.setState(IPS_OK);
            EqNP.apply();
            LOG_INFO("GOTO successful");
            TrackState = SCOPE_TRACKING;
        }
    }

    if(!updateSpeed()){
        LOG_WARN("GOTO: speed update failed, retrying at next poll");
    }

}

// Vitesse (multiple de la vitesse sidérale) pour une distance en degrés.
// Loin de la cible : GOTO_SPEED. Dans les GOTO_SLOW_DISTANCE derniers degrés, proportionnelle à la
// distance, mais pas moins de GOTO_MIN_SPEED : sans ce plancher la fin de l'approche est une
// exponentielle lente (constante de temps ~0,9 s avec GOTO_SLOW_DISTANCE = 1,5°). La vitesse est enfin plafonnée pour ne pas
// parcourir plus de GOTO_MAX_STEP_RATIO de la distance restante en dt secondes : sinon la monture
// dépasse la cible à chaque lecture et oscille autour. Ce plafond l'emporte sur le plancher dans les
// toutes dernières secondes d'arc.
double Astroid::gotoSpeed(double distance, double dt)
{
    const double sidereal_deg_s = TRACKRATE_SIDEREAL / 3600.;
    double speed = fmax(GOTO_MIN_SPEED, GOTO_SPEED / GOTO_SLOW_DISTANCE * fabs(distance));
    double max_step_speed = GOTO_MAX_STEP_RATIO * fabs(distance) / (sidereal_deg_s * dt);
    return copysign(fmin(GOTO_SPEED, fmin(speed, max_step_speed)), distance);
}


// Force de to be within -90..90 otherwise add +12h to ra and correct de. Return true if already in -90..90
bool Astroid::normalize_ra_de(double *ra, double *de){
    *de = mod360(*de+90)-90; // de is now within -90 and 270
    if(*de>90){
        *de=180-*de;
        *ra=mod24(*ra+12);
        return false;
    }
    return true;
}

bool Astroid::commandApplied() const
{
    return command.speed_ha==last_status.move_speed_ha &&
           command.speed_de==last_status.move_speed_de &&
           command.power_ha==last_status.power_ha &&
           command.power_de==last_status.power_de &&
           command.power_aux_1==last_status.power_aux_1 &&
           command.power_aux_2==last_status.power_aux_2 &&
           command.power_aux_3==last_status.power_aux_3 &&
           command.speed_focus==last_status.move_speed_focus;
}

bool Astroid::sendCommand(bool ack)
{
    int nbytes_written = 0;
    uint8_t cmd[32];
    command.get_bytes(cmd);
    //uint8_t cmd[]={0xFF, 0xEE, 0xDD, 0xCC, 0xBB, 0xAA, 0x99, 0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, 0x00,0xFF, 0xEE, 0xDD, 0xCC, 0xBB, 0xAA, 0x99, 0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, 0x42};

    char hex_cmd[32 * 3 + 1] = {0};

    hexDump(hex_cmd, cmd, 32);

    LOGF_DEBUG("CMD %s", hex_cmd);

    errno = 0;

    nbytes_written = write(PortFD, cmd, 32);


    //tcflush(PortFD, TCIOFLUSH);

    if (nbytes_written != 32)
    {
        LOGF_ERROR("nbytes_written: %d < 32 errno=%d", nbytes_written, errno);
        return false;
    }

    tcdrain(PortFD);
    command_time = monotonicNow();
    command_unchecked = !ack;

    // Sans relecture (guidage) : retour immédiat, ReadScopeStatus vérifiera la commande plus tard
    if(!ack){
        return true;
    }

    usleep(10000);
    tcflush(PortFD, TCIOFLUSH);
    usleep(10000);

    if(!readStatus()){
        LOGF_INFO("CMD check first try failed, errno=%d", errno);
        if(!readStatus()){
            LOG_ERROR("CMD check failed: cannot read status after 2 tries");
            return false;
        }
    }


    if(commandApplied()){
        LOG_DEBUG("CMD check OK");
        return true;
    }

    LOGF_INFO("speed_ha: %f %f",command.speed_ha,last_status.move_speed_ha);
    LOGF_INFO("speed_de: %f %f",command.speed_de,last_status.move_speed_de);
    LOGF_INFO("speed_focus: %f %f",command.speed_focus,last_status.move_speed_focus);
    LOGF_INFO("power_ha: %f %f",command.power_ha,last_status.power_ha);
    LOGF_INFO("power_de: %f %f",command.power_de,last_status.power_de);
    LOGF_INFO("power_aux_1: %d %d",command.power_aux_1,last_status.power_aux_1);
    LOGF_INFO("power_aux_2: %d %d",command.power_aux_2,last_status.power_aux_2);
    LOGF_INFO("power_aux_3: %d %d",command.power_aux_3,last_status.power_aux_3);

    LOG_WARN("CMD check failed: incorrect return. Retrying");
    usleep(10000);
    tcflush(PortFD, TCIOFLUSH);
    usleep(10000);

    errno = 0;
    nbytes_written = write(PortFD, cmd, 32);

    if (nbytes_written != 32)
    {
        LOGF_ERROR("nbytes_written: %d < 32 errno=%d", nbytes_written, errno);
        return false;
    }

    tcdrain(PortFD);
    command_time = monotonicNow();
    usleep(10000);

    if(!readStatus()){
        LOG_DEBUG("CMD check first try failed");
        if(!readStatus()){
            LOG_ERROR("CMD check failed: cannot read status after 2 tries");
            return false;
        }
    }

    if(commandApplied()){
        LOG_DEBUG("CMD check OK");
        return true;
    }

    LOG_ERROR("CMD check failed: incorrect return x2");

    return false;
}

bool Astroid::Goto(double RA, double DE)
{
    stopSatellite("GOTO requested");

    int target_pier_side = TargetPierSideSP.findOnSwitchIndex();

    if(target_pier_side == PIER_AUTO){
        target_pier_side = expectedPierSide(RA);
    }
    if(target_pier_side == PIER_CURRENT){
        target_pier_side = getPierSide();
    }
    if(target_pier_side == PIER_UNKNOWN){
        target_pier_side = PIER_WEST;
    }

    normalize_ra_de(&RA, &DE);

    char RAStr[20]={0}, DecStr[20]={0};
    fs_sexa(RAStr, RA, 2, 3600);
    fs_sexa(DecStr, DE, 2, 3600);

    if(target_pier_side == PIER_WEST){
        goto_target_RA = RA;
        goto_target_DE = DE;
        LOGF_INFO("Slewing to:  RA %s - DEC %s - Pier West", RAStr, DecStr);
    }else{
        goto_target_RA = range24(RA + 12);
        goto_target_DE = 180. - DE;
        LOGF_INFO("Slewing to:  RA %s - DEC %s - Pier East", RAStr, DecStr);
    }

    goto_active = true;
    last_goto_time = 0;
    TrackState = SCOPE_SLEWING;

    return true;
}

bool Astroid::Sync(double RA, double DE)
{
    stopSatellite("sync requested");

    int target_pier_side = TargetPierSideSP.findOnSwitchIndex();

    if(target_pier_side == PIER_AUTO){
        target_pier_side = expectedPierSide(RA);
        LOGF_INFO("Syncing to RA %f autodetected PIER %d", RA, target_pier_side);
        LOGF_INFO("get_local_sidereal_time: %f m_Location.longitude: %f get_local_hour_angle(lst, ra): %f", get_local_sidereal_time(m_Location.longitude), m_Location.longitude, get_local_hour_angle(get_local_sidereal_time(m_Location.longitude), RA));
    }
    if(target_pier_side == PIER_CURRENT){
        target_pier_side = getPierSide();
    }
    if(target_pier_side == PIER_UNKNOWN){
        target_pier_side = PIER_WEST;
    }

    normalize_ra_de(&RA, &DE);


    char RAStr[20]={0}, DecStr[20]={0};
    fs_sexa(RAStr, RA, 2, 3600);
    fs_sexa(DecStr, DE, 2, 3600);

    sync_step_HA = last_status.getHA();
    sync_step_DE = last_status.getDE();
    if(target_pier_side == PIER_WEST){
        sync_coord_HA = range24(get_local_sidereal_time(m_Location.longitude) - RA);
        sync_coord_DE = DE;
        LOGF_INFO("Sync to:  RA %s - DEC %s - Pier West", RAStr, DecStr);
    }else{
        sync_coord_HA = range24(get_local_sidereal_time(m_Location.longitude) - RA + 12);
        sync_coord_DE = 180. - DE;
        LOGF_INFO("Sync to:  RA %s - DEC %s - Pier East", RAStr, DecStr);
    }

    return true;
}



// Park : GOTO vers l'angle horaire et la déclinaison mécaniques enregistrés, sans suivi, puis arrêt
bool Astroid::Park()
{
    stopSatellite("park requested");

    goto_target_DE = GetAxis2Park();
    goto_target_RA = range24(get_local_sidereal_time(m_Location.longitude) - GetAxis1Park()); // recalculé à chaque lecture
    goto_active = true;
    last_goto_time = 0;
    TrackState = SCOPE_PARKING;

    char HAStr[20]={0}, DecStr[20]={0};
    fs_sexa(HAStr, GetAxis1Park(), 2, 3600);
    fs_sexa(DecStr, GetAxis2Park(), 2, 3600);
    LOGF_INFO("Parking to mechanical HA %s - DEC %s", HAStr, DecStr);

    return updateSpeed();
}

bool Astroid::UnPark()
{
    SetParked(false);
    TrackState = SCOPE_TRACKING;
    return updateSpeed();
}

bool Astroid::SetCurrentPark()
{
    SetAxis1Park(rangeHA(_ha));
    SetAxis2Park(_de);
    return true;
}

bool Astroid::SetDefaultPark()
{
    SetAxis1Park(PARK_DEFAULT_HA);
    SetAxis2Park(PARK_DEFAULT_DE);
    return true;
}

// Mémorise les compteurs de pas qui correspondent à la position de park, avec l'horloge du firmware
// et celle du système pour savoir au prochain démarrage si la carte a redémarré entre-temps
void Astroid::recordParkState()
{
    ParkStateNP[PARK_STATE_STEP_HA].setValue(last_status.getHA());
    ParkStateNP[PARK_STATE_STEP_DE].setValue(last_status.getDE());
    ParkStateNP[PARK_STATE_FW_MS].setValue(last_status.ms_count);
    ParkStateNP[PARK_STATE_TIME].setValue(time(nullptr));
    ParkStateNP.setState(IPS_OK);
    ParkStateNP.apply();
    saveConfig(true); // toute la config : l'enregistrement d'une seule propriété ne l'ajoute pas si elle n'y est pas encore
}

// Monture parquée à la connexion : recale la synchronisation sur la position de park.
// - Carte non redémarrée (horloge du firmware cohérente avec le temps écoulé) : la position de park
//   correspond aux compteurs enregistrés au park.
// - Carte redémarrée (USB : chaque connexion la redémarre) : ses compteurs partent de 0 à la mise sous
//   tension, monture au park. Le firmware suit dès le démarrage : la monture n'est donc plus tout à fait
//   au park, mais les compteurs le savent.
void Astroid::restoreParkSync()
{
    double elapsed = difftime(time(nullptr), static_cast<time_t>(ParkStateNP[PARK_STATE_TIME].getValue()));
    double park_ms = ParkStateNP[PARK_STATE_FW_MS].getValue();
    double expected_ms = park_ms + elapsed * 1000.;
    // Tolérance : résolution de l'heure système, plus la dérive de l'horloge de la carte (~90 ppm mesurés)
    double tolerance_ms = (PARK_SAME_BOOT_TOLERANCE + PARK_CLOCK_DRIFT * elapsed) * 1000.;
    bool same_boot = park_ms >= 0 && elapsed >= 0 && last_status.ms_count >= park_ms &&
                     fabs(last_status.ms_count - expected_ms) < tolerance_ms;

    sync_step_HA = same_boot ? ParkStateNP[PARK_STATE_STEP_HA].getValue() : 0;
    sync_step_DE = same_boot ? ParkStateNP[PARK_STATE_STEP_DE].getValue() : 0;
    sync_coord_HA = range24(GetAxis1Park());
    sync_coord_DE = GetAxis2Park();

    double moved = (last_status.getHA() - sync_step_HA) / STEP_BY_TURN * 360. * 60.;
    LOGF_INFO("Position restored from the park position (%s), %.1f' from it in HA",
              same_boot ? "mount controller not restarted" : "mount controller restarted at the park position", moved);
}

bool Astroid::ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n)
{
    if (dev != nullptr && strcmp(dev, getDeviceName()) == 0)
    {
        // Guide Rate
        if (strcmp(name, "GUIDE_RATE") == 0)
        {
            GuideRateNP.update(values, names, n);
            GuideRateNP.setState(IPS_OK);
            GuideRateNP.apply();
            return true;
        }

        // For guiding pulse, let's pass the properties up to the guide framework
        if (GuideNSNP.isNameMatch(name) || GuideWENP.isNameMatch(name))
        {
            GI::processNumber(dev, name, values, names, n);
            return true;
        }

        // Décalages du suivi satellite saisis à la main
        if (SatOffsetsNP.isNameMatch(name))
        {
            // valeurs courantes (intégrées) pour les éléments non envoyés
            integrateSatOffsets();
            publishSatOffsets();
            if (!SatOffsetsNP.update(values, names, n)){
                SatOffsetsNP.setState(IPS_ALERT);
                SatOffsetsNP.apply();
                LOG_ERROR("Satellite offsets out of range");
                return true;
            }
            sat_off_ha = SatOffsetsNP[SAT_OFF_HA].getValue() / 60.;
            sat_off_de = SatOffsetsNP[SAT_OFF_DE].getValue() / 60.;
            sat_off_clock = SatOffsetsNP[SAT_OFF_CLOCK].getValue();
            sat_off_plane = SatOffsetsNP[SAT_OFF_PLANE].getValue();
            SatOffsetsNP.setState(IPS_OK);
            SatOffsetsNP.apply();
            return true;
        }

        // Aux
        if (AuxNP.isNameMatch(name))
        {
            AuxNP.update(values, names, n);
            AuxNP.setState(IPS_BUSY);
            AuxNP.apply();

            command.power_aux_1 = (uint16_t)AuxNP[0].getValue();
            command.power_aux_2 = (uint16_t)AuxNP[1].getValue();
            command.power_aux_3 = (uint16_t)AuxNP[2].getValue();
            LOGF_INFO("AUX: %f %f %f / %d %d %d",AuxNP[0].getValue(),AuxNP[1].getValue(),AuxNP[2].getValue(),command.power_aux_1,command.power_aux_2,command.power_aux_3);
            if(!sendCommand(true)){
                AuxNP.setState(IPS_ALERT);
                AuxNP.apply("Failed to update the aux");
            }else{
                AuxNP.setState((AuxNP[0].getValue()==0 && AuxNP[1].getValue()==0 && AuxNP[2].getValue()==0) ? IPS_IDLE : IPS_OK);
                AuxNP.apply();
            }
            readStatus();
            LOGF_INFO("read_back: %d %d %d", last_status.power_aux_1, last_status.power_aux_2, last_status.power_aux_3);
            return true;
        }
        // FOCUSER_CAN_ABORT
        if (strstr(name, "FOCUS_"))
             return INDI::FocuserInterface::processNumber(dev, name, values, names, n);
    }

    // Otherwise, send it up the chains to INDI::Telescope to process any further properties
    return INDI::Telescope::ISNewNumber(dev, name, values, names, n);
}

bool Astroid::ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n){

    if (dev != nullptr && strcmp(dev, getDeviceName()) == 0)
    {
        //  This one is for us
        if (TargetPierSideSP.isNameMatch(name)){
            TargetPierSideSP.setState(IPS_OK);
            TargetPierSideSP.update(states, names, n);
            //  Update client display
            TargetPierSideSP.apply();
            return true;
        }
        if (TrackSatSP.isNameMatch(name)){
            TrackSatSP.update(states, names, n);
            if (TrackSatSP.findOnSwitchIndex() == SAT_TRACK){
                stopSatellite("restarted"); // envoyé : startSatellite peut échouer
                bool ok = startSatellite();
                TrackSatSP.reset();
                TrackSatSP[ok ? SAT_TRACK : SAT_HALT].setState(ISS_ON);
                TrackSatSP.setState(ok ? IPS_BUSY : IPS_ALERT);
                TrackSatSP.apply();
            }else if (sat_active){
                stopSatellite("halted");
            }else{
                TrackSatSP.setState(IPS_IDLE);
                TrackSatSP.apply();
            }
            return true;
        }
        if (SatSegmentSP.isNameMatch(name)){
            SatSegmentSP.update(states, names, n);
            SatSegmentSP.setState(IPS_OK);
            SatSegmentSP.apply();
            if (sat_active){
                LOG_INFO("The new pass segment will be used at the next start of the satellite tracking");
            }
            return true;
        }
        if (SatCorrectionSP.isNameMatch(name)){
            integrateSatOffsets(); // les corrections en cours jusqu'ici suivent l'ancien mode
            SatCorrectionSP.update(states, names, n);
            SatCorrectionSP.setState(IPS_OK);
            SatCorrectionSP.apply();
            return true;
        }
        if (SatOffsetsResetSP.isNameMatch(name)){
            integrateSatOffsets();
            sat_off_ha = sat_off_de = sat_off_clock = sat_off_plane = 0;
            publishSatOffsets();
            SatOffsetsResetSP.reset();
            SatOffsetsResetSP.setState(IPS_OK);
            SatOffsetsResetSP.apply();
            LOG_INFO("Satellite offsets reset");
            return true;
        }
        if (strstr(name, "FOCUS_"))
             return INDI::FocuserInterface::processSwitch(dev, name, states, names, n);
    }

    return INDI::Telescope::ISNewSwitch(dev, name, states, names, n);
}

bool Astroid::ISNewText(const char *dev, const char *name, char *texts[], char *names[], int n)
{
    if (dev != nullptr && strcmp(dev, getDeviceName()) == 0)
    {
        // Orbite : TLE ou OMM (KVN, XML, JSON), détecté automatiquement
        if (TLEtoTrackTP.isNameMatch(name)){
            TLEtoTrackTP.update(texts, names, n);
            sat::Orbit orbit;
            std::string err;
            if (!orbit.parse(TLEtoTrackTP[0].getText(), err)){
                // sinon un Track suivrait l'orbite précédente alors que le texte affiché est autre
                stopSatellite("invalid orbit");
                sat_orbit = sat::Orbit();
                TLEtoTrackTP.setState(IPS_ALERT);
                TLEtoTrackTP.apply();
                LOGF_ERROR("Invalid orbit: %s", err.c_str());
                return true;
            }
            stopSatellite("new orbit loaded");
            // Les décalages restent d'un passage à l'autre pour le même objet
            if (orbit.name() != sat_orbit.name()){
                sat_off_ha = sat_off_de = sat_off_clock = sat_off_plane = 0;
                publishSatOffsets();
            }
            sat_orbit = orbit;
            double age = sat::jdNow() - orbit.epochJd();
            LOGF_INFO("Orbit of %s loaded (%s), epoch %s UTC", orbit.name().c_str(), orbit.format().c_str(),
                      sat::formatIsoUtc(orbit.epochJd()).c_str());
            if (std::fabs(age) > 7){
                LOGF_WARN("The orbital elements are %.0f days old: the position may be inaccurate", age);
            }
            TLEtoTrackTP.setState(IPS_OK);
            TLEtoTrackTP.apply();
            return true;
        }
        if (SatPassWindowTP.isNameMatch(name)){
            SatPassWindowTP.update(texts, names, n);
            double start, end;
            if (!sat::parseIsoUtc(SatPassWindowTP[SAT_PASS_WINDOW_START].getText(), start)
                    || !sat::parseIsoUtc(SatPassWindowTP[SAT_PASS_WINDOW_END].getText(), end)){
                SatPassWindowTP.setState(IPS_ALERT);
                SatPassWindowTP.apply();
                LOG_ERROR("Invalid pass window: dates must be UTC, in ISO format (2026-10-09T21:15:00)");
                return true;
            }
            sat_window_start = start;
            sat_window_end = end;
            SatPassWindowTP.setState(IPS_OK);
            SatPassWindowTP.apply();
            return true;
        }
    }

    return INDI::Telescope::ISNewText(dev, name, texts, names, n);
}

bool Astroid::updateSpeed(bool ack){

    if(TrackState == SCOPE_SLEWING || TrackState == SCOPE_TRACKING){
        switch(track_mode){
            case TRACK_SIDEREAL:
                track_speed_HA = 1;
                track_speed_DE = 0;
                break;
            case TRACK_SOLAR:
                track_speed_HA = TRACKRATE_SOLAR/TRACKRATE_SIDEREAL;
                track_speed_DE = 0;
                break;
            case TRACK_LUNAR:
                track_speed_HA = TRACKRATE_LUNAR/TRACKRATE_SIDEREAL;
                track_speed_DE = 0;
                break;
            case TRACK_CUSTOM:
                track_speed_HA = track_custom_speed_HA;
                track_speed_DE = track_custom_speed_DE;
                break;
            default:
                track_speed_HA = 1;
                track_speed_DE = 0;
        }
    }else{
        track_speed_HA = 0;
        track_speed_DE = 0;
    }

    // Pendant le suivi d'un satellite, processSatellite calcule directement les vitesses des axes
    double speed_DE = sat_active ? sat_speed_DE : track_speed_DE+slew_DE_speed;
    double speed_HA = sat_active ? sat_speed_HA : track_speed_HA-slew_RA_speed;

    command.speed_ha = speed_HA;
    command.speed_de = speed_DE;
    command.power_ha = power_HA;
    command.power_de = power_DE;
    command.speed_focus = slew_focus_speed;
    command.power_focus = power_FOCUS;

    if(!sendCommand(ack)){
        TrackRateNP.setState(IPS_ALERT);
        TrackRateNP.apply("Failed to update the speed");
        resend_needed = true;
        return false;
    }
    resend_needed = false;

    if(sat_active){
        return true;
    }

    TrackRateNP[AXIS_RA].setValue(track_speed_HA*TRACKRATE_SIDEREAL);
    TrackRateNP[AXIS_DE].setValue(track_speed_DE*TRACKRATE_SIDEREAL);
    TrackRateNP.setState((track_speed_HA == 0 && track_speed_DE == 0) ? IPS_IDLE : IPS_OK);
    TrackRateNP.apply();

    return true;
}

bool Astroid::Abort()
{
    stopSatellite("aborted", IPS_IDLE, false);
    goto_active = false;
    slew_DE_speed = 0;
    slew_RA_speed = 0;
    track_speed_DE = 0;
    track_speed_HA = fmax(fmin(1,track_speed_HA),0); // clip between 0 and 1
    TrackState = SCOPE_TRACKING;

    return updateSpeed();
}

bool Astroid::MoveNS(INDI_DIR_NS dir, TelescopeMotionCommand command)
{
    // Pendant le suivi d'un satellite, le joystick déplace la position suivie (voir SAT_CORRECTION_MODE)
    if(sat_active){
        integrateSatOffsets();
        sat_rate_n_move = (command == MOTION_START) ? (dir == DIRECTION_NORTH ? 1. : -1.) * motion_speeds[SlewRateSP.findOnSwitchIndex()] : 0;
        return true;
    }

    if(command==MOTION_START){
        slew_DE_speed = (dir == DIRECTION_NORTH ? -1.: 1.) * motion_speeds[SlewRateSP.findOnSwitchIndex()] * (getPierSide() == PIER_EAST ? 1 : -1);
    }else{ // MOTION_STOP
        slew_DE_speed = 0;
    }

    return updateSpeed();
}

bool Astroid::MoveWE(INDI_DIR_WE dir, TelescopeMotionCommand command)
{
    if(sat_active){
        integrateSatOffsets();
        sat_rate_w_move = (command == MOTION_START) ? (dir == DIRECTION_WEST ? 1. : -1.) * motion_speeds[SlewRateSP.findOnSwitchIndex()] : 0;
        return true;
    }

    if(command==MOTION_START){
        slew_RA_speed = (dir == DIRECTION_EAST ? 1.: -1.) * motion_speeds[SlewRateSP.findOnSwitchIndex()];
    }else{ // MOTION_STOP
        slew_RA_speed = 0;
    }

    return updateSpeed();
}

// Pilier Est, l'axe DE mécanique est au-delà de 90° : la déclinaison vraie vaut 180 - DE mécanique,
// donc aller au Nord demande une vitesse mécanique négative (même convention que MoveNS)
IPState Astroid::GuideNorth(uint32_t ms)
{
    LOGF_DEBUG("Guiding: N %u ms", ms);
    if(sat_active){
        return satGuidePulse(true, GuideRateNP[AXIS_DE].getValue(), ms);
    }
    return guidePulse(true, GuideRateNP[AXIS_DE].getValue() * (getPierSide() == PIER_EAST ? -1 : 1), ms);
}

IPState Astroid::GuideSouth(uint32_t ms)
{
    LOGF_DEBUG("Guiding: S %u ms", ms);
    if(sat_active){
        return satGuidePulse(true, -GuideRateNP[AXIS_DE].getValue(), ms);
    }
    return guidePulse(true, GuideRateNP[AXIS_DE].getValue() * (getPierSide() == PIER_EAST ? 1 : -1), ms);
}

IPState Astroid::GuideEast(uint32_t ms)
{
    LOGF_DEBUG("Guiding: E %u ms", ms);
    if(sat_active){
        return satGuidePulse(false, -GuideRateNP[AXIS_RA].getValue(), ms);
    }
    return guidePulse(false, GuideRateNP[AXIS_RA].getValue(), ms);
}

IPState Astroid::GuideWest(uint32_t ms)
{
    LOGF_DEBUG("Guiding: W %u ms", ms);
    if(sat_active){
        return satGuidePulse(false, GuideRateNP[AXIS_RA].getValue(), ms);
    }
    return guidePulse(false, -GuideRateNP[AXIS_RA].getValue(), ms);
}

// Impulsion sur l'axe DE (ns) ou RA. Début et fin sont envoyés sans relecture du statut (qui
// bloquerait ~200 ms et allongerait l'impulsion d'autant), ReadScopeStatus les vérifie ensuite.
// Le timer d'arrêt est posé avant l'envoi : début et fin subissent alors le même délai de
// transmission (~35 ms à 9600 bauds), qui est aussi la durée minimale d'une impulsion.
bool Astroid::pulseActive() const
{
    return (GuideNSTID >= 0 && !sat_guide_ns) || (GuideWETID >= 0 && !sat_guide_we);
}

IPState Astroid::guidePulse(bool ns, double speed, uint32_t ms)
{
    if (isParked())
    {
        LOG_WARN("Guiding pulse ignored: the mount is parked");
        return IPS_ALERT;
    }

    int &tid = ns ? GuideNSTID : GuideWETID;
    double &slew = ns ? slew_DE_speed : slew_RA_speed;

    if (tid >= 0)
    {
        IERmTimer(tid);
        tid = -1;
    }
    // l'impulsion remplacée était peut-être une correction de suivi satellite
    (ns ? sat_guide_ns : sat_guide_we) = false;
    (ns ? sat_rate_n_guide : sat_rate_w_guide) = 0;

    slew = speed;
    tid = IEAddTimer(static_cast<int>(ms), ns ? stopNSPulseHelper : stopWEPulseHelper, this);

    if (!updateSpeed(false))
    {
        IERmTimer(tid);
        tid = -1;
        slew = 0; // l'arrêt est renvoyé au prochain poll (resend_needed)
        return IPS_ALERT;
    }
    (ns ? pulse_start_ns : pulse_start_we) = command_time;

    return IPS_BUSY;
}

void Astroid::stopNSPulseHelper(void *p)
{
    static_cast<Astroid *>(p)->stopNSPulse();
}

void Astroid::stopWEPulseHelper(void *p)
{
    static_cast<Astroid *>(p)->stopWEPulse();
}

void Astroid::stopNSPulse(){
    GuideNSTID = -1;
    if(sat_guide_ns){
        // Correction du suivi satellite : rien à envoyer, processSatellite en tient compte
        integrateSatOffsets();
        sat_rate_n_guide = 0;
        sat_guide_ns = false;
        GuideNSNP.setState(IPS_IDLE);
        GuideNSNP[0].setValue(0);
        GuideNSNP[1].setValue(0);
        GuideNSNP.apply();
        return;
    }

    slew_DE_speed = 0;
    if(updateSpeed(false)){
        GuideNSNP.setState(IPS_IDLE);
        LOGF_DEBUG("Guiding: DEC axis stopped, pulse lasted %.0f ms", (command_time - pulse_start_ns) * 1000);
    }else{
        GuideNSNP.setState(IPS_ALERT);
        LOG_ERROR("Failed to stop DEC axis.");
    }

    GuideNSTID = -1;
    GuideNSNP[0].setValue(0);
    GuideNSNP[1].setValue(0);
    GuideNSNP.apply();
}

void Astroid::stopWEPulse(){
    GuideWETID = -1;
    if(sat_guide_we){
        integrateSatOffsets();
        sat_rate_w_guide = 0;
        sat_guide_we = false;
        GuideWENP.setState(IPS_IDLE);
        GuideWENP[0].setValue(0);
        GuideWENP[1].setValue(0);
        GuideWENP.apply();
        return;
    }

    slew_RA_speed = 0;
    if(updateSpeed(false)){
        GuideWENP.setState(IPS_IDLE);
        LOGF_DEBUG("Guiding: RA axis stopped, pulse lasted %.0f ms", (command_time - pulse_start_we) * 1000);
    }else{
        GuideWENP.setState(IPS_ALERT);
        LOG_ERROR("Failed to stop RA axis.");
    }

    GuideWETID = -1;
    GuideWENP[0].setValue(0);
    GuideWENP[1].setValue(0);
    GuideWENP.apply();
}


bool Astroid::SetTrackMode(uint8_t mode)
{
    track_mode = mode;

    return updateSpeed();
}

bool Astroid::SetTrackEnabled(bool enabled)
{
    stopSatellite(enabled ? "tracking enabled" : "tracking disabled", IPS_IDLE, false);
    TrackState = (enabled ? SCOPE_TRACKING : SCOPE_IDLE);

    return updateSpeed();
}

bool Astroid::SetTrackRate(double raRate, double deRate)
{
    track_custom_speed_HA = raRate / TRACKRATE_SIDEREAL;
    track_custom_speed_DE = deRate / TRACKRATE_SIDEREAL;

    return updateSpeed();
}



bool Astroid::saveConfigItems(FILE *fp)
{
    INDI::Telescope::saveConfigItems(fp);
    FI::saveConfigItems(fp);
    FocusSpeedNP.save(fp);
    GuideRateNP.save(fp);
    SatSegmentSP.save(fp);
    SatCorrectionSP.save(fp);
    ParkStateNP.save(fp);
    return true;
}

void Astroid::hexDump(char * buf, const uint8_t * data, int size)
{
    for (int i = 0; i < size; i++)
        sprintf(buf + 3 * i, "%02X ", data[i]);

    if (size > 0)
        buf[3 * size - 1] = '\0';
}

double Astroid::mod360(double x) {

    double res = fmod(x,360.);
    res += (res < 0 ? 360. : 0);
    return res;
}

double Astroid::mod24(double x) {

    double res = fmod(x,24.);
    res += (res < 0 ? 24. : 0);
    return res;
}

// La vitesse n'est utilisée qu'au prochain mouvement : rien à envoyer à la monture
bool Astroid::SetFocuserSpeed(int speed){
    if(speed < 1){
        return false;
    }
    focus_speed = speed;
    return true;
}

// Fait tourner le focuser à speed pas/s pendant ms millisecondes
IPState Astroid::startFocus(FocusDirection dir, double speed, uint32_t ms)
{
    LOGF_DEBUG("Focus: dir=%d speed=%.0f steps/s duration=%u ms", dir, speed, ms);

    if (FocusTID >= 0)
    {
        IERmTimer(FocusTID);
        FocusTID = -1;
    }

    // Durée nulle (FOCUS_TIMER = 0) : arrêt
    if (ms == 0 || speed <= 0)
    {
        slew_focus_speed = 0;
        return updateSpeed() ? IPS_OK : IPS_ALERT;
    }

    bool inward = (dir == FOCUS_INWARD) != focus_reversed;
    slew_focus_speed = (inward ? 1 : -1) * speed;

    // Timer posé avant l'envoi, pour que la relecture du statut n'allonge pas le mouvement
    FocusTID = IEAddTimer(static_cast<int>(ms), stopFocusPulseHelper, this);

    if (!updateSpeed())
    {
        IERmTimer(FocusTID);
        FocusTID = -1;
        slew_focus_speed = 0; // l'arrêt est renvoyé au prochain poll (resend_needed)
        return IPS_ALERT;
    }

    return IPS_BUSY;
}

IPState Astroid::MoveFocuser(FocusDirection dir, int speed, uint16_t duration)
{
    return startFocus(dir, speed, duration);
}

// 1 tick = 1 pas moteur
IPState Astroid::MoveRelFocuser(FocusDirection dir, uint32_t ticks)
{
    uint32_t ms = static_cast<uint32_t>(lround(ticks * 1000. / focus_speed));
    return startFocus(dir, focus_speed, ms);
}

bool Astroid::ReverseFocuser(bool enabled)
{
    focus_reversed = enabled;
    return true;
}

bool Astroid::AbortFocuser()
{
    if (FocusTID >= 0)
    {
        IERmTimer(FocusTID);
        FocusTID = -1;
    }
    slew_focus_speed = 0;

    // FI remet FocusRelPosNP à IDLE après un abort, mais pas FocusTimerNP
    FocusTimerNP[0].setValue(0);
    FocusTimerNP.setState(IPS_IDLE);
    FocusTimerNP.apply();

    // En cas d'échec, l'arrêt est renvoyé au prochain poll (resend_needed)
    return updateSpeed(true);
}

void Astroid::stopFocusPulseHelper(void *p)
{
    static_cast<Astroid *>(p)->stopFocusPulse();
}

void Astroid::stopFocusPulse(){
    slew_focus_speed = 0;
    if(updateSpeed()){
        FocusTimerNP.setState(IPS_OK);
        FocusRelPosNP.setState(IPS_OK);
        LOG_DEBUG("Focus stopped.");
    }else{
        FocusTimerNP.setState(IPS_ALERT);
        FocusRelPosNP.setState(IPS_ALERT);
        LOG_ERROR("Failed to stop Focus.");
    }

    FocusTID = -1;
    FocusTimerNP[0].setValue(0);
    FocusRelPosNP[0].setValue(0);
    FocusTimerNP.apply();
    FocusRelPosNP.apply();
}

///////////////////////////////////////////////////////////////////////////////
/// Suivi de satellites
///
/// Le satellite est suivi en angle horaire / déclinaison, sans retournement : le côté du pilier est
/// choisi pour tout le segment du passage (du lever au méridien, ou du méridien au coucher). La
/// monture se place d'abord là où sera le satellite à l'instant sat_t0, l'y attend immobile, puis
/// le suit : à chaque lecture du statut, vitesse = vitesse de la cible + correction de l'écart.
///////////////////////////////////////////////////////////////////////////////

static const double SIDEREAL_DEG_S = TRACKRATE_SIDEREAL / 3600.;

sat::Site Astroid::satSite() const
{
    sat::Site site;
    site.lat_deg = m_Location.latitude;
    site.lon_deg = m_Location.longitude;
    site.elev_m = m_Location.elevation;
    site.refraction = true; // la position apparente du satellite, comme celle des étoiles pointées
    return site;
}

// Position du satellite décalée (SAT_OFFSETS). Avec rates, décalages extrapolés de dt secondes.
bool Astroid::satLook(double jd, sat::Look &look, const SatOffsetRates *rates, double dt)
{
    double clock = sat_off_clock, plane = sat_off_plane, off_ha = sat_off_ha, off_de = sat_off_de;
    if (rates)
    {
        clock += rates->clock * dt;
        plane += rates->plane * dt;
        off_ha += rates->ha * dt;
        off_de += rates->de * dt;
    }
    if (!sat_orbit.look(jd, satSite(), look, clock, plane))
        return false;
    look.ha_deg = sat::wrap180(look.ha_deg + off_ha);
    look.de_deg += off_de;
    return true;
}

// Coordonnées mécaniques (deg) du côté du pilier choisi : mêmes conventions que Goto()
void Astroid::satMechanical(const sat::Look &look, double &ha_mech, double &de_mech) const
{
    if (sat_pier == PIER_WEST)
    {
        ha_mech = look.ha_deg;
        de_mech = look.de_deg;
    }
    else
    {
        ha_mech = sat::wrap180(look.ha_deg - 180.);
        de_mech = 180. - look.de_deg;
    }
}

bool Astroid::startSatellite()
{
    if (isParked())
    {
        LOG_ERROR("Satellite tracking: unpark the mount first");
        return false;
    }

    if (!sat_orbit.valid())
    {
        LOG_ERROR("Satellite tracking: no orbit loaded (SAT_TLE_TEXT)");
        return false;
    }

    // Premier passage qui recoupe la fenêtre ; sans fenêtre (ou fenêtre passée) : le prochain dans les 24 h
    double now = sat::jdNow();
    double from = now, to = now + 1;
    if (sat_window_end > now)
    {
        from = std::max(now, sat_window_start);
        to = std::max(sat_window_end, from);
    }
    else if (sat_window_end > 0)
    {
        LOG_INFO("Satellite tracking: the pass window is over, looking for the next pass in the next 24 h");
    }
    sat::Pass pass;
    if (!sat_orbit.findPass(from, to, satSite(), pass, sat_off_clock, sat_off_plane))
    {
        LOGF_ERROR("Satellite tracking: no pass of %s between %s and %s UTC", sat_orbit.name().c_str(),
                   sat::formatIsoUtc(from).c_str(), sat::formatIsoUtc(to).c_str());
        return false;
    }

    // Le passage est découpé par ses passages au méridien : [lever, m1], [m1, m2]..., [mk, coucher].
    // Chaque morceau est d'un seul côté du méridien. « Avant le méridien » : premier morceau non
    // terminé qui finit au méridien ; « après » : premier morceau non terminé qui en part.
    bool before = SatSegmentSP.findOnSwitchIndex() == SAT_BEFORE_MERIDIAN;
    std::vector<double> bounds {pass.rise_jd};
    bounds.insert(bounds.end(), pass.meridian_jd.begin(), pass.meridian_jd.end());
    bounds.push_back(pass.set_jd);
    int k = pass.meridian_jd.size(), seg = -1;
    if (k == 0)
    {
        LOG_INFO("Satellite tracking: no meridian crossing during this pass, tracking the whole pass");
        seg = 0;
    }
    else
    {
        for (int i = before ? 0 : 1; i < (before ? k : k + 1); i++)
        {
            if (bounds[i + 1] > now)
            {
                seg = i;
                break;
            }
        }
    }
    double seg_start = seg < 0 ? 0 : bounds[seg] + (seg > 0 ? 2. / 86400. : 0); // juste après le méridien
    double seg_end = seg < 0 ? now : bounds[seg + 1];
    sat_end_is_meridian = seg >= 0 && seg < k;

    char rise[48], meridian[32] = "-", set[48];
    snprintf(rise, sizeof(rise), "%s%s", sat::formatIsoUtc(pass.rise_jd).c_str(), pass.rise_found ? "" : " (already up)");
    snprintf(set, sizeof(set), "%s%s", sat::formatIsoUtc(pass.set_jd).c_str(), pass.set_found ? "" : " (still up)");
    if (!pass.meridian_jd.empty())
        snprintf(meridian, sizeof(meridian), "%s", sat::formatIsoUtc(pass.meridian_jd.front()).c_str());
    LOGF_INFO("Pass of %s: rise %s, meridian %s, set %s UTC, max altitude %.0f°", sat_orbit.name().c_str(), rise, meridian,
              set, pass.max_alt_deg);

    if (seg_end <= now)
    {
        LOG_ERROR("Satellite tracking: this segment of the pass is already over");
        return false;
    }

    // Côté du pilier : satellite à l'est (HA < 0) -> pilier ouest, comme Goto()
    sat::Look look;
    if (!satLook((std::max(seg_start, now) + seg_end) / 2, look))
    {
        LOG_ERROR("Satellite tracking: orbit propagation failed");
        return false;
    }
    sat_pier = look.ha_deg < 0 ? PIER_WEST : PIER_EAST;

    // Départ : le début du segment, ou plus tard si la monture n'a pas le temps de s'y placer
    double t0 = std::max(seg_start, now);
    for (int i = 0; i < 2; i++)
    {
        double ha_m, de_m;
        if (!satLook(t0, look))
        {
            LOG_ERROR("Satellite tracking: orbit propagation failed");
            return false;
        }
        satMechanical(look, ha_m, de_m);
        double dist = std::max(std::fabs(sat::wrap180(ha_m - _ha * 15.)), std::fabs(sat::wrap180(de_m - _de)));
        t0 = std::max(seg_start, now + (dist / (GOTO_SPEED * SIDEREAL_DEG_S) + SAT_SLEW_MARGIN) / 86400.);
    }
    if (t0 >= seg_end)
    {
        LOG_ERROR("Satellite tracking: not enough time to reach the satellite before the end of the segment");
        return false;
    }

    // Arrêt des autres mouvements
    goto_active = false;
    last_goto_time = 0;
    slew_RA_speed = 0;
    slew_DE_speed = 0;
    resetMotionProperties();
    sat_saved_track_state = TrackState == SCOPE_SLEWING ? SCOPE_TRACKING : TrackState;

    sat_active = true;
    sat_positioned = false;
    sat_started = false;
    sat_speed_warned = false;
    sat_t0 = t0;
    sat_end = seg_end;
    sat_rate_n_move = sat_rate_w_move = sat_rate_n_guide = sat_rate_w_guide = 0;
    sat_guide_ns = sat_guide_we = false;
    sat_last_integration = now;
    sat_last_process = 0;
    sat_read_failures = 0;
    sat_saved_poll_ms = getCurrentPollingPeriod();
    sat_forced_poll_ms = std::min<uint32_t>(sat_saved_poll_ms, SAT_POLL_MS);
    setCurrentPollingPeriod(sat_forced_poll_ms);
    TrackState = SCOPE_SLEWING;

    LOGF_INFO("Tracking %s from %s to %s UTC (%s), pier %s: moving to the start point, start in %.0f s",
              sat_orbit.name().c_str(), sat::formatIsoUtc(t0).c_str(), sat::formatIsoUtc(seg_end).c_str(),
              sat_end_is_meridian ? "meridian" : "set", sat_pier == PIER_WEST ? "west" : "east", (t0 - now) * 86400.);

    processSatellite();
    return sat_active; // processSatellite peut déjà l'avoir arrêté
}

void Astroid::stopSatellite(const char *reason, IPState state, bool send)
{
    if (!sat_active)
        return;

    integrateSatOffsets();
    sat_active = false;
    sat_speed_HA = sat_speed_DE = 0;
    sat_rate_n_move = sat_rate_w_move = sat_rate_n_guide = sat_rate_w_guide = 0;
    resetMotionProperties();
    // sauf si l'utilisateur a changé POLLING_PERIOD entre-temps
    if (getCurrentPollingPeriod() == sat_forced_poll_ms)
        setCurrentPollingPeriod(sat_saved_poll_ms);
    TrackState = sat_saved_track_state; // le suivi normal reprend s'il était actif avant

    TrackSatSP.reset();
    TrackSatSP[SAT_HALT].setState(ISS_ON);
    TrackSatSP.setState(state);
    TrackSatSP.apply();
    SatInfoNP.setState(IPS_IDLE);
    SatInfoNP.apply();
    publishSatOffsets();

    if (state == IPS_ALERT)
        LOGF_ERROR("Satellite tracking stopped: %s", reason);
    else
        LOGF_INFO("Satellite tracking stopped: %s", reason);

    // Reprend le suivi normal
    if (send && !updateSpeed())
        LOG_WARN("Satellite tracking: speed update failed, retrying at next poll");
}

void Astroid::processSatellite()
{
    double jd = sat::jdNow();
    integrateSatOffsets();
    SatOffsetRates rates;
    satOffsetRates(jd, rates);

    // Cible maintenant et à la prochaine lecture ; avant sat_t0, la cible est figée sur le point de départ
    double P = getCurrentPollingPeriod() / 1000.;
    // Temps réellement écoulé depuis le dernier passage (lectures ratées) : borne le gain de la correction
    double dt = (jd - sat_last_process) * 86400.;
    if (sat_last_process == 0 || dt <= 0 || dt > 10)
        dt = P;
    sat_last_process = jd;
    sat::Look l1, l2, lsat;
    if (!satLook(std::max(jd, sat_t0), l1) || !satLook(std::max(jd + P / 86400., sat_t0), l2, &rates, P)
            || !sat_orbit.look(jd, satSite(), lsat, sat_off_clock, sat_off_plane))
    {
        stopSatellite("orbit propagation failed", IPS_ALERT);
        return;
    }

    if (!sat_started && jd >= sat_t0)
    {
        sat_started = true;
        TrackState = SCOPE_TRACKING;
        LOGF_INFO("Satellite tracking: %s is at the start point, tracking", sat_orbit.name().c_str());
    }

    // La cible (décalages compris) doit rester du côté du méridien choisi pour le pilier : sinon
    // la monture la suivrait contrepoids en haut
    if ((sat_pier == PIER_WEST) != (l1.ha_deg < 0))
    {
        stopSatellite(sat_started && sat_end_is_meridian ? "meridian reached" : "the target is past the meridian");
        return;
    }
    // Fin du segment : coucher
    if (sat_started)
    {
        if (lsat.alt_deg < 0)
        {
            stopSatellite("the satellite has set");
            return;
        }
        if (jd > sat_end + 120. / 86400.)
        {
            stopSatellite("end of the pass segment");
            return;
        }
    }

    double ha1, de1, ha2, de2;
    satMechanical(l1, ha1, de1);
    satMechanical(l2, ha2, de2);
    double err_ha = sat::wrap180(ha1 - _ha * 15.);
    double err_de = sat::wrap180(de1 - _de);

    // Vitesse de la cible + correction de l'écart (même gain borné que les GOTO)
    double ff_ha = sat::wrap180(ha2 - ha1) / P / SIDEREAL_DEG_S;
    double ff_de = sat::wrap180(de2 - de1) / P / SIDEREAL_DEG_S;
    double speed_ha = ff_ha + gotoSpeed(err_ha, std::max(P, dt));
    double speed_de = ff_de + gotoSpeed(err_de, std::max(P, dt));
    if (std::fabs(speed_ha) > MAX_SPEED || std::fabs(speed_de) > MAX_SPEED)
    {
        if (!sat_speed_warned && sat_started)
        {
            LOGF_WARN("Satellite tracking: required speed (%.0fx, %.0fx sidereal) above the mount limit (%dx)",
                      speed_ha, speed_de, MAX_SPEED);
            sat_speed_warned = true;
        }
        speed_ha = std::max(-1. * MAX_SPEED, std::min(1. * MAX_SPEED, speed_ha));
        speed_de = std::max(-1. * MAX_SPEED, std::min(1. * MAX_SPEED, speed_de));
    }
    sat_speed_HA = speed_ha;
    sat_speed_DE = speed_de;

    double cos_de = std::fabs(std::cos(de1 * M_PI / 180.));
    double error = std::hypot(err_ha * cos_de, err_de) * 60.;
    if (!sat_positioned && !sat_started && error < SAT_POSITIONED_DISTANCE * 60.)
    {
        sat_positioned = true;
        TrackState = SCOPE_TRACKING;
        LOGF_INFO("Satellite tracking: in position, waiting %.0f s for %s", (sat_t0 - jd) * 86400., sat_orbit.name().c_str());
    }
    LOGF_DEBUG("SAT: t0%+.1fs ha=%.4f de=%.4f err_ha=%.4f err_de=%.4f ff=%.2f/%.2f speed=%.2f/%.2f", (jd - sat_t0) * 86400.,
               ha1, de1, err_ha, err_de, ff_ha, ff_de, speed_ha, speed_de);

    if (!updateSpeed())
        LOG_WARN("Satellite tracking: speed update failed, retrying at next poll");

    SatInfoNP[SAT_INFO_ALT].setValue(lsat.alt_deg);
    SatInfoNP[SAT_INFO_AZ].setValue(lsat.az_deg);
    SatInfoNP[SAT_INFO_ERROR].setValue(error);
    SatInfoNP[SAT_INFO_SPEED].setValue(std::hypot(ff_ha * cos_de, ff_de) * SIDEREAL_DEG_S);
    SatInfoNP[SAT_INFO_START].setValue((sat_t0 - jd) * 86400.);
    SatInfoNP[SAT_INFO_END].setValue((sat_end - jd) * 86400.);
    SatInfoNP.setState(sat_started ? IPS_OK : IPS_BUSY);
    SatInfoNP.apply();
    publishSatOffsets();
}

// Conversion des corrections en cours (joystick, impulsions) en dérivées des décalages, selon
// SAT_CORRECTION_MODE. Les directions apparentes sont prises dans le plan tangent (ouest, nord).
bool Astroid::satOffsetRates(double jd, SatOffsetRates &rates)
{
    rates = SatOffsetRates();
    double an = (sat_rate_n_move + sat_rate_n_guide) * SIDEREAL_DEG_S; // deg/s vers le nord
    double aw = (sat_rate_w_move + sat_rate_w_guide) * SIDEREAL_DEG_S; // deg/s d'angle horaire vers l'ouest
    if (an == 0 && aw == 0)
        return true;

    int mode = SatCorrectionSP.findOnSwitchIndex();
    sat::Look l0, lc, lp;
    sat::Site site = satSite();
    if (mode == SAT_CORR_AXES || !sat_orbit.look(jd, site, l0, sat_off_clock, sat_off_plane)
            || !sat_orbit.look(jd, site, lc, sat_off_clock + 1., sat_off_plane)
            || !sat_orbit.look(jd, site, lp, sat_off_clock, sat_off_plane + 1.))
    {
        rates.ha = aw;
        rates.de = an;
        return true;
    }

    // Déplacement apparent pour +1 s d'horloge (v) et +1 km de plan (p), en deg
    double cos_de = std::cos(l0.de_deg * M_PI / 180.);
    double vw = sat::wrap180(lc.ha_deg - l0.ha_deg) * cos_de, vn = lc.de_deg - l0.de_deg;
    double pw = sat::wrap180(lp.ha_deg - l0.ha_deg) * cos_de, pn = lp.de_deg - l0.de_deg;
    double vnorm = std::hypot(vw, vn), pnorm = std::hypot(pw, pn);
    // Satellite quasi immobile (géostationnaire) ou directions dégénérées : corrections en AH/DE
    if (vnorm < SAT_MIN_APPARENT_SPEED || pnorm == 0 || std::fabs(vw * pn - vn * pw) < 0.1 * vnorm * pnorm)
    {
        rates.ha = aw;
        rates.de = an;
        return true;
    }

    if (mode == SAT_CORR_ORBIT)
    {
        // Mode prévu pour le joystick (avec un autoguideur : AH/DE ou hybride).
        // O/E : horloge en avance / en retard, quel que soit le sens du satellite ;
        // N/S : plan, dans le sens qui déplace vers le nord / le sud.
        rates.clock = aw * cos_de / vnorm;
        double cw = -vn / vnorm, cn = vw / vnorm;  // perpendiculaire à la trajectoire
        if (cn < 0)
        {
            cw = -cw;
            cn = -cn;
        }
        rates.plane = an / (pw * cw + pn * cn);
        return true;
    }

    // Hybride : la commande AH/DE (vue du ciel) est décomposée sur v et p
    double uw = aw * cos_de, un = an;
    double det = vw * pn - vn * pw;
    rates.clock = (uw * pn - un * pw) / det;
    rates.plane = (vw * un - vn * uw) / det;
    return true;
}

// Les impulsions sont intégrées jusqu'à leur fin prévue (sat_guide_end_*), et non jusqu'au passage
// de leur minuterie, retardée par les échanges série : la durée reste exacte.
void Astroid::integrateSatOffsets()
{
    double jd = sat::jdNow();
    if (sat_active && sat_last_integration > 0 && jd > sat_last_integration)
    {
        double t = sat_last_integration;
        while (t < jd)
        {
            double end = jd;
            bool ns_ends = sat_rate_n_guide != 0 && sat_guide_end_ns < end;
            if (ns_ends)
                end = std::max(t, sat_guide_end_ns);
            bool we_ends = sat_rate_w_guide != 0 && sat_guide_end_we < end;
            if (we_ends)
            {
                end = std::max(t, sat_guide_end_we);
                ns_ends = sat_rate_n_guide != 0 && sat_guide_end_ns <= end;
            }

            SatOffsetRates rates;
            satOffsetRates(end, rates);
            double dt = (end - t) * 86400.;
            sat_off_ha += rates.ha * dt;
            sat_off_de += rates.de * dt;
            sat_off_clock += rates.clock * dt;
            sat_off_plane += rates.plane * dt;

            if (ns_ends)
                sat_rate_n_guide = 0;
            if (we_ends)
                sat_rate_w_guide = 0;
            t = end;
        }
    }
    sat_last_integration = jd;
}

void Astroid::publishSatOffsets()
{
    SatOffsetsNP[SAT_OFF_HA].setValue(sat_off_ha * 60.);
    SatOffsetsNP[SAT_OFF_DE].setValue(sat_off_de * 60.);
    SatOffsetsNP[SAT_OFF_CLOCK].setValue(sat_off_clock);
    SatOffsetsNP[SAT_OFF_PLANE].setValue(sat_off_plane);
    SatOffsetsNP.apply();
}

// Remet les propriétés de mouvement manuel au repos (au démarrage et à l'arrêt du suivi satellite)
void Astroid::resetMotionProperties()
{
    if (MovementNSSP.getState() == IPS_BUSY || MovementWESP.getState() == IPS_BUSY)
    {
        MovementNSSP.reset();
        MovementNSSP.setState(IPS_IDLE);
        MovementNSSP.apply();
        MovementWESP.reset();
        MovementWESP.setState(IPS_IDLE);
        MovementWESP.apply();
    }
    // sinon INDI::Telescope prendrait le prochain appui pour la fin du précédent
    last_ns_motion = last_we_motion = -1;
}

// Les satellites sont calculés avec l'horloge système : une erreur d'une seconde décale un satellite
// bas de 0,5 à 1°. On la compare à l'heure envoyée par le client (TIME_UTC), sauf si le noyau indique
// que l'horloge est synchronisée par NTP : l'écart vient alors du client (horloge de simulation de
// KStars en retard, TIME_UTC à la seconde près).
bool Astroid::updateTime(ln_date *utc, double utc_offset)
{
    INDI_UNUSED(utc_offset);
    double diff = (sat::jdNow() - ln_get_julian_day(utc)) * 86400.;
    if (std::fabs(diff) <= SAT_CLOCK_TOLERANCE)
        return true;

    struct timex tx;
    memset(&tx, 0, sizeof(tx));
    int state = adjtimex(&tx);
    if (state != -1 && state != TIME_ERROR && !(tx.status & STA_UNSYNC))
        LOGF_DEBUG("Client time differs from the NTP-synchronized system clock by %.1f s (estimated error %ld us), ignored",
                   diff, tx.esterror);
    else
        LOGF_WARN("The system clock is %.1f s %s the client time and is not NTP-synchronized: "
                  "satellite positions use the system clock, sync it",
                  std::fabs(diff), diff > 0 ? "ahead of" : "behind");
    return true;
}

// Impulsion de guidage pendant le suivi d'un satellite : déplace la position suivie pendant ms.
// rate : multiple de la vitesse sidérale, vers le nord (ns) ou vers l'ouest.
IPState Astroid::satGuidePulse(bool ns, double rate, uint32_t ms)
{
    int &tid = ns ? GuideNSTID : GuideWETID;
    if (tid >= 0)
    {
        IERmTimer(tid);
        tid = -1;
    }
    integrateSatOffsets();
    (ns ? sat_rate_n_guide : sat_rate_w_guide) = rate;
    (ns ? sat_guide_ns : sat_guide_we) = true;
    (ns ? sat_guide_end_ns : sat_guide_end_we) = sat::jdNow() + ms / 86400000.;
    (ns ? slew_DE_speed : slew_RA_speed) = 0; // l'impulsion remplacée était peut-être une impulsion normale
    tid = IEAddTimer(static_cast<int>(ms), ns ? stopNSPulseHelper : stopWEPulseHelper, this);
    return IPS_BUSY;
}
