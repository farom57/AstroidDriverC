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

#include <termios.h>
#include <cmath>
#include <cstring>
#include <memory>
#include <unistd.h>
#include <sys/time.h>
#include <sys/ioctl.h>

// Single unique pointer to the driver.
static std::unique_ptr<Astroid> telescope_sim(new Astroid());

Astroid::Astroid() : GI(this), FI(this)
{


    // Let's specify the driver version
    setVersion(1, 0);

    // Set capabilities supported by the mount.
    // The last parameters is the number of slew rates available.
    SetTelescopeCapability(TELESCOPE_CAN_SYNC | TELESCOPE_CAN_GOTO | TELESCOPE_CAN_ABORT | TELESCOPE_HAS_PIER_SIDE |
                           TELESCOPE_HAS_TIME | TELESCOPE_HAS_TRACK_MODE | TELESCOPE_CAN_CONTROL_TRACK | TELESCOPE_HAS_TRACK_RATE | TELESCOPE_HAS_LOCATION,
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
    setDefaultPollingPeriod(1000);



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
    }
    else
    {
        deleteProperty(GuideRateNP);
        deleteProperty(TargetPierSideSP);
        deleteProperty(AuxNP);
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

    // Arrête GOTO, déplacements et impulsions ; le suivi continue (comme l'état affiché)
    goto_active = false;
    if(TrackState == SCOPE_SLEWING){
        TrackState = SCOPE_TRACKING;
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
    if (FocusTID >= 0)
    {
        IERmTimer(FocusTID);
        FocusTID = -1;
    }
}

bool Astroid::ReadScopeStatus()
{
    if(!readStatus()){
        return false;
    }

    if(goto_active){
        processGoto();
    }else if(resend_needed){
        // Typiquement un arrêt (fin de GOTO, Abort, fin d'impulsion) dont l'envoi a échoué
        LOG_INFO("Resending the last command");
        updateSpeed();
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
        EqNP.setState(IPS_OK);
        EqNP.apply();
        LOG_INFO("GOTO successful");
        goto_active = false;
        last_goto_time = 0;
        TrackState = SCOPE_TRACKING;
    }

    if(!updateSpeed()){
        LOG_WARN("GOTO: speed update failed, retrying at next poll");
    }

}

// Vitesse (multiple de la vitesse sidérale) pour une distance en degrés.
// Loin de la cible : GOTO_SPEED. Dans les GOTO_SLOW_DISTANCE derniers degrés, proportionnelle à la
// distance. Le gain est limité pour ne pas parcourir plus de GOTO_MAX_STEP_RATIO de la distance
// restante en dt secondes : sinon la monture dépasse la cible à chaque lecture et oscille autour.
double Astroid::gotoSpeed(double distance, double dt)
{
    const double sidereal_deg_s = TRACKRATE_SIDEREAL / 3600.;
    double gain = fmin(GOTO_SPEED / GOTO_SLOW_DISTANCE, GOTO_MAX_STEP_RATIO / (sidereal_deg_s * dt));
    return fmax(-GOTO_SPEED, fmin(GOTO_SPEED, gain * distance));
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
    usleep(10000);
    tcflush(PortFD, TCIOFLUSH);
    usleep(10000);

    if(!ack){
        return true;
    }

    if(!readStatus()){
        LOGF_INFO("CMD check first try failed, errno=%d", errno);
        if(!readStatus()){
            LOG_ERROR("CMD check failed: cannot read status after 2 tries");
            return false;
        }
    }


    if( command.speed_ha==last_status.move_speed_ha &&
        command.speed_de==last_status.move_speed_de &&
        command.power_ha==last_status.power_ha &&
        command.power_de==last_status.power_de &&
        command.power_aux_1==last_status.power_aux_1 &&
        command.power_aux_2==last_status.power_aux_2 &&
        command.power_aux_3==last_status.power_aux_3 &&
        command.speed_focus==last_status.move_speed_focus){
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
    usleep(10000);

    if(!readStatus()){
        LOG_DEBUG("CMD check first try failed");
        if(!readStatus()){
            LOG_ERROR("CMD check failed: cannot read status after 2 tries");
            return false;
        }
    }

    if( command.speed_ha==last_status.move_speed_ha &&
        command.speed_de==last_status.move_speed_de &&
        command.power_ha==last_status.power_ha &&
        command.power_de==last_status.power_de &&
        command.power_aux_1==last_status.power_aux_1 &&
        command.power_aux_2==last_status.power_aux_2 &&
        command.power_aux_3==last_status.power_aux_3 &&
        command.speed_focus==last_status.move_speed_focus){
        LOG_DEBUG("CMD check OK");
        return true;
    }

    LOG_ERROR("CMD check failed: incorrect return x2");

    return false;
}

bool Astroid::Goto(double RA, double DE)
{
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
        if (strstr(name, "FOCUS_"))
             return INDI::FocuserInterface::processSwitch(dev, name, states, names, n);
    }

    return INDI::Telescope::ISNewSwitch(dev, name, states, names, n);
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

    double speed_DE = (track_speed_DE+slew_DE_speed);
    double speed_HA = track_speed_HA-slew_RA_speed;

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

    TrackRateNP[AXIS_RA].setValue(track_speed_HA*TRACKRATE_SIDEREAL);
    TrackRateNP[AXIS_DE].setValue(track_speed_DE*TRACKRATE_SIDEREAL);
    TrackRateNP.setState((track_speed_HA == 0 && track_speed_DE == 0) ? IPS_IDLE : IPS_OK);
    TrackRateNP.apply();

    return true;
}

bool Astroid::Abort()
{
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
    if(command==MOTION_START){
        slew_DE_speed = (dir == DIRECTION_NORTH ? -1.: 1.) * motion_speeds[SlewRateSP.findOnSwitchIndex()] * (getPierSide() == PIER_EAST ? 1 : -1);
    }else{ // MOTION_STOP
        slew_DE_speed = 0;
    }

    return updateSpeed();
}

bool Astroid::MoveWE(INDI_DIR_WE dir, TelescopeMotionCommand command)
{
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
    return guidePulse(true, GuideRateNP[AXIS_DE].getValue() * (getPierSide() == PIER_EAST ? -1 : 1), ms);
}

IPState Astroid::GuideSouth(uint32_t ms)
{
    LOGF_DEBUG("Guiding: S %u ms", ms);
    return guidePulse(true, GuideRateNP[AXIS_DE].getValue() * (getPierSide() == PIER_EAST ? 1 : -1), ms);
}

IPState Astroid::GuideEast(uint32_t ms)
{
    LOGF_DEBUG("Guiding: E %u ms", ms);
    return guidePulse(false, GuideRateNP[AXIS_RA].getValue(), ms);
}

IPState Astroid::GuideWest(uint32_t ms)
{
    LOGF_DEBUG("Guiding: W %u ms", ms);
    return guidePulse(false, -GuideRateNP[AXIS_RA].getValue(), ms);
}

// Impulsion sur l'axe DE (ns) ou RA. Le timer d'arrêt est posé avant l'envoi : la relecture du
// statut qui suit l'envoi (jusqu'à ~200 ms) allongerait sinon chaque impulsion d'autant.
IPState Astroid::guidePulse(bool ns, double speed, uint32_t ms)
{
    int &tid = ns ? GuideNSTID : GuideWETID;
    double &slew = ns ? slew_DE_speed : slew_RA_speed;

    if (tid >= 0)
    {
        IERmTimer(tid);
        tid = -1;
    }

    slew = speed;
    tid = IEAddTimer(static_cast<int>(ms), ns ? stopNSPulseHelper : stopWEPulseHelper, this);

    if (!updateSpeed())
    {
        IERmTimer(tid);
        tid = -1;
        slew = 0; // l'arrêt est renvoyé au prochain poll (resend_needed)
        return IPS_ALERT;
    }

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
    slew_DE_speed = 0;
    if(updateSpeed()){
        GuideNSNP.setState(IPS_IDLE);
        LOG_DEBUG("Guiding: DEC axis stopped.");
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
    slew_RA_speed = 0;
    if(updateSpeed()){
        GuideWENP.setState(IPS_IDLE);
        LOG_DEBUG("Guiding: RA axis stopped.");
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
