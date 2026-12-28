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

#pragma once

#include "indiguiderinterface.h"
#include "indifocuserinterface.h"
#include "inditelescope.h"
#include "messages.h"
#include "libastro.h"
#include "satellite.h"
#include "mount_limits.h"

#define STEP_BY_TURN (50. * 3. * 144.)

#define HANDSHAKE_TIMEOUT 30 // s : la carte met 5 à 10 s à démarrer après le relâchement de DTR
#define GOTO_STOP_DISTANCE 10./3600. // 10 arcsec
#define GOTO_SLOW_DISTANCE 1.5 // 1,5 deg : en dessous, la vitesse diminue proportionnellement à la distance
#define GOTO_MAX_STEP_RATIO 0.8 // part maximale de la distance restante parcourue entre deux lectures du statut
#define GOTO_MIN_SPEED 10. // vitesse minimale d'approche (x sidérale), sauf si le plafond GOTO_MAX_STEP_RATIO impose moins
#define MAX_SPEED (623*2)
#define GOTO_SPEED 400.

#define SAT_POLL_MS 500 // période de lecture du statut pendant le suivi d'un satellite
#define SAT_POSITIONED_DISTANCE 0.05 // deg : en dessous, le pré-positionnement est considéré comme terminé
#define SAT_SLEW_MARGIN 15. // s ajoutées à l'estimation de la durée du pré-positionnement
#define SAT_MIN_APPARENT_SPEED 0.01 // deg/s : en dessous, les corrections « orbite » se font en AH/DE
#define SAT_MAX_READ_FAILURES 2 // lectures du statut ratées d'affilée avant l'arrêt du suivi satellite
#define SAT_CLOCK_TOLERANCE 2. // s : écart toléré entre l'heure du client (TIME_UTC) et l'horloge système

#define PARK_DEFAULT_HA 0.   // h, angle horaire mécanique
#define PARK_DEFAULT_DE 90.  // deg, déclinaison mécanique : tube vers le pôle
#define PARK_SAME_BOOT_TOLERANCE 5. // s : écart toléré sur l'horloge du firmware pour conclure que la carte n'a pas redémarré,
#define PARK_CLOCK_DRIFT 2e-4      //     plus cette dérive relative (horloge de la carte)

#define LIMITS_TAB "Limits"
#define LIMITS_DEFAULT_MARGIN 1.   // deg : à 400x, la monture glisse de 0,5 à 0,8° après l'arrêt
#define LIMITS_DEFAULT_MIN_ALT -15. // deg
#define LIMITS_REACTION 0.5        // s ajoutées à la période de lecture pour prévoir où la monture s'arrêtera
#define LIMITS_PATH_STEP 0.5       // deg : pas de vérification du trajet d'un GOTO
#define LIMITS_SAT_STEP 1.         // s : pas de recherche de l'entrée d'un satellite dans la zone autorisée
#define LIMITS_SAT_START_EXTRA 0.2 // deg : le départ d'un satellite se fait à au moins marge + cette distance
#define LIMITS_GOTO_APPROACH 15.      // s : durée ajoutée à un GOTO pour l'approche lente (dérive de la cible)
#define LIMITS_STOP_CLEAR 0.5      // deg : après un arrêt sur la limite, état Alert jusqu'à marge + cette distance
#define LIMITS_JOYSTICK_BUTTON "BUTTON_4" // Y sur une manette Xbox 360
#define LIMITS_BUTTON_HOLD 1.      // s : appui long sur ce bouton pour ajouter la position au contour


/**
 * @brief The MountDriver class provides a simple example for development of a new
 * mount driver. Modify the driver to fit your needs.
 *
 * It supports the following features:
 * + Sideral and Custom Tracking rates.
 * + Goto & Sync
 * + NWSE Hand controller direciton key slew.
 * + Tracking On/Off.

 *
 * On startup and by default the mount shall point to the celestial pole.
 *
 * @author Jasem Mutlaq
 */
class Astroid : public INDI::Telescope, public INDI::GuiderInterface, public INDI::FocuserInterface
{
    public:
        Astroid();

        virtual const char *getDefaultName() override;
        virtual bool initProperties() override;
        virtual bool updateProperties() override;

        virtual bool ISNewNumber(const char *dev, const char *name, double values[], char *names[], int n) override;
        virtual bool ISNewSwitch(const char *dev, const char *name, ISState *states, char *names[], int n) override;
        virtual bool ISNewText(const char *dev, const char *name, char *texts[], char *names[], int n) override;
        virtual bool ISSnoopDevice(XMLEle *root) override;



    protected:
        ///////////////////////////////////////////////////////////////////////////////
        /// Communication
        ///////////////////////////////////////////////////////////////////////////////
        /**
         * @brief Handshake Attempt communication with the mount.
         * @return true if successful, false otherwise.
         */
        virtual bool Handshake() override;
        virtual bool Disconnect() override;

        /**
         * @brief ReadScopeStatus Query the mount status, coordinate, any status indicators, pier side..etc.
         * @return True if query is successful, false otherwise.
         */
        virtual bool ReadScopeStatus() override;

        /**
         * @brief readStatus Read the most recent status frame and update the coordinates, without
         * acting on it (no GOTO processing): used by sendCommand to check a command.
         * @return True if a valid status was read.
         */
        bool readStatus();
        bool findPreamble();
        static bool isPlausible(const Status_message &status);

        /**
         * @brief sendCommand Send the commanded state
         * @param ack true if acknowledment is required
         * @return true if successful, false otherwise.
         */
        bool sendCommand(bool ack = true);
        bool updateSpeed(bool ack = true);
        void computeTrackSpeed();
        bool commandApplied() const; // last_status reflète command
        bool pulseActive() const;    // impulsion de guidage hors suivi satellite en cours
        Status_message last_status;
        Cmd_message command;


        ///////////////////////////////////////////////////////////////////////////////
        /// Motions commands.
        ///////////////////////////////////////////////////////////////////////////////

        /**
         * @brief MoveNS Start or Stop motion in the North/South DEC Axis.
         * @param dir Direction
         * @param command Start or Stop
         * @return true if successful, false otherwise.
         */
        virtual bool MoveNS(INDI_DIR_NS dir, TelescopeMotionCommand command) override;

        /**
         * @brief MoveWE Start or Stop motion in the East/West RA Axis.
         * @param dir Direction
         * @param command Start or Stop
         * @return true if successful, false otherwise.
         */
        virtual bool MoveWE(INDI_DIR_WE dir, TelescopeMotionCommand command) override;

        /**
         * @brief Abort Abort all motion. If tracking, stop it.
         * @return True if successful, false otherwise.
         */
        virtual bool Abort() override;

        ///////////////////////////////////////////////////////////////////////////////
        /// Pulse Guiding Commands
        ///////////////////////////////////////////////////////////////////////////////
        virtual IPState GuideNorth(uint32_t ms) override;
        virtual IPState GuideSouth(uint32_t ms) override;
        virtual IPState GuideEast(uint32_t ms) override;
        virtual IPState GuideWest(uint32_t ms) override;

        ///////////////////////////////////////////////////////////////////////////////
        /// Tracking Commands
        ///////////////////////////////////////////////////////////////////////////////
        virtual bool SetTrackMode(uint8_t mode) override;
        virtual bool SetTrackEnabled(bool enabled) override;
        virtual bool SetTrackRate(double raRate, double deRate) override;

        ///////////////////////////////////////////////////////////////////////////////
        /// GOTO & Sync commands
        ///////////////////////////////////////////////////////////////////////////////
        virtual bool Goto(double RA, double DE) override;
        virtual bool Sync(double RA, double DE) override;

        ///////////////////////////////////////////////////////////////////////////////
        /// Park (position en HA/DE mécaniques : DE > 90 = pilier Est)
        ///////////////////////////////////////////////////////////////////////////////
        virtual bool Park() override;
        virtual bool UnPark() override;
        virtual bool SetCurrentPark() override;
        virtual bool SetDefaultPark() override;

        ///////////////////////////////////////////////////////////////////////////////
        /// Focus Commands
        ///////////////////////////////////////////////////////////////////////////////
        virtual bool SetFocuserSpeed(int speed) override;
        virtual IPState MoveFocuser(FocusDirection dir, int speed, uint16_t duration) override;
        virtual IPState MoveRelFocuser(FocusDirection dir, uint32_t ticks) override;
        virtual bool ReverseFocuser(bool enabled) override;
        virtual bool AbortFocuser() override;

        virtual bool saveConfigItems(FILE *fp) override;
        virtual bool updateTime(ln_date *utc, double utc_offset) override;


        /**
         * @brief hexDump Helper function to print non-string commands to the logger so it is easier to debug
         * @param buf buffer to format the command into hex strings.
         * @param data the command
         * @param size length of the command in bytes.
         * @note This is called internally by sendCommand, no need to call it directly.
         */
        void hexDump(char * buf, const uint8_t * data, int size);




    private:
        ///////////////////////////////////////////////////////////////////////////////
        /// Additional Properties
        ///////////////////////////////////////////////////////////////////////////////
        INDI::PropertyNumber GuideRateNP {2};
        INDI::PropertyNumber AuxNP {3};

        INDI::PropertySwitch TargetPierSideSP {4};

        // Compteurs de pas et horloge du firmware à la fin du dernier park : au démarrage, permettent
        // de retrouver la position de park dans les compteurs, que la carte ait redémarré ou non
        INDI::PropertyNumber ParkStateNP {4};
        enum { PARK_STATE_STEP_HA, PARK_STATE_STEP_DE, PARK_STATE_FW_MS, PARK_STATE_TIME };
        void recordParkState();
        void restoreParkSync();
        static const int PIER_AUTO = 2;
        static const int PIER_CURRENT = 3;

        // Suivi de satellites (en plus des propriétés standard SAT_* d'INDI::Telescope)
        INDI::PropertySwitch SatSegmentSP {2};
        enum { SAT_BEFORE_MERIDIAN, SAT_AFTER_MERIDIAN };
        INDI::PropertySwitch SatCorrectionSP {3};
        enum { SAT_CORR_AXES, SAT_CORR_ORBIT, SAT_CORR_HYBRID };
        INDI::PropertyNumber SatOffsetsNP {4};
        enum { SAT_OFF_HA, SAT_OFF_DE, SAT_OFF_CLOCK, SAT_OFF_PLANE };
        INDI::PropertySwitch SatOffsetsResetSP {1};
        INDI::PropertyNumber SatInfoNP {6};
        enum { SAT_INFO_ALT, SAT_INFO_AZ, SAT_INFO_ERROR, SAT_INFO_SPEED, SAT_INFO_START, SAT_INFO_END };

        // Zone autorisée (protection contre les collisions) : contour en HA/DE mécaniques + altitude minimale
        INDI::PropertySwitch LimitsEnableSP {2};
        enum { LIMITS_ON, LIMITS_OFF };
        INDI::PropertyNumber LimitsSettingsNP {2};
        enum { LIMITS_MARGIN, LIMITS_MIN_ALT };
        INDI::PropertyText LimitsPointsTP {1};
        INDI::PropertySwitch LimitsActionSP {3};
        enum { LIMITS_ADD, LIMITS_REMOVE_LAST, LIMITS_CLEAR };
        INDI::PropertyNumber LimitsStatusNP {3};
        enum { LIMITS_STATUS_POINTS, LIMITS_STATUS_CLEARANCE, LIMITS_STATUS_ALT };

        ///////////////////////////////////////////////////////////////////////////////
        /// Class Variables
        ///////////////////////////////////////////////////////////////////////////////
        double sync_coord_HA = 0;
        double sync_step_HA = 0;
        double sync_coord_DE = 0;
        double sync_step_DE = 0;
        double goto_target_RA = 0;
        double goto_target_DE = 0;
        bool goto_active = false;
        double _ra = 0, _de = 0; // it differs from indi angle in that if _de is outside of -90 -> 90 it indicates a different pier side
        double _ha = 0; // angle horaire mécanique (h, 0..24) de la dernière lecture du statut
        bool synced = false; // au moins une synchronisation depuis la connexion : HA/DE mécaniques fiables

        double motion_speeds[4] = {1., 10., 50., 400};
        double focus_speed = 50.; // pas par seconde
        bool focus_reversed = false;
        bool status_warnings = true; // false pendant le Handshake (démarrage de la carte)
        INDI::Logger::VerbosityLevel statusLogLevel() const
        {
            return status_warnings ? INDI::Logger::DBG_WARNING : INDI::Logger::DBG_DEBUG;
        }
        bool resend_needed = false; // la dernière commande n'a pas pu être envoyée/vérifiée
        bool command_unchecked = false; // dernière commande envoyée sans relecture (guidage)
        double command_time = 0;        // instant (s, horloge monotone) de la fin de son envoi
        double pulse_start_ns = 0, pulse_start_we = 0; // fin d'envoi du début de l'impulsion
        double last_goto_time = 0; // instant (s) du dernier passage dans processGoto

        double track_speed_HA = 1.;
        double track_speed_DE = 0.;

        uint8_t track_mode=TRACK_SIDEREAL; // TRACK_SIDEREAL, TRACK_SOLAR, TRACK_LUNAR, TRACK_CUSTOM

        double track_custom_speed_HA = 1;
        double track_custom_speed_DE = 0;

        double slew_DE_speed = 0;
        double slew_RA_speed = 0;
        double slew_focus_speed = 0;

        double power_HA = 1;
        double power_DE = 1;
        double power_FOCUS = 1;




        int GuideNSTID { -1 };
        int GuideWETID { -1 };
        int FocusTID { -1 };

        ///////////////////////////////////////////////////////////////////////////////
        /// Suivi de satellites
        ///////////////////////////////////////////////////////////////////////////////
        sat::Orbit sat_orbit;
        double sat_window_start = 0, sat_window_end = 0; // jours juliens, 0 : pas de fenêtre
        bool sat_active = false;
        bool sat_positioned = false;   // pré-positionnement terminé (log une seule fois)
        bool sat_started = false;      // instant de départ atteint, le satellite est suivi
        bool sat_speed_warned = false;
        int sat_read_failures = 0;
        double sat_last_process = 0;   // jour julien du dernier passage dans processSatellite
        TelescopeStatus sat_saved_track_state = SCOPE_TRACKING;
        double sat_t0 = 0;             // départ du suivi : la monture attend le satellite à look(t0)
        double sat_end = 0;            // fin du segment (méridien ou coucher)
        bool sat_end_is_meridian = false;
        bool sat_end_is_zone = false;   // fin du suivi : sortie de la zone autorisée (contour)
        bool sat_zone_bounded = false;  // segment borné par le contour au lieu du méridien
        int sat_pier = PIER_WEST;      // côté du pilier gardé pendant tout le segment
        uint32_t sat_saved_poll_ms = 1000, sat_forced_poll_ms = SAT_POLL_MS;
        double sat_speed_HA = 0, sat_speed_DE = 0; // vitesses envoyées (multiples de la vitesse sidérale)

        // Décalages appliqués à la position calculée
        double sat_off_ha = 0, sat_off_de = 0;   // deg
        double sat_off_clock = 0;                // s, > 0 : en avance sur l'orbite
        double sat_off_plane = 0;                // km, vers r × v
        // Corrections en cours (joystick, impulsions), en multiples de la vitesse sidérale :
        // vers le nord et vers l'ouest. Intégrées dans les décalages par integrateSatOffsets.
        double sat_rate_n_move = 0, sat_rate_w_move = 0;
        double sat_rate_n_guide = 0, sat_rate_w_guide = 0;
        double sat_last_integration = 0;         // jour julien
        bool sat_guide_ns = false, sat_guide_we = false; // impulsion en cours traitée comme correction
        double sat_guide_end_ns = 0, sat_guide_end_we = 0; // fin prévue de ces impulsions (jour julien)

        // Dérivées des décalages (deg/s, s/s, km/s) correspondant aux corrections en cours
        struct SatOffsetRates
        {
            double ha = 0, de = 0, clock = 0, plane = 0;
        };

        sat::Site satSite() const;
        bool satLook(double jd, sat::Look &look, const SatOffsetRates *rates = nullptr, double dt = 0);
        void satMechanical(const sat::Look &look, double &ha_mech, double &de_mech) const;
        bool startSatellite();
        void stopSatellite(const char *reason, IPState state = IPS_IDLE, bool send = true);
        void processSatellite();
        bool satOffsetRates(double jd, SatOffsetRates &rates);
        void integrateSatOffsets();
        void publishSatOffsets();
        IPState satGuidePulse(bool ns, double rate, uint32_t ms);
        void resetMotionProperties();
        bool satFirstAllowed(double from, double to, double &t);
        double satZoneStart(double t_in, double t_first);
        double satZoneEnd(double t_in, double t_last);

        ///////////////////////////////////////////////////////////////////////////////
        /// Zone autorisée
        ///////////////////////////////////////////////////////////////////////////////
        lim::Contour limits_contour;
        bool limits_stopped = false;       // arrêt sur la limite signalé (une seule fois)
        bool limits_button_down = false;   // bouton du joystick enfoncé
        double limits_button_time = 0;     // instant (s, horloge monotone) de l'appui
        double limits_published_clearance = 1e9;
        bool limitsActive() const;
        lim::Limits currentLimits() const;
        lim::Point mechPosition() const;
        double limitsMargin() const
        {
            return LimitsSettingsNP[LIMITS_MARGIN].getValue();
        }
        bool limitsFilter(double &speed_HA, double &speed_DE, bool slowdown);
        void limitsBlock();
        bool limitsPathAllowed(lim::Point target, const char *what, bool tracking = false);
        void limitsMonitor();
        void addLimitPoint();
        void setLimitsContour(const lim::Contour &contour, const char *what);
        void publishLimits(bool force = false);

        ///////////////////////////////////////////////////////////////////////////////
        /// Class Functions
        ///////////////////////////////////////////////////////////////////////////////

        void stopNSPulse();
        void stopWEPulse();
        void stopFocusPulse();
        void stopTimers();
        IPState guidePulse(bool ns, double speed, uint32_t ms);
        IPState startFocus(FocusDirection dir, double speed, uint32_t ms);
        void processGoto();
        double gotoSpeed(double distance, double dt);


        /////////////////////////////////////////////////////////////////////////////
        /// Static Helper Values
        /////////////////////////////////////////////////////////////////////////////
        static double mod360(double x);
        static double mod24(double x);
        static bool normalize_ra_de(double *ra, double *de);
        static void stopNSPulseHelper(void *p);
        static void stopWEPulseHelper(void *p);
        static void stopFocusPulseHelper(void *p);
};
