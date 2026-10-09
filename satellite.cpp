#include "satellite.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <sstream>
#include <sys/time.h>
#include <ctime>

namespace sat
{

static const double DEG = M_PI / 180.;
static const double JD_UNIX_EPOCH = 2440587.5;
static const double JD_1949 = 2433281.5;          // origine des dates de sgp4init
static const double SEARCH_STEP = 10. / 86400.;   // pas de recherche des passages (10 s)
static const double SEARCH_SPAN = 1.;             // recherche sur 1 jour au plus

enum { FMT_TLE, FMT_KVN, FMT_XML, FMT_JSON };

double jdFromUnix(double unix_s)
{
    return unix_s / 86400. + JD_UNIX_EPOCH;
}

double jdNow()
{
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    return jdFromUnix(tv.tv_sec + tv.tv_usec / 1e6);
}

bool parseIsoUtc(const std::string &s, double &jd)
{
    int year, mon, day, hr, min;
    double sec = 0;
    int n = sscanf(s.c_str(), "%d-%d-%d%*[T ]%d:%d:%lf", &year, &mon, &day, &hr, &min, &sec);
    if (n < 5 || mon < 1 || mon > 12 || day < 1 || day > 31 || hr < 0 || hr > 23 || min < 0 || min > 59
            || sec < 0 || sec >= 61)
    {
        return false;
    }
    double jd0, jdf;
    SGP4Funcs::jday_SGP4(year, mon, day, hr, min, sec, jd0, jdf);
    jd = jd0 + jdf;
    return true;
}

std::string formatIsoUtc(double jd)
{
    // arrondi à la seconde entière avant découpage : jamais « :60 »
    time_t t = (time_t)std::llround((jd - JD_UNIX_EPOCH) * 86400.);
    struct tm tm;
    gmtime_r(&t, &tm);
    char buf[32];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &tm);
    return buf;
}

double wrap180(double deg)
{
    return std::remainder(deg, 360.);
}

static std::string trim(const std::string &s)
{
    size_t a = 0, b = s.size();
    while (a < b && std::isspace((unsigned char)s[a]))
        a++;
    while (b > a && std::isspace((unsigned char)s[b - 1]))
        b--;
    return s.substr(a, b - a);
}

static std::vector<std::string> splitLines(const std::string &text)
{
    std::vector<std::string> lines;
    std::string line;
    std::istringstream in(text);
    while (std::getline(in, line))
    {
        line = trim(line);
        if (!line.empty())
            lines.push_back(line);
    }
    return lines;
}

// Somme de contrôle d'une ligne de TLE : chiffres + 1 par signe moins, modulo 10
static bool tleChecksumOk(const std::string &line)
{
    int sum = 0;
    for (size_t i = 0; i < 68; i++)
    {
        char c = line[i];
        if (std::isdigit((unsigned char)c))
            sum += c - '0';
        else if (c == '-')
            sum++;
    }
    return std::isdigit((unsigned char)line[68]) && (sum % 10) == line[68] - '0';
}

bool Orbit::parse(const std::string &text, std::string &err)
{
    ok = false;
    std::string t = trim(text);
    if (t.empty())
    {
        err = "empty orbit text";
        return false;
    }

    if (t[0] == '{' || t[0] == '[')
        ok = parseOmm(t, FMT_JSON, err);
    else if (t[0] == '<')
        ok = parseOmm(t, FMT_XML, err);
    else if (t.find("EPOCH") != std::string::npos && t.find('=') != std::string::npos)
        ok = parseOmm(t, FMT_KVN, err);
    else
        ok = parseTle(t, err);
    return ok;
}

// Les retours à la ligne ne sont pas fiables (certains clients les remplacent par des espaces ou
// les suppriment) : on cherche une ligne 1 de 69 caractères à la somme de contrôle juste, suivie
// (après d'éventuels blancs) d'une ligne 2 elle aussi valide. Le nom est ce qui précède.
bool Orbit::parseTle(const std::string &text, std::string &err)
{
    std::string l1, l2;
    size_t i1 = std::string::npos;
    bool seen_line1 = false;
    for (size_t i = 0; i + 69 <= text.size() && i1 == std::string::npos; i++)
    {
        if (text.compare(i, 2, "1 ") != 0)
            continue;
        seen_line1 = true;
        std::string a = text.substr(i, 69);
        if (a.find_first_of("\r\n") != std::string::npos || !tleChecksumOk(a))
            continue;
        size_t j = i + 69;
        while (j < text.size() && std::isspace((unsigned char)text[j]))
            j++;
        if (j + 69 > text.size() || text.compare(j, 2, "2 ") != 0)
            continue;
        std::string b = text.substr(j, 69);
        if (b.find_first_of("\r\n") != std::string::npos || !tleChecksumOk(b))
            continue;
        l1 = a;
        l2 = b;
        i1 = i;
    }
    if (i1 == std::string::npos)
    {
        err = seen_line1 ? "invalid TLE (lines must be 69 characters long, with a correct checksum)"
              : "not a TLE (no line starting with \"1 \" followed by a line starting with \"2 \") nor an OMM";
        return false;
    }

    // twoline2rv lit des colonnes fixes et modifie les chaînes : copies de 130 caractères
    char s1[130] = {0}, s2[130] = {0};
    strncpy(s1, l1.c_str(), 69);
    strncpy(s2, l2.c_str(), 69);
    double startmfe, stopmfe, deltamin;
    rec = elsetrec();
    SGP4Funcs::twoline2rv(s1, s2, 'c', 'e', 'i', wgs72, startmfe, stopmfe, deltamin, rec);
    if (rec.error != 0)
    {
        err = "SGP4 initialisation failed (error " + std::to_string(rec.error) + ")";
        return false;
    }

    m_format = "TLE";
    std::vector<std::string> before = splitLines(text.substr(0, i1));
    m_name = before.empty() ? "" : before.back();
    if (m_name.compare(0, 2, "0 ") == 0) // format 3LE de space-track
        m_name = trim(m_name.substr(2));
    if (m_name.empty())
        m_name = trim(l1.substr(2, 5));
    return true;
}

// Valeur d'un champ OMM, en ne lisant que le premier objet du texte
static bool ommField(const std::string &t, int fmt, const char *key, std::string &val)
{
    const size_t klen = strlen(key);
    if (fmt == FMT_JSON)
    {
        std::string pat = std::string("\"") + key + "\"";
        size_t p = t.find(pat);
        size_t obj_end = t.find('}');
        if (p == std::string::npos || (obj_end != std::string::npos && p > obj_end))
            return false;
        p = t.find(':', p + pat.size());
        if (p == std::string::npos)
            return false;
        p++;
        while (p < t.size() && std::isspace((unsigned char)t[p]))
            p++;
        if (p < t.size() && t[p] == '"')
        {
            size_t e = t.find('"', p + 1);
            if (e == std::string::npos)
                return false;
            val = t.substr(p + 1, e - p - 1);
        }
        else
        {
            size_t e = t.find_first_of(",}] \t\r\n", p);
            val = t.substr(p, e == std::string::npos ? std::string::npos : e - p);
        }
        val = trim(val);
        return true;
    }
    if (fmt == FMT_XML)
    {
        size_t first_end = t.find("</omm>");
        size_t p = 0;
        while ((p = t.find(std::string("<") + key, p)) != std::string::npos)
        {
            if (first_end != std::string::npos && p > first_end)
                return false;
            char c = p + 1 + klen < t.size() ? t[p + 1 + klen] : '\0';
            if (c == '>' || std::isspace((unsigned char)c))
            {
                size_t b = t.find('>', p);
                size_t e = b == std::string::npos ? b : t.find('<', b);
                if (e == std::string::npos)
                    return false;
                val = trim(t.substr(b + 1, e - b - 1));
                return true;
            }
            p++;
        }
        return false;
    }
    // KVN : « CLE = valeur [unité] »
    std::istringstream in(t);
    std::string line;
    bool seen_epoch = false;
    while (std::getline(in, line))
    {
        line = trim(line);
        if (line.compare(0, klen, key) != 0)
        {
            // un second objet commence au CCSDS_OMM_VERS suivant
            if (line.compare(0, 14, "CCSDS_OMM_VERS") == 0 && seen_epoch)
                return false;
            if (line.compare(0, 5, "EPOCH") == 0)
                seen_epoch = true;
            continue;
        }
        size_t p = klen;
        while (p < line.size() && std::isspace((unsigned char)line[p]))
            p++;
        if (p >= line.size() || line[p] != '=')
            continue;
        val = line.substr(p + 1);
        size_t u = val.find('[');
        if (u != std::string::npos)
            val = val.substr(0, u);
        val = trim(val);
        return true;
    }
    return false;
}

bool Orbit::parseOmm(const std::string &t, int fmt, std::string &err)
{
    static const char *fmt_names[] = {"TLE", "OMM KVN", "OMM XML", "OMM JSON"};
    auto get = [&](const char *key, std::string &v)
    {
        return ommField(t, fmt, key, v);
    };
    auto num = [&](const char *key, double &v, bool required)
    {
        std::string s;
        if (!get(key, s) || s.empty())
        {
            if (required)
                err = std::string("OMM field ") + key + " missing";
            else
                v = 0;
            return !required;
        }
        char *end = nullptr;
        v = strtod(s.c_str(), &end);
        if (end == s.c_str())
        {
            err = std::string("OMM field ") + key + " is not a number: " + s;
            return false;
        }
        return true;
    };

    std::string theory;
    if (get("MEAN_ELEMENT_THEORY", theory) && theory != "SGP4" && theory != "SGP/SGP4")
    {
        err = "unsupported MEAN_ELEMENT_THEORY " + theory + " (only SGP4)";
        return false;
    }
    std::string epoch_s;
    double epoch;
    if (!get("EPOCH", epoch_s) || !parseIsoUtc(epoch_s, epoch))
    {
        err = "OMM field EPOCH missing or not in ISO format";
        return false;
    }
    double mm, ecc, inc, raan, argp, ma, bstar, ndot, nddot;
    if (!num("MEAN_MOTION", mm, true) || !num("ECCENTRICITY", ecc, true) || !num("INCLINATION", inc, true)
            || !num("RA_OF_ASC_NODE", raan, true) || !num("ARG_OF_PERICENTER", argp, true)
            || !num("MEAN_ANOMALY", ma, true) || !num("BSTAR", bstar, false)
            || !num("MEAN_MOTION_DOT", ndot, false) || !num("MEAN_MOTION_DDOT", nddot, false))
    {
        return false;
    }
    if (mm <= 0 || ecc < 0 || ecc >= 1)
    {
        err = "OMM elements out of range (MEAN_MOTION > 0, 0 <= ECCENTRICITY < 1)";
        return false;
    }

    std::string norad, name;
    get("NORAD_CAT_ID", norad);
    char satn[9] = {0};
    strncpy(satn, norad.c_str(), 5);

    // Mêmes conversions que twoline2rv : tours/jour -> rad/min, degrés -> radians
    const double xpdotp = 1440. / (2. * M_PI);
    rec = elsetrec();
    rec.jdsatepoch = std::floor(epoch);
    rec.jdsatepochF = epoch - rec.jdsatepoch;
    if (!SGP4Funcs::sgp4init(wgs72, 'i', satn, epoch - JD_1949, bstar, ndot / (xpdotp * 1440.),
                             nddot / (xpdotp * 1440. * 1440.), ecc, argp * DEG, inc * DEG, ma * DEG, mm / xpdotp,
                             raan * DEG, rec) || rec.error != 0)
    {
        err = "SGP4 initialisation failed (error " + std::to_string(rec.error) + ")";
        return false;
    }
    // sgp4init ne recopie pas tous les éléments
    rec.jdsatepoch = std::floor(epoch);
    rec.jdsatepochF = epoch - rec.jdsatepoch;

    m_format = fmt_names[fmt];
    if (!get("OBJECT_NAME", m_name) || m_name.empty())
        m_name = norad;
    return true;
}

bool Orbit::teme(double tsince_min, double r[3], double v[3]) const
{
    return ok && SGP4Funcs::sgp4(rec, tsince_min, r, v) && rec.error == 0;
}

bool Orbit::look(double jd, const Site &site, Look &out, double clock_s, double plane_km) const
{
    double r[3], v[3];
    if (!teme((jd - rec.jdsatepoch - rec.jdsatepochF) * 1440. + clock_s / 60., r, v))
        return false;

    if (plane_km != 0)
    {
        double h[3];
        SGP4Funcs::cross_SGP4(r, v, h);
        double hn = SGP4Funcs::mag_SGP4(h);
        for (int i = 0; i < 3; i++)
            r[i] += plane_km * h[i] / hn;
    }

    // Observateur (WGS84) dans le repère terrestre, puis tourné du temps sidéral moyen vers TEME
    const double a = 6378.137, f = 1. / 298.257223563, e2 = f * (2. - f);
    double phi = site.lat_deg * DEG, lam = site.lon_deg * DEG, h = site.elev_m / 1000.;
    double N = a / std::sqrt(1. - e2 * std::sin(phi) * std::sin(phi));
    double xe = (N + h) * std::cos(phi) * std::cos(lam);
    double ye = (N + h) * std::cos(phi) * std::sin(lam);
    double ze = (N * (1. - e2) + h) * std::sin(phi);
    double gmst = SGP4Funcs::gstime_SGP4(jd);
    double obs[3] = {xe * std::cos(gmst) - ye * std::sin(gmst), xe * std::sin(gmst) + ye * std::cos(gmst), ze};

    double rho[3] = {r[0] - obs[0], r[1] - obs[1], r[2] - obs[2]};
    double range = SGP4Funcs::mag_SGP4(rho);
    double ra = std::atan2(rho[1], rho[0]);
    double de = std::asin(rho[2] / range);
    double ha = gmst + lam - ra;

    out.ha_deg = wrap180(ha / DEG);
    out.de_deg = de / DEG;
    out.range_km = range;

    double H = out.ha_deg * DEG;
    out.alt_deg = std::asin(std::sin(phi) * std::sin(de) + std::cos(phi) * std::cos(de) * std::cos(H)) / DEG;
    out.az_deg = std::atan2(-std::cos(de) * std::sin(H),
                            std::sin(de) * std::cos(phi) - std::cos(de) * std::cos(H) * std::sin(phi)) / DEG;
    if (out.az_deg < 0)
        out.az_deg += 360.;

    if (site.refraction && out.alt_deg > -2)
    {
        // Formule de Sæmundsson (à partir de la hauteur vraie, 10 °C, 1010 hPa) ; puis retour en HA/DE
        double h = std::max(out.alt_deg, -1.);
        out.alt_deg += 1.02 / std::tan((h + 10.3 / (h + 5.11)) * DEG) / 60.;
        double alt = out.alt_deg * DEG, az = out.az_deg * DEG;
        double sin_de = std::sin(phi) * std::sin(alt) + std::cos(phi) * std::cos(alt) * std::cos(az);
        out.de_deg = std::asin(sin_de) / DEG;
        out.ha_deg = std::atan2(-std::cos(alt) * std::sin(az),
                                std::sin(alt) * std::cos(phi) - std::cos(alt) * std::cos(az) * std::sin(phi)) / DEG;
    }
    return true;
}

// Instant où f change de signe entre a et b (f(a) et f(b) de signes opposés), à 0,05 s près
static bool bisect(const std::function<bool(double, double &)> &f, double a, double b, double &res)
{
    double fa;
    if (!f(a, fa))
        return false;
    while (b - a > 0.05 / 86400.)
    {
        double m = (a + b) / 2, fm;
        if (!f(m, fm))
            return false;
        if ((fm >= 0) == (fa >= 0))
        {
            a = m;
            fa = fm;
        }
        else
        {
            b = m;
        }
    }
    res = (a + b) / 2;
    return true;
}

bool Orbit::findPass(double jd_from, double jd_to, const Site &site, Pass &out, double clock_s, double plane_km) const
{
    out = Pass();
    Look l;
    auto alt = [&](double jd, double &v)
    {
        if (!look(jd, site, l, clock_s, plane_km))
            return false;
        v = l.alt_deg;
        return true;
    };
    auto ha = [&](double jd, double &v)
    {
        if (!look(jd, site, l, clock_s, plane_km))
            return false;
        v = l.ha_deg;
        return true;
    };

    double a;
    if (!alt(jd_from, a))
        return false;

    double rise = jd_from;
    if (a > 0)
    {
        // Déjà levé : on cherche le lever en arrière
        double t = jd_from;
        out.rise_found = false;
        while (t > jd_from - SEARCH_SPAN)
        {
            double tp = t - SEARCH_STEP, ap;
            if (!alt(tp, ap))
                return false;
            if (ap <= 0)
            {
                if (!bisect(alt, tp, t, rise))
                    return false;
                out.rise_found = true;
                break;
            }
            t = tp;
        }
        if (!out.rise_found)
            rise = t;
    }
    else
    {
        // Pas encore levé : il doit se lever avant jd_to
        double t = jd_from, at = a;
        while (at <= 0)
        {
            double tn = t + SEARCH_STEP;
            if (tn > jd_to || tn > jd_from + SEARCH_SPAN)
                return false;
            if (!alt(tn, at))
                return false;
            if (at > 0)
            {
                if (!bisect(alt, t, tn, rise))
                    return false;
                out.rise_found = true;
            }
            t = tn;
        }
    }
    out.rise_jd = rise;

    // Coucher, culmen et passages au méridien supérieur
    double t = rise, prev_ha;
    if (!ha(t, prev_ha))
        return false;
    out.set_found = false;
    while (t < std::max(rise, jd_from) + SEARCH_SPAN)
    {
        double tn = t + SEARCH_STEP, an, han;
        if (!alt(tn, an))
            return false;
        han = l.ha_deg;
        if (an > out.max_alt_deg)
        {
            out.max_alt_deg = an;
            out.max_alt_jd = tn;
        }
        // méridien supérieur, dans un sens ou dans l'autre : HA change de signe loin de ±180°
        if ((prev_ha < 0) != (han < 0) && std::fabs(prev_ha) < 90 && std::fabs(han) < 90)
        {
            double m;
            if (!bisect(ha, t, tn, m))
                return false;
            out.meridian_jd.push_back(m);
        }
        if (an <= 0)
        {
            double s;
            if (!bisect(alt, t, tn, s))
                return false;
            out.set_jd = s;
            out.set_found = true;
            break;
        }
        prev_ha = han;
        t = tn;
    }
    if (!out.set_found)
        out.set_jd = t;
    return true;
}

}
