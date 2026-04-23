#pragma once
/// @file gpx_kml.h
/// @brief GPX and KML import/export for drone mission waypoints.
///
/// Simple string-based XML generation and parsing — no external libraries.
/// Coordinate mapping: sim X→longitude offset, sim Y→latitude offset from
/// a base point (San Francisco: 37.7749°N, 122.4194°W).

#include "navigation.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace gpxkml {

// ── Coordinate conversion ────────────────────────────────────────────────────

constexpr double kBaseLat =  37.7749;
constexpr double kBaseLon = -122.4194;
constexpr double kMetersPerDegreeLat = 110540.0;
constexpr double kMetersPerDegreeLon = 111320.0;

inline double sim_x_to_lon(double x) { return kBaseLon + x / kMetersPerDegreeLon; }
inline double sim_y_to_lat(double y) { return kBaseLat + y / kMetersPerDegreeLat; }
inline double lon_to_sim_x(double lon) { return (lon - kBaseLon) * kMetersPerDegreeLon; }
inline double lat_to_sim_y(double lat) { return (lat - kBaseLat) * kMetersPerDegreeLat; }

// ── File I/O helpers ─────────────────────────────────────────────────────────

inline bool save_to_file(const std::string& path, const std::string& content) {
    std::ofstream ofs(path);
    if (!ofs) return false;
    ofs << content;
    return ofs.good();
}

inline std::string load_from_file(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs) return {};
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return ss.str();
}

// ── Export ────────────────────────────────────────────────────────────────────

inline std::string export_gpx(const std::vector<nav::Waypoint>& waypoints,
                               const std::string& name = "Drone Mission") {
    std::ostringstream os;
    os << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
       << "<gpx version=\"1.1\" creator=\"AutonomousDroneSim\"\n"
       << "     xmlns=\"http://www.topografix.com/GPX/1/1\">\n"
       << "  <metadata><name>" << name << "</name></metadata>\n";

    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        const auto& wp = waypoints[i];
        char buf[256];
        std::snprintf(buf, sizeof(buf),
            "  <wpt lat=\"%.8f\" lon=\"%.8f\">\n"
            "    <ele>%.2f</ele>\n"
            "    <name>%s</name>\n"
            "  </wpt>\n",
            sim_y_to_lat(wp.position.y),
            sim_x_to_lon(wp.position.x),
            wp.position.z,
            wp.label.empty()
                ? (std::string("WP") + std::to_string(i)).c_str()
                : wp.label.c_str());
        os << buf;
    }

    os << "</gpx>\n";
    return os.str();
}

inline std::string export_kml(const std::vector<nav::Waypoint>& waypoints,
                               const std::string& name = "Drone Mission") {
    std::ostringstream os;
    os << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
       << "<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n"
       << "<Document>\n"
       << "  <name>" << name << "</name>\n";

    // Individual placemarks
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        const auto& wp = waypoints[i];
        std::string label_str = wp.label.empty()
            ? std::string("WP") + std::to_string(i)
            : wp.label;
        char buf[512];
        std::snprintf(buf, sizeof(buf),
            "  <Placemark>\n"
            "    <name>%s</name>\n"
            "    <Point>\n"
            "      <altitudeMode>relativeToGround</altitudeMode>\n"
            "      <coordinates>%.8f,%.8f,%.2f</coordinates>\n"
            "    </Point>\n"
            "  </Placemark>\n",
            label_str.c_str(),
            sim_x_to_lon(wp.position.x),
            sim_y_to_lat(wp.position.y),
            wp.position.z);
        os << buf;
    }

    // Route line
    if (waypoints.size() >= 2) {
        os << "  <Placemark>\n"
           << "    <name>Route</name>\n"
           << "    <LineString>\n"
           << "      <altitudeMode>relativeToGround</altitudeMode>\n"
           << "      <coordinates>\n";
        for (const auto& wp : waypoints) {
            char buf[128];
            std::snprintf(buf, sizeof(buf), "        %.8f,%.8f,%.2f\n",
                sim_x_to_lon(wp.position.x),
                sim_y_to_lat(wp.position.y),
                wp.position.z);
            os << buf;
        }
        os << "      </coordinates>\n"
           << "    </LineString>\n"
           << "  </Placemark>\n";
    }

    os << "</Document>\n</kml>\n";
    return os.str();
}

// ── Import helpers ───────────────────────────────────────────────────────────

namespace detail {

/// Find content between <tag...> and </tag>, starting search at pos.
/// Returns the content, advances pos past </tag>.  Returns empty on failure.
inline std::string extract_tag(const std::string& xml, const std::string& tag,
                                std::size_t& pos) {
    std::string open = "<" + tag;
    auto start = xml.find(open, pos);
    if (start == std::string::npos) return {};

    // Find end of opening tag (handles attributes)
    auto gt = xml.find('>', start);
    if (gt == std::string::npos) return {};

    auto content_start = gt + 1;
    std::string close = "</" + tag + ">";
    auto end = xml.find(close, content_start);
    if (end == std::string::npos) return {};

    pos = end + close.size();
    return xml.substr(content_start, end - content_start);
}

/// Extract attribute value from a tag string, e.g. lat="37.7" → "37.7"
inline std::string extract_attr(const std::string& xml, const std::string& attr,
                                 std::size_t region_start) {
    std::string needle = attr + "=\"";
    auto pos = xml.find(needle, region_start);
    if (pos == std::string::npos) return {};
    auto val_start = pos + needle.size();
    auto val_end = xml.find('"', val_start);
    if (val_end == std::string::npos) return {};
    return xml.substr(val_start, val_end - val_start);
}

} // namespace detail

inline std::vector<nav::Waypoint> import_gpx(const std::string& xml) {
    std::vector<nav::Waypoint> result;
    std::size_t pos = 0;

    while (pos < xml.size()) {
        auto wpt_start = xml.find("<wpt", pos);
        if (wpt_start == std::string::npos) break;

        // Find closing </wpt>
        auto wpt_end = xml.find("</wpt>", wpt_start);
        if (wpt_end == std::string::npos) break;
        wpt_end += 6;

        std::string lat_s = detail::extract_attr(xml, "lat", wpt_start);
        std::string lon_s = detail::extract_attr(xml, "lon", wpt_start);

        if (lat_s.empty() || lon_s.empty()) { pos = wpt_end; continue; }

        double lat = std::stod(lat_s);
        double lon = std::stod(lon_s);

        // Extract elevation
        double ele = 10.0; // default
        std::size_t ele_pos = wpt_start;
        std::string ele_s = detail::extract_tag(xml.substr(0, wpt_end), "ele", ele_pos);
        if (!ele_s.empty()) ele = std::stod(ele_s);

        // Extract name
        std::string name;
        std::size_t name_pos = wpt_start;
        name = detail::extract_tag(xml.substr(0, wpt_end), "name", name_pos);

        nav::Waypoint wp;
        wp.position = {lon_to_sim_x(lon), lat_to_sim_y(lat), ele};
        wp.loiter_time_sec = 0.0;
        wp.label = name;
        result.push_back(wp);

        pos = wpt_end;
    }
    return result;
}

inline std::vector<nav::Waypoint> import_kml(const std::string& xml) {
    std::vector<nav::Waypoint> result;
    std::size_t pos = 0;

    while (pos < xml.size()) {
        auto pm_start = xml.find("<Placemark>", pos);
        if (pm_start == std::string::npos) break;

        auto pm_end = xml.find("</Placemark>", pm_start);
        if (pm_end == std::string::npos) break;
        pm_end += 12;

        std::string section = xml.substr(pm_start, pm_end - pm_start);

        // Extract name
        std::string name;
        std::size_t np = 0;
        name = detail::extract_tag(section, "name", np);

        // Check for <Point> (single waypoint)
        std::size_t cp = 0;
        std::string coords = detail::extract_tag(section, "coordinates", cp);
        if (!coords.empty() && section.find("<Point>") != std::string::npos) {
            // Parse "lon,lat,alt"
            double lon = 0, lat = 0, alt = 10.0;
            if (std::sscanf(coords.c_str(), "%lf,%lf,%lf", &lon, &lat, &alt) >= 2) {
                nav::Waypoint wp;
                wp.position = {lon_to_sim_x(lon), lat_to_sim_y(lat), alt};
                wp.loiter_time_sec = 0.0;
                wp.label = name;
                result.push_back(wp);
            }
        }
        // Check for <LineString> (route — each coordinate becomes a waypoint)
        else if (!coords.empty() && section.find("<LineString>") != std::string::npos) {
            std::istringstream iss(coords);
            std::string token;
            int idx = 0;
            while (iss >> token) {
                double lon = 0, lat = 0, alt = 10.0;
                if (std::sscanf(token.c_str(), "%lf,%lf,%lf", &lon, &lat, &alt) >= 2) {
                    nav::Waypoint wp;
                    wp.position = {lon_to_sim_x(lon), lat_to_sim_y(lat), alt};
                    wp.loiter_time_sec = 0.0;
                    wp.label = "RT" + std::to_string(idx++);
                    result.push_back(wp);
                }
            }
        }

        pos = pm_end;
    }
    return result;
}

} // namespace gpxkml
