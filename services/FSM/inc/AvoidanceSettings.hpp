#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace services {

/// Geometrie des segments, calibree sur le rejeu de la manoeuvre a 50 Hz.
struct AvoidanceSettings {
    static constexpr float MIN_POST_REVERSE_WAIT_S = 0.0f;
    static constexpr float MAX_POST_REVERSE_WAIT_S = 5.0f;
    static constexpr float DEFAULT_POST_REVERSE_WAIT_S = 0.20f;

    static bool valid_post_reverse_wait(float seconds) {
        return std::isfinite(seconds) && seconds >= MIN_POST_REVERSE_WAIT_S && seconds <= MAX_POST_REVERSE_WAIT_S;
    }

    float reverse_dist_m{0.25f};
    float post_reverse_wait_s{DEFAULT_POST_REVERSE_WAIT_S};
    float angle1_deg{45.0f};
    float turn_away_dist_m{0.106f};
    float diag_dist_m{0.179f};
    float angle2_deg{45.0f};
    float turn_opposite_dist_m{0.115f};
    float parallel_dist_m{0.163f};
    float angle3_deg{45.0f};
    float turn_to_line_dist_m{0.145f};
    float return_dist_m{0.563f};

    struct Field {
        const char* key;
        float AvoidanceSettings::*member;
        float min;
        float max;
    };

    static const std::array<Field, 10>& fields() {
        static const std::array<Field, 10> table{{
            {"AVOID_REVERSE_DIST_M",       &AvoidanceSettings::reverse_dist_m,        0.02f, 3.0f},
            {"AVOID_ANGLE_1_DEG",          &AvoidanceSettings::angle1_deg,            0.0f,  45.0f},
            {"AVOID_TURN_AWAY_DIST_M",     &AvoidanceSettings::turn_away_dist_m,      0.01f, 3.0f},
            {"AVOID_DIAG_DIST_M",          &AvoidanceSettings::diag_dist_m,           0.01f, 3.0f},
            {"AVOID_ANGLE_2_DEG",          &AvoidanceSettings::angle2_deg,            0.0f,  45.0f},
            {"AVOID_TURN_OPPOSITE_DIST_M", &AvoidanceSettings::turn_opposite_dist_m,  0.01f, 3.0f},
            {"AVOID_PARALLEL_DIST_M",      &AvoidanceSettings::parallel_dist_m,       0.01f, 3.0f},
            {"AVOID_ANGLE_3_DEG",          &AvoidanceSettings::angle3_deg,            0.0f,  45.0f},
            {"AVOID_TURN_TO_LINE_DIST_M",  &AvoidanceSettings::turn_to_line_dist_m,   0.01f, 3.0f},
            {"AVOID_RETURN_DIST_M",        &AvoidanceSettings::return_dist_m,         0.02f, 3.0f},
        }};
        return table;
    }

    /// Ramene tous les reglages dans leurs bornes.
    void clamp_all() {
        for (const auto& f : fields()) this->*(f.member) = std::clamp(this->*(f.member), f.min, f.max);
    }

    /// Regle la cle demandee (bornee). Retourne false si la cle n'est pas un reglage d'evitement.
    bool set(const std::string& key, float value) {
        for (const auto& f : fields()) {
            if (key == f.key) {
                this->*(f.member) = std::clamp(value, f.min, f.max);
                return true;
            }
        }
        return false;
    }

    /// Valeur courante d'une cle (0 si inconnue).
    float get(const std::string& key) const {
        for (const auto& f : fields()) {
            if (key == f.key) return this->*(f.member);
        }
        return 0.0f;
    }
};

} // namespace services
