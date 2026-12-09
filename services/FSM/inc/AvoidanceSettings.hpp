#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace services {

/// Geometrie de l'evitement en arc en S (4 phases) : recul (+ pause), sortie, arc de retour, recherche de secours.
struct AvoidanceSettings {
    static constexpr float MIN_POST_REVERSE_WAIT_S = 0.0f;
    static constexpr float MAX_POST_REVERSE_WAIT_S = 5.0f;
    static constexpr float DEFAULT_POST_REVERSE_WAIT_S = 0.20f;

    static bool valid_post_reverse_wait(float seconds) {
        return std::isfinite(seconds) && seconds >= MIN_POST_REVERSE_WAIT_S && seconds <= MAX_POST_REVERSE_WAIT_S;
    }

    float reverse_dist_m{0.25f};
    float post_reverse_wait_s{DEFAULT_POST_REVERSE_WAIT_S};
    float out_angle_deg{45.0f};
    float out_dist_m{0.15f};
    float sweep_angle_deg{25.0f};
    float sweep_dist_m{0.80f};
    float return_dist_m{0.50f};

    struct Field {
        const char* key;
        float AvoidanceSettings::*member;
        float min;
        float max;
    };

    static const std::array<Field, 6>& fields() {
        static const std::array<Field, 6> table{{
            {"AVOID_REVERSE_DIST_M",  &AvoidanceSettings::reverse_dist_m,  0.0f,  3.0f},
            {"AVOID_OUT_ANGLE_DEG",   &AvoidanceSettings::out_angle_deg,   5.0f,  45.0f},
            {"AVOID_OUT_DIST_M",      &AvoidanceSettings::out_dist_m,      0.02f, 3.0f},
            {"AVOID_SWEEP_ANGLE_DEG", &AvoidanceSettings::sweep_angle_deg, 5.0f,  45.0f},
            {"AVOID_SWEEP_DIST_M",    &AvoidanceSettings::sweep_dist_m,    0.05f, 3.0f},
            {"AVOID_RETURN_DIST_M",   &AvoidanceSettings::return_dist_m,   0.02f, 3.0f},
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
