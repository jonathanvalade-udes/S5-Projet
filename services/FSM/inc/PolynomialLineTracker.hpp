#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace services {

enum class LineRegion {
    Central_Int3,       // |x| <= 0.35 : Int3 dominant (ligne droite, corrections fines)
    Inter_Int2_Int4,    // 0.35 < |x| <= 0.70 : Int2 ou Int4 dominant (virage moyen)
    Extreme_Int1_Int5   // |x| > 0.70 : Int1 ou Int5 dominant (virage serre R >= 120 mm)
};

struct LineTrackingResult {
    float steer_degrees{0.0f};
    float line_position{0.0f};
    LineRegion region{LineRegion::Central_Int3};
    bool line_detected{false};
    bool is_finished{false};
    float lost_time_s{0.0f};   // duree (s) depuis laquelle la ligne n'est plus vue (0 tant qu'elle est vue)
};

/**
 * @brief Suivi de ligne a loi polynomiale de degre 2 par regions de capteurs [Int1..Int5].
 * 
 * - Centre (Int3, x = 0) : sommet de la parabole a 0 deg + offset (pente nulle d_theta/dx = 0).
 * - Regions decoupees selon les 5 capteurs TCRT5000.
 * - Amortissement derive anti-depassement et filtrage passe-bas EMA.
 */
class PolynomialLineTracker {
public:
    static constexpr float MAX_STEER_DEG = 45.0f;
    static constexpr float WEIGHTS[5] = {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f}; // Int1..Int5

    explicit PolynomialLineTracker(float kp_scale = 1.0f, float kd = 0.05f, float offset = 0.0f)
        : m_kp_scale(kp_scale), m_kd(kd), m_offset(offset) {}

    void reset() {
        m_filtered_pos = 0.0f;
        m_last_pos = 0.0f;
        m_has_history = false;
        m_lost_time_s = 0.0f;
    }

    void set_kp_scale(float scale) { m_kp_scale = std::max(0.1f, scale); }
    float get_kp_scale() const { return m_kp_scale; }

    void set_kd(float kd) { m_kd = std::max(0.0f, kd); }
    float get_kd() const { return m_kd; }

    /// Active ou non la detection de la barre d'arrivee. Desactivee (juste apres un evitement, ou ligne perdue) : la voiture recoupe
    /// le ruban en biais, plusieurs capteurs voient du noir a la fois, et ce n'est pas la barre : on calcule alors la position normalement.
    void set_finish_detection(bool enabled) { m_finish_detection = enabled; }

    /// Constante de temps (s) de l'amortissement de la derniere position quand la ligne est perdue. 0 = on la garde.
    void set_lost_tau(float tau_s) { m_lost_tau_s = std::max(0.0f, tau_s); }
    float get_lost_tau() const { return m_lost_tau_s; }

    void set_offset(float offset) { m_offset = std::clamp(offset, -15.0f, 15.0f); }
    float get_offset() const { return m_offset; }

    LineTrackingResult update(const float darkness[5], float dt) {
        LineTrackingResult res{};
        if (dt <= 0.0f) dt = 0.02f;

        float total = 0.0f;
        float weighted = 0.0f;
        int dark_count = 0;

        for (int i = 0; i < 5; ++i) {
            float d = std::clamp(darkness[i], 0.0f, 1.0f);
            if (d > 0.5f) dark_count++;
            total += d;
            weighted += WEIGHTS[i] * d;
        }

        // 1. Detection barre d'arret terminale en T (au moins 4 capteurs actifs)
        if (m_finish_detection && (dark_count >= 4 || total >= 3.6f)) {
            res.is_finished = true;
            res.steer_degrees = m_offset;
            return res;
        }

        // 2. Modelisation continue de la position de la ligne [-1.0, +1.0]
        if (total > 0.05f) {
            float raw_pos = weighted / total;
            res.line_detected = true;
            m_lost_time_s = 0.0f;

            if (!m_has_history) {
                m_filtered_pos = raw_pos;
                m_has_history = true;
            } else {
                constexpr float ALPHA = 0.50f;
                m_filtered_pos += ALPHA * (raw_pos - m_filtered_pos);
            }
        } else {
            // Ligne perdue : on garde la derniere position mesuree (la ligne est de ce cote) pour continuer a braquer vers elle.
            // Un amortissement vers zero (m_lost_tau_s > 0) redresserait les roues et la voiture s'eloignerait de la ligne.
            res.line_detected = false;
            m_lost_time_s += dt;
            if (m_lost_tau_s > 0.0f) m_filtered_pos *= std::max(0.0f, 1.0f - dt / m_lost_tau_s);
        }

        res.lost_time_s = m_lost_time_s;
        res.line_position = std::clamp(m_filtered_pos, -1.0f, 1.0f);
        float abs_x = std::abs(res.line_position);

        // 3. Identification de la region des capteurs
        if (abs_x <= 0.35f) {
            res.region = LineRegion::Central_Int3;
        } else if (abs_x <= 0.70f) {
            res.region = LineRegion::Inter_Int2_Int4;
        } else {
            res.region = LineRegion::Extreme_Int1_Int5;
        }

        // 4. Terme derive amortisseur (prevention de sur-oscillation)
        float d_pos = 0.0f;
        if (dt > 0.0f && m_has_history) {
            d_pos = (m_filtered_pos - m_last_pos) / dt;
            d_pos = std::clamp(d_pos, -10.0f, 10.0f);
        }
        m_last_pos = m_filtered_pos;

        // 5. Loi polynomiale de degre 2 : theta = sign(x) * MAX_STEER * x^2 + offset
        float sign_x = (res.line_position >= 0.0f) ? 1.0f : -1.0f;
        float quad_steer = sign_x * MAX_STEER_DEG * (abs_x * abs_x) * m_kp_scale;
        float steer = quad_steer + (m_kd * d_pos * MAX_STEER_DEG) + m_offset;

        res.steer_degrees = std::clamp(steer, -MAX_STEER_DEG, MAX_STEER_DEG);
        return res;
    }

private:
    float m_kp_scale{1.0f};
    float m_kd{0.05f};
    float m_offset{0.0f};
    bool m_finish_detection{true};
    float m_lost_tau_s{0.0f};
    float m_lost_time_s{0.0f};
    float m_filtered_pos{0.0f};
    float m_last_pos{0.0f};
    bool m_has_history{false};
};

} // namespace services
