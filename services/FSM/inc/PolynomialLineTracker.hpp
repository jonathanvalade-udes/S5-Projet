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
};

/**
 * @brief Suivi de ligne a loi polynomiale de degre 2 (C1-continue) par regions [Int1..Int5].
 *
 * - Centre (Int3, x = 0) : sommet de la parabole a 0 deg + offset (pente nulle).
 * - Transitions C1 fluides (angle et pente continus) entre Central_Int3, Inter_Int2_Int4 et Extreme_Int1_Int5.
 * - Reponse immediate aux changements de la ligne sans lag EMA sur saut significatif.
 * - Escalade monotone jusqu'a +-45 deg en perte de ligne pour re-acquerir la trajectoire.
 */
class PolynomialLineTracker {
public:
    static constexpr float MAX_STEER_DEG = 45.0f;
    static constexpr float REGION_CENTRAL_END = 0.35f;
    static constexpr float REGION_INTER_END = 0.70f;
    static constexpr float ANGLE_CENTRAL_END_DEG = 2.5f;
    static constexpr float ANGLE_INTER_END_DEG = 12.0f;
    static constexpr float POS_EMA_ALPHA = 0.55f;
    static constexpr float LOST_SEARCH_START_U = 0.40f;
    static constexpr float LOST_SEARCH_RAMP_RATE = 1.5f; // +1.5/s -> atteint 1.0 (25 deg) en <= 0.40 s
    static constexpr float DEFAULT_DARKNESS_THRESHOLD = 0.50f;
    static constexpr float MIN_DARKNESS_THRESHOLD = 0.10f;
    static constexpr float MAX_DARKNESS_THRESHOLD = 0.90f;
    static constexpr int DEFAULT_FINISH_MIN_SENSORS = 4;
    static constexpr int MIN_FINISH_MIN_SENSORS = 2;
    static constexpr int MAX_FINISH_MIN_SENSORS = 5;
    static constexpr float WEIGHTS[5] = {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f}; // Int1..Int5

    explicit PolynomialLineTracker(float kp_scale = 1.0f, float kd = 0.05f, float offset = 0.0f)
        : m_kp_scale(std::max(0.1f, kp_scale)), m_kd(std::max(0.0f, kd)), m_offset(std::clamp(offset, -15.0f, 15.0f)) {}

    void reset() {
        m_filtered_pos = 0.0f;
        m_last_pos = 0.0f;
        m_filtered_d_pos = 0.0f;
        m_last_direction_sign = 1.0f;
        m_lost_search_u = 0.0f;
        m_was_lost = false;
        m_has_history = false;
    }

    void set_kp_scale(float scale) { m_kp_scale = std::max(0.1f, scale); }
    float get_kp_scale() const { return m_kp_scale; }

    void set_kd(float kd) { m_kd = std::max(0.0f, kd); }
    float get_kd() const { return m_kd; }

    void set_offset(float offset) { m_offset = std::clamp(offset, -15.0f, 15.0f); }
    float get_offset() const { return m_offset; }

    void set_darkness_threshold(float threshold) {
        m_darkness_threshold = std::clamp(threshold, MIN_DARKNESS_THRESHOLD, MAX_DARKNESS_THRESHOLD);
    }
    float get_darkness_threshold() const { return m_darkness_threshold; }

    void set_finish_min_sensors(int count) {
        m_finish_min_sensors = std::clamp(count, MIN_FINISH_MIN_SENSORS, MAX_FINISH_MIN_SENSORS);
    }
    int get_finish_min_sensors() const { return m_finish_min_sensors; }

    /**
     * @brief Courbe quadratique de degre 2 raccordee en C1 sur les 3 regions de capteurs.
     * Garantit continuite de l'angle et de la pente aux frontieres 0.35 et 0.70, avec sommet plat en 0.
     */
    static float eval_region_polynomial(float abs_x) {
        const float u = std::clamp(abs_x, 0.0f, 1.0f);
        constexpr float U1 = REGION_CENTRAL_END;
        constexpr float U2 = REGION_INTER_END;
        constexpr float TH1 = ANGLE_CENTRAL_END_DEG;
        constexpr float TH2 = ANGLE_INTER_END_DEG;

        constexpr float A1 = TH1 / (U1 * U1);
        constexpr float S1 = 2.0f * A1 * U1;
        constexpr float DU2 = U2 - U1;
        constexpr float A2 = (TH2 - TH1 - S1 * DU2) / (DU2 * DU2);
        constexpr float S2 = S1 + 2.0f * A2 * DU2;
        constexpr float DU3 = 1.0f - U2;
        constexpr float A3 = (MAX_STEER_DEG - TH2 - S2 * DU3) / (DU3 * DU3);

        if (u <= U1) {
            return A1 * u * u;
        }
        if (u <= U2) {
            const float d = u - U1;
            return TH1 + S1 * d + A2 * d * d;
        }
        const float d = u - U2;
        return TH2 + S2 * d + A3 * d * d;
    }

    /// Meme courbe que le braquage, ramenee a [0, 1] : 0 au centre (Int3), 1 aux extremites (Int1/Int5).
    static float curve_shape(float abs_x) {
        return std::clamp(eval_region_polynomial(abs_x) / MAX_STEER_DEG, 0.0f, 1.0f);
    }

    static LineRegion classify_region(float abs_x) {
        if (abs_x <= REGION_CENTRAL_END) {
            return LineRegion::Central_Int3;
        }
        if (abs_x <= REGION_INTER_END) {
            return LineRegion::Inter_Int2_Int4;
        }
        return LineRegion::Extreme_Int1_Int5;
    }

    LineTrackingResult update(const float darkness[5], float dt) {
        LineTrackingResult res{};
        if (dt <= 0.0f) dt = 0.02f;

        float total = 0.0f;
        float weighted = 0.0f;
        int dark_count = 0;

        for (int i = 0; i < 5; ++i) {
            const float d = std::clamp(darkness[i], 0.0f, 1.0f);
            if (d > m_darkness_threshold) dark_count++;
            total += d;
            weighted += WEIGHTS[i] * d;
        }

        // 1. Detection barre d'arret terminale en T (au moins m_finish_min_sensors capteurs actifs)
        const float finish_total_threshold = 0.9f * static_cast<float>(m_finish_min_sensors);
        if (dark_count >= m_finish_min_sensors || total >= finish_total_threshold) {
            res.is_finished = true;
            res.steer_degrees = m_offset;
            return res;
        }

        // 2. Ligne detectee : lissage EMA doux (0.55) pour eviter le wiggle sans alourdir la reponse
        if (total > 0.05f) {
            const float raw_pos = std::clamp(weighted / total, -1.0f, 1.0f);
            res.line_detected = true;

            if (!m_has_history) {
                m_filtered_pos = raw_pos;
                m_last_pos = raw_pos;
                m_filtered_d_pos = 0.0f;
                m_has_history = true;
            } else {
                if (m_was_lost) {
                    m_filtered_d_pos = 0.0f;
                }
                m_filtered_pos += POS_EMA_ALPHA * (raw_pos - m_filtered_pos);
            }

            m_was_lost = false;
            m_lost_search_u = 0.0f;

            if (std::abs(raw_pos) > 0.02f) {
                m_last_direction_sign = (raw_pos > 0.0f) ? 1.0f : -1.0f;
            } else if (std::abs(raw_pos - m_last_pos) > 0.02f) {
                m_last_direction_sign = (raw_pos > m_last_pos) ? 1.0f : -1.0f;
            }

            res.line_position = std::clamp(m_filtered_pos, -1.0f, 1.0f);
            const float abs_x = std::abs(res.line_position);
            res.region = classify_region(abs_x);

            // Derivee filtree et attenuee au centre pour eviter tout a-coup sur imperfections
            const float raw_d = std::clamp((m_filtered_pos - m_last_pos) / dt, -8.0f, 8.0f);
            m_filtered_d_pos += 0.25f * (raw_d - m_filtered_d_pos);
            m_last_pos = m_filtered_pos;

            const float d_weight = std::clamp(0.35f + 0.65f * (abs_x / 0.50f), 0.35f, 1.0f);
            const float sign_x = (res.line_position >= 0.0f) ? 1.0f : -1.0f;
            const float poly_deg = eval_region_polynomial(abs_x) * m_kp_scale;
            const float d_deg = m_kd * m_filtered_d_pos * MAX_STEER_DEG * d_weight;
            const float steer = sign_x * poly_deg + d_deg + m_offset;

            res.steer_degrees = std::clamp(steer, -MAX_STEER_DEG, MAX_STEER_DEG);
            return res;
        }

        // 3. Perte de ligne : escalade fluide et croissante jusqu'a +-25 deg dans la derniere direction
        res.line_detected = false;
        if (!m_was_lost) {
            m_was_lost = true;
            m_lost_search_u = std::max(std::abs(m_filtered_pos), LOST_SEARCH_START_U);
        } else {
            m_lost_search_u = std::min(1.0f, m_lost_search_u + LOST_SEARCH_RAMP_RATE * dt);
        }

        res.line_position = m_last_direction_sign * m_lost_search_u;
        res.region = classify_region(m_lost_search_u);
        m_filtered_pos = res.line_position;
        m_last_pos = res.line_position;
        m_filtered_d_pos = 0.0f;

        const float search_steer = m_last_direction_sign * eval_region_polynomial(m_lost_search_u) + m_offset;
        res.steer_degrees = std::clamp(search_steer, -MAX_STEER_DEG, MAX_STEER_DEG);
        return res;
    }

private:
    float m_kp_scale{1.0f};
    float m_kd{0.05f};
    float m_offset{0.0f};
    float m_darkness_threshold{DEFAULT_DARKNESS_THRESHOLD};
    int m_finish_min_sensors{DEFAULT_FINISH_MIN_SENSORS};
    float m_filtered_pos{0.0f};
    float m_last_pos{0.0f};
    float m_filtered_d_pos{0.0f};
    float m_last_direction_sign{1.0f};
    float m_lost_search_u{0.0f};
    bool m_was_lost{false};
    bool m_has_history{false};
};

} // namespace services
