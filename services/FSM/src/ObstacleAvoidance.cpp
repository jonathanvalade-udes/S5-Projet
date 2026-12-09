#include "ObstacleAvoidance.hpp"
#include <iostream>

namespace services {

namespace {

// Securite : echeance absolue, y compris si la vitesse estimee reste nulle
constexpr float TOTAL_TIMEOUT_S = 45.0f;

// Detection du ruban (etapes 3 et 4) : un capteur assez sombre, ou plusieurs moyennement sombres
constexpr float LINE_TOTAL_DARKNESS = 0.35f;
constexpr float LINE_TOTAL_MIN_SENSOR = 0.35f;
// Fraction aveugle en debut d'arc SweepBack pour eviter un faux positif sur la ligne de depart
constexpr float SWEEP_LINE_DETECT_START_FRACTION = 0.35f;

struct SegmentInfo {
    int step;               // numero de l'etape (1 a 4)
    const char* label;      // texte du journal
};

constexpr SegmentInfo SEGMENTS[] = {
    {1, "etape 1 : reculer"},
    {1, "freinage apres le recul"},
    {2, "etape 2 : virage de sortie (cote choisi)"},
    {3, "etape 3 : arc de contournement et retour vers la ligne"},
    {4, "etape 4 : roues droites, recherche de secours de la ligne"},
};

} // namespace

void ObstacleAvoidance::reset(float trim_deg) {
    m_segment = (m_cfg.reverse_dist_m > 0.0f) ? Reverse : TurnOut;
    m_segment_distance = 0.0f;
    m_total_time = 0.0;
    m_post_reverse_stopped = false;
    m_post_reverse_elapsed_s = 0.0;
    m_post_reverse_wait_s = m_cfg.post_reverse_wait_s;
    m_trim_deg = trim_deg;
}

int ObstacleAvoidance::get_step() const {
    return SEGMENTS[m_segment].step;
}

bool ObstacleAvoidance::line_seen(const float darkness[5]) const {
    const float max_darkness = std::max({darkness[0], darkness[1], darkness[2], darkness[3], darkness[4]});
    const float total_darkness = darkness[0] + darkness[1] + darkness[2] + darkness[3] + darkness[4];
    return max_darkness >= m_darkness_threshold ||
           (total_darkness >= LINE_TOTAL_DARKNESS && max_darkness >= LINE_TOTAL_MIN_SENSOR);
}

float ObstacleAvoidance::distance_for_segment() const {
    switch (m_segment) {
        case Reverse:   return m_cfg.reverse_dist_m;
        case TurnOut:   return m_cfg.out_dist_m;
        case SweepBack: return m_cfg.sweep_dist_m;
        case FindLine:  return m_cfg.return_dist_m;
        default:        return 0.0f;
    }
}

float ObstacleAvoidance::steering_for(float side) const {
    switch (m_segment) {
        case TurnOut:   return side * m_cfg.out_angle_deg;
        case SweepBack: return -side * m_cfg.sweep_angle_deg;
        default:        return 0.0f;
    }
}

void ObstacleAvoidance::next_segment() {
    const int next = static_cast<int>(m_segment) + 1;
    if (next >= SegmentCount) return;
    m_segment = static_cast<Segment>(next);
    m_segment_distance = 0.0f;
    std::cout << "[ObstacleAvoidance] " << SEGMENTS[m_segment].label << " (t=" << m_total_time << " s)" << std::endl;
}

bool ObstacleAvoidance::post_reverse_wait_done(float current_speed, float dt) {
    if (current_speed != 0.0f) {
        m_post_reverse_stopped = false;
        m_post_reverse_elapsed_s = 0.0;
        return false;
    }
    if (m_post_reverse_stopped) {
        m_post_reverse_elapsed_s += dt;
    } else {
        m_post_reverse_stopped = true;
        std::cout << "[ObstacleAvoidance] Pause apres le recul (t=" << m_total_time << " s)" << std::endl;
    }
    // Tolérance sous la microseconde pour les conversions float du pas et du réglage.
    return m_post_reverse_elapsed_s + 1e-7 >= m_post_reverse_wait_s;
}

ObstacleAvoidance::DeviationResult ObstacleAvoidance::update(
    float side, float dt, const float darkness[5],
    float current_speed, float speed_mps, float& steering_deg, float& velocity) {
    m_total_time += dt;
    steering_deg = 0.0f;
    velocity = 0.0f;
    if (m_total_time >= TOTAL_TIMEOUT_S + m_post_reverse_wait_s) return DeviationResult::SearchLine;

    if (m_segment != PostReverseWait) {
        const float direction = m_segment == Reverse ? -1.0f : 1.0f;
        m_segment_distance += std::max(0.0f, direction * current_speed) * dt;

        const bool detect_line =
            (m_segment == FindLine) ||
            (m_segment == SweepBack &&
             m_segment_distance >= m_cfg.sweep_dist_m * SWEEP_LINE_DETECT_START_FRACTION);
        if (detect_line && line_seen(darkness)) {
            return DeviationResult::LineFound;
        }
        if (m_segment_distance >= distance_for_segment()) {
            if (m_segment == FindLine) return DeviationResult::SearchLine;
            next_segment();
        }
    }

    if (m_segment == PostReverseWait) {
        steering_deg = std::clamp(m_trim_deg, -45.0f, 45.0f);
        if (!post_reverse_wait_done(current_speed, dt)) return DeviationResult::Running;
        next_segment();
    }

    steering_deg = std::clamp(steering_for(side) + m_trim_deg, -45.0f, 45.0f);
    velocity = m_segment == Reverse ? -speed_mps : speed_mps;
    return DeviationResult::Running;
}

} // namespace services
