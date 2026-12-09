#include "ObstacleAvoidance.hpp"
#include <iostream>

namespace services {

namespace {

// Securite : echeance absolue, y compris si la vitesse estimee reste nulle
constexpr float TOTAL_TIMEOUT_S = 45.0f;

// Detection du ruban (etapes 10 et 12) : un capteur assez sombre, ou plusieurs moyennement sombres
constexpr float LINE_TOTAL_DARKNESS = 0.35f;
constexpr float LINE_TOTAL_MIN_SENSOR = 0.35f;

struct SegmentInfo {
    int step;               // numero de l'etape pendant laquelle le robot avance
    const char* label;      // texte du journal
};

constexpr SegmentInfo SEGMENTS[] = {
    {1,  "etape 1 : reculer"},
    {1,  "freinage apres le recul"},
    {3,  "etapes 2-3 : roues braquees (cote choisi), avancer"},
    {5,  "etapes 4-5 : roues droites, avancer en diagonale"},
    {7,  "etapes 6-7 : roues braquees de l'autre cote, avancer"},
    {8,  "etape 8 : roues droites, avancer (parallele a la ligne)"},
    {10, "etapes 9-10 : roues braquees vers la ligne, avancer jusqu'a trouver la ligne"},
    {12, "etapes 11-12 : roues droites, avancer jusqu'a trouver la ligne"},
};

} // namespace

void ObstacleAvoidance::reset(float trim_deg) {
    m_segment = Reverse;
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
        case Reverse:      return m_cfg.reverse_dist_m;
        case TurnAway:     return m_cfg.turn_away_dist_m;
        case Diagonal:     return m_cfg.diag_dist_m;
        case TurnOpposite: return m_cfg.turn_opposite_dist_m;
        case Parallel:     return m_cfg.parallel_dist_m;
        case TurnToLine:   return m_cfg.turn_to_line_dist_m;
        case FindLine:     return m_cfg.return_dist_m;
        default:           return 0.0f;
    }
}

float ObstacleAvoidance::steering_for(float side) const {
    switch (m_segment) {
        case TurnAway:     return side * m_cfg.angle1_deg;
        case TurnOpposite: return -side * m_cfg.angle2_deg;
        case TurnToLine:   return -side * m_cfg.angle3_deg;
        default:           return 0.0f;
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

        if ((m_segment == TurnToLine || m_segment == FindLine) && line_seen(darkness)) {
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
