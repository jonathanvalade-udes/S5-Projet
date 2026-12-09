#pragma once

#include <algorithm>
#include "AvoidanceSettings.hpp"

namespace services {

/// Manoeuvre de contournement d'un obstacle en arc en S (4 phases), sans capteur de position.
/// Le recul (optionnel si distance = 0) est suivi d'une pause a l'arret pour stabiliser la bille.
/// L'arc de retour (etape 3, apres une marge aveugle initiale) et la recherche de secours (etape 4) cherchent la ligne.
///
///   etape 1  Reverse (+ PostReverseWait)  reculer droit puis pause a l'arret
///   etape 2  TurnOut                      roues braquees (cote choisi) pour s'ecarter de l'obstacle
///   etape 3  SweepBack                    arc continu vers la ligne jusqu'a la detecter
///   etape 4  FindLine                     roues droites de secours jusqu'a trouver la ligne
///
/// Appelee a chaque cycle par FsmNavigator (etats RightDeviation / LeftDeviation).
class ObstacleAvoidance {
public:
    enum class DeviationResult { Running, LineFound, SearchLine };

    /// Reglages (angles et distances). Valeurs bornees. A appeler avant reset() ou a chaud.
    void set_settings(const AvoidanceSettings& settings) {
        m_cfg = settings;
        m_cfg.clamp_all();
    }
    const AvoidanceSettings& settings() const { return m_cfg; }

    /// Demarre une manoeuvre. trim_deg = biais de braquage appris (roues mal alignees).
    void reset(float trim_deg);

    /// Un pas de manoeuvre. side = +1 (droite) / -1 (gauche), darkness = 5 capteurs de ligne (0..1),
    /// current_speed = vitesse estimee (m/s). Ecrit le braquage (deg) et la vitesse (m/s) a commander.
    DeviationResult update(float side, float dt, const float darkness[5],
                           float current_speed, float speed_mps,
                           float& steering_deg, float& velocity);

    void set_ignore_finish(float duration_s) { m_ignore_finish_s = duration_s; }
    void update_ignore_finish(float dt) { m_ignore_finish_s = std::max(0.0f, m_ignore_finish_s - dt); }
    bool is_finish_ignored() const { return m_ignore_finish_s > 0.0f; }

    void set_darkness_threshold(float threshold) { m_darkness_threshold = std::clamp(threshold, 0.10f, 0.90f); }
    float get_darkness_threshold() const { return m_darkness_threshold; }

    /// Numero de l'etape (1 a 4) en cours.
    int get_step() const;

private:
    enum Segment { Reverse = 0, PostReverseWait, TurnOut, SweepBack, FindLine, SegmentCount };

    float steering_for(float side) const;
    float distance_for_segment() const;
    bool line_seen(const float darkness[5]) const;
    void next_segment();
    bool post_reverse_wait_done(float current_speed, float dt);

    AvoidanceSettings m_cfg;

    Segment m_segment{Reverse};
    float m_segment_distance{0.0f};   // distance parcourue dans le segment courant (m)
    double m_total_time{0.0};
    bool m_post_reverse_stopped{false};
    double m_post_reverse_elapsed_s{0.0};
    float m_post_reverse_wait_s{AvoidanceSettings::DEFAULT_POST_REVERSE_WAIT_S};
    float m_trim_deg{0.0f};
    float m_ignore_finish_s{0.0f};
    float m_darkness_threshold{0.50f};
};

} // namespace services
