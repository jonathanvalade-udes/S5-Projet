#pragma once

#include <memory>
#include "fsm/machine_component.hpp"
#include "control/line_follower.hpp"
#include "control/motion_profiler.hpp"
#include "control/picar_constants.hpp"
#include "ObstacleAvoidance.hpp"
#include "ObstacleTuning.hpp"
#include "PolynomialLineTracker.hpp"

namespace services {

struct FsmNavOutput {
    float desired_velocity{0.0f};
    float desired_steering{0.0f};
    bool req_emergency{false};
    bool state_changed{false};
    shared::fsm::MachineStates next_state{shared::fsm::MachineStates::Init};
};

class FsmNavigator {
public:
    FsmNavigator();
    ~FsmNavigator() = default;

    void init(float kp, float kd, float cruise_speed, float min_curve_speed, float max_accel);
    void update_controllers(float kp, float kd, float cruise_speed, float min_curve_speed, float max_accel);

    FsmNavOutput step(shared::fsm::MachineStates current_state, float dt,
                      float current_dist_cm, const float line_darkness[5],
                      bool start_triggered, float avoid_side, float obstacle_stop_dist_cm,
                      float reverse_speed, float curve_safety_factor);

    /// Reglages de l'evitement d'obstacle (12 etapes : angles, durees, vitesses), lus dans fsm.conf.
    void set_avoidance(const AvoidanceSettings& settings) { m_obstacle_avoidance.set_settings(settings); }

    /// Reglages de l'approche d'un obstacle : distance de ralentissement, marge avant l'evitement, attente apres l'arret.
    void set_obstacle_tuning(const ObstacleTuning& tuning) { m_tuning = tuning; }

    /// Duree maximale (s) sans voir la ligne en suivi de ligne : au-dela, arret d'urgence (Failure) au lieu de rouler a l'aveugle.
    /// 0 = desactive.
    void set_line_lost_timeout(float seconds) { m_line_lost_timeout_s = std::max(0.0f, seconds); }

    void reset_controllers();
    PolynomialLineTracker& get_line_tracker() { return m_poly_tracker; }
    const PolynomialLineTracker& get_line_tracker() const { return m_poly_tracker; }
    void set_steering_offset(float offset) { m_poly_tracker.set_offset(offset); }
    float get_current_speed() const;
    float compute_bounded_velocity(float desired_v, float dt);
    /// Puissance moteur (%) pour une vitesse donnee : vitesse / croisiere x power_at_cruise_pct.
    float compute_motor_power(float bounded_v, float cruise_speed, float power_at_cruise_pct = REFERENCE_POWER_PCT);

    /// Vrai si la puissance moteur doit etre coupee d'un coup : urgence demandee, Failure ou Abort. L'etat Stopped n'en fait PAS
    /// partie : a l'arrivee (ou en pause) le profil de vitesse freine progressivement (acceleration maximale), ce qui evite de
    /// faire tomber la bille. Une coupure brusque a pleine vitesse la ferait tomber.
    static bool must_cut_power(shared::fsm::MachineStates state, bool req_emergency);

    /// La barre d'arrivee n'est acceptee que si la ligne est suivie sans interruption depuis au moins ce temps (s) : une ligne
    /// recoupee en biais (virage, apres un evitement) allume aussi 4 capteurs, mais juste apres une perte de ligne.
    static constexpr float FINISH_MIN_TRACKED_S = 0.5f;

    /// Valeur par defaut de LINE_LOST_TIMEOUT_S et bornes acceptees (s).
    static constexpr float DEFAULT_LINE_LOST_TIMEOUT_S = 10.0f;
    static constexpr float MAX_LINE_LOST_TIMEOUT_S = 120.0f;

    /// Puissance (%) a la vitesse de croisiere. 50 = reference validee (environ 0,32 m/s) sur laquelle l'evitement est calibre.
    static constexpr float REFERENCE_POWER_PCT = 50.0f;
    /// Bornes de MAX_POWER_PCT (puissance a la croisiere) et de STRAIGHT_CRUISE_SPEED : seulement des valeurs absurdes
    /// sont refusees (un moteur ne tourne pas sous quelques % de puissance, et la puissance ne depasse pas 100 %).
    static constexpr float MIN_POWER_PCT = 5.0f;
    static constexpr float MAX_POWER_PCT = 100.0f;
    static constexpr float MIN_CRUISE_SPEED = 0.05f;
    static constexpr float MAX_CRUISE_SPEED = 2.0f;

    static constexpr float LINE_NOISE_FLOOR = 0.08f;
    static constexpr float LINE_DARKNESS_GAMMA = 0.60f;
    static constexpr float LINE_VISIBLE_THRESHOLD = 0.50f;
    static constexpr float LINE_KP_SOFT_SCALE = 0.60f;
    static constexpr float LINE_LOST_MAX_STEER_DEG = 15.0f;

    /// Pré-traite les valeurs de noirceur [0, 1] pour élargir la sensibilité sur les bords.
    static void shape_line_darkness(const float raw[5], float shaped[5]);

    /// Plafonne la vitesse pour pouvoir s'arreter a obstacle_stop_dist_cm sans depasser a_max (v = sqrt(2*a*d)).
    float limit_approach_speed(float desired_v, float current_dist_cm, float obstacle_stop_dist_cm) const;

private:
    std::unique_ptr<LineFollowerController> m_line_controller;
    PolynomialLineTracker m_poly_tracker;
    std::unique_ptr<MotionProfiler> m_motion_profiler;
    ObstacleAvoidance m_obstacle_avoidance;
    ObstacleTuning m_tuning;

    float m_cruise_speed{0.35f};
    float m_min_curve_speed{0.17f};
    float m_line_lost_timeout_s{DEFAULT_LINE_LOST_TIMEOUT_S};
    float m_last_lost_time_s{0.0f};   // duree de perte de ligne du cycle precedent (pour journaliser la reprise)
    float m_tracked_time_s{0.0f};     // duree depuis laquelle la ligne est vue sans interruption
    float m_last_steer_degrees{0.0f};
    float m_state_timer{0.0f};
    float m_state_distance{0.0f};
    bool m_course_finished{false};
};

} // namespace services
