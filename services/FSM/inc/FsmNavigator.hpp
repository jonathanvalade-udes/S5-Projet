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

    void init(float kp, float kd, float speed_mps);
    void update_controllers(float kp, float kd, float speed_mps);

    FsmNavOutput step(shared::fsm::MachineStates current_state, float dt,
                      float current_dist_cm, const float line_darkness[5],
                      bool start_triggered, float avoid_side, float obstacle_stop_dist_cm);

    /// Reglages de l'evitement d'obstacle (angles et distances), lus dans fsm.conf.
    void set_avoidance(const AvoidanceSettings& settings) { m_obstacle_avoidance.set_settings(settings); }

    /// Reglages de l'approche d'un obstacle : distance de ralentissement, marge avant l'evitement, attente apres l'arret.
    void set_obstacle_tuning(const ObstacleTuning& tuning) { m_tuning = tuning; }

    void reset_controllers();
    PolynomialLineTracker& get_line_tracker() { return m_poly_tracker; }
    const PolynomialLineTracker& get_line_tracker() const { return m_poly_tracker; }
    void set_steering_offset(float offset) { m_poly_tracker.set_offset(offset); }
    void set_line_darkness_threshold(float threshold) {
        const float clamped = std::clamp(threshold, PolynomialLineTracker::MIN_DARKNESS_THRESHOLD, PolynomialLineTracker::MAX_DARKNESS_THRESHOLD);
        m_poly_tracker.set_darkness_threshold(clamped);
        m_obstacle_avoidance.set_darkness_threshold(clamped);
    }
    float line_darkness_threshold() const { return m_poly_tracker.get_darkness_threshold(); }

    /// Nombre minimal de capteurs sombres (2 a 5) requis pour declencher l'arret final en T.
    static bool is_valid_finish_min_sensors(float value) {
        return std::isfinite(value) &&
               std::floor(value) == value &&
               value >= static_cast<float>(PolynomialLineTracker::MIN_FINISH_MIN_SENSORS) &&
               value <= static_cast<float>(PolynomialLineTracker::MAX_FINISH_MIN_SENSORS);
    }
    bool set_finish_min_sensors(float value) {
        if (!is_valid_finish_min_sensors(value)) return false;
        m_poly_tracker.set_finish_min_sensors(static_cast<int>(value));
        return true;
    }
    int finish_min_sensors() const { return m_poly_tracker.get_finish_min_sensors(); }
    float get_current_speed() const;
    float compute_bounded_velocity(float desired_v, float dt, float steering_deg = 0.0f);
    static float compute_motor_power(float bounded_v);
    static bool is_valid_speed(float speed_mps);
    bool set_max_acceleration(float value);
    float max_acceleration() const { return m_max_acceleration; }
    static bool is_valid_acceleration(float value);

    /// Distance de freinage visee apres la detection du T final (m). Prise en compte a la prochaine arrivee.
    bool set_finish_stop_dist(float value);
    float finish_stop_dist() const { return m_finish_stop_dist_m; }
    static bool is_valid_finish_stop_dist(float value);
    /// Deceleration appliquee depuis la detection du T (0 hors arrivee).
    float finish_deceleration() const { return m_finish_decel; }

    /// Ralentissement en courbe : vitesse = SPEED_MPS x (1 - gain x forme(x)), x = position de la ligne calculee sur l'ADC.
    /// 0 = desactive. Pris en compte au cycle suivant.
    bool set_curve_slowdown_gain(float value);
    float curve_slowdown_gain() const { return m_curve_slowdown_gain; }
    static bool is_valid_curve_slowdown_gain(float value);
    /// Vitesse visee en suivi de ligne. Ligne perdue : la vitesse visee du dernier cycle ou la ligne etait vue est gardee.
    float curve_speed_target(const LineTrackingResult& track);

    /// Vrai si la puissance moteur doit etre coupee d'un coup : urgence demandee, Failure ou Abort. L'etat Stopped n'en fait PAS
    /// partie : a l'arrivee (ou en pause) le profil de vitesse freine progressivement (acceleration maximale), ce qui evite de
    /// faire tomber la bille. Une coupure brusque a pleine vitesse la ferait tomber.
    static bool must_cut_power(shared::fsm::MachineStates state, bool req_emergency);

    static constexpr float REFERENCE_POWER_PCT = 50.0f;
    static constexpr float DEFAULT_SPEED_MPS = picar::constants::PHYSICAL_SPEED_AT_HALF_THROTTLE;
    // Limite g * profondeur / rayon, arrondie vers le bas.
    static constexpr float CUP_ACCEL_LIMIT = 0.735f;
    static constexpr float MIN_ACCELERATION = 0.05f;
    static constexpr float DEFAULT_FINISH_STOP_DIST_M = 0.20f;
    static constexpr float MIN_FINISH_STOP_DIST_M = 0.03f;
    static constexpr float MAX_FINISH_STOP_DIST_M = 0.60f;
    static constexpr float FINISH_REARM_DELAY_S = 0.5f;
    static constexpr float DEFAULT_CURVE_SLOWDOWN_GAIN = 0.0f;
    static constexpr float MIN_CURVE_SLOWDOWN_GAIN = 0.0f;
    // Sous 1 : a gain 1, le robot s'arreterait des que la ligne passe sous un capteur exterieur.
    static constexpr float MAX_CURVE_SLOWDOWN_GAIN = 0.80f;

    static constexpr float LINE_NOISE_FLOOR = 0.05f;
    static constexpr float LINE_DARKNESS_GAMMA = 1.0f;
    static constexpr float NOMINAL_LINE_KP = 0.58f;

    /// Pré-traite les valeurs de noirceur [0, 1] sans marche discontinue au seuil de bruit.
    static void shape_line_darkness(const float raw[5], float shaped[5]);

    /// Plafonne la vitesse pour pouvoir s'arreter a obstacle_stop_dist_cm sans depasser a_max (v = sqrt(2*a*d)).
    float limit_approach_speed(float desired_v, float current_dist_cm, float obstacle_stop_dist_cm,
                               float steering_deg = 0.0f, float dt = 0.02f) const;

private:
    std::unique_ptr<LineFollowerController> m_line_controller;
    PolynomialLineTracker m_poly_tracker;
    std::unique_ptr<MotionProfiler> m_motion_profiler;
    ObstacleAvoidance m_obstacle_avoidance;
    ObstacleTuning m_tuning;

    float limit_curve_speed(float target, float steering_deg) const;

    float longitudinal_limit(float speed, float steering_deg) const;
    void start_finish_braking(float speed);
    void clear_finish();

    float m_speed_mps{DEFAULT_SPEED_MPS};
    float m_max_acceleration{CUP_ACCEL_LIMIT};
    float m_last_steer_degrees{0.0f};
    float m_state_timer{0.0f};
    float m_state_distance{0.0f};
    bool m_course_finished{false};
    float m_finish_stop_dist_m{DEFAULT_FINISH_STOP_DIST_M};
    float m_finish_decel{0.0f};
    float m_curve_slowdown_gain{DEFAULT_CURVE_SLOWDOWN_GAIN};
    float m_curve_speed_factor{1.0f};   // 1 - gain x forme, garde quand la ligne est perdue
};

} // namespace services
