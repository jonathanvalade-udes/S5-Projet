#include "FsmNavigator.hpp"
#include <iostream>
#include <algorithm>
#include <cmath>

namespace services {

namespace {
constexpr float MIN_SPEED_MPS = 0.05f;
constexpr float MAX_SPEED_MPS = FsmNavigator::DEFAULT_SPEED_MPS;
constexpr float CURVE_ACCEL_FRACTION = 0.64f;

float curvature(float steering_deg) {
    constexpr float DEG_TO_RAD = 0.01745329252f;
    return std::tan(std::abs(steering_deg) * DEG_TO_RAD) / MotionProfiler::WHEELBASE_M;
}
}

FsmNavigator::FsmNavigator() = default;

void FsmNavigator::init(float kp, float kd, float speed_mps) {
    m_speed_mps = speed_mps;
    m_poly_tracker.set_kp_scale(kp / NOMINAL_LINE_KP);
    m_poly_tracker.set_kd(kd);
    m_line_controller = std::make_unique<LineFollowerController>(kp * 0.60f, kd, speed_mps, 0.0f);
    m_motion_profiler = std::make_unique<MotionProfiler>(m_max_acceleration, speed_mps);
}

void FsmNavigator::update_controllers(float kp, float kd, float speed_mps) {
    m_speed_mps = speed_mps;
    m_poly_tracker.set_kp_scale(kp / NOMINAL_LINE_KP);
    m_poly_tracker.set_kd(kd);
    if (m_motion_profiler) {
        m_motion_profiler->set_max_speed(speed_mps);
    }
    if (m_line_controller) {
        m_line_controller->set_kp(kp * 0.60f);
        m_line_controller->set_kd(kd);
        m_line_controller->set_cruise_speed(speed_mps);
    }
}

void FsmNavigator::shape_line_darkness(const float raw[5], float shaped[5]) {
    constexpr float denom = 1.0f - LINE_NOISE_FLOOR;
    for (int i = 0; i < 5; ++i) {
        const float d = std::clamp(raw[i], 0.0f, 1.0f);
        if (d <= LINE_NOISE_FLOOR) {
            shaped[i] = 0.0f;
        } else {
            const float clean = (d - LINE_NOISE_FLOOR) / denom;
            shaped[i] = (LINE_DARKNESS_GAMMA == 1.0f) ? clean : std::pow(clean, LINE_DARKNESS_GAMMA);
        }
    }
}

void FsmNavigator::reset_controllers() {
    m_poly_tracker.reset();
    if (m_line_controller) m_line_controller->reset();
    if (m_motion_profiler) m_motion_profiler->reset(0.0f);
    m_last_steer_degrees = 0.0f;
    m_state_timer = 0.0f;
    m_state_distance = 0.0f;
    m_curve_speed_factor = 1.0f;
    clear_finish();
}

void FsmNavigator::start_finish_braking(float speed) {
    // a = v² / (2d) : deceleration constante qui arrete le robot apres m_finish_stop_dist_m (vitesse estimee, sans encodeur).
    const float wanted = speed * speed / (2.0f * m_finish_stop_dist_m);
    m_finish_decel = std::clamp(wanted, MIN_ACCELERATION, m_max_acceleration);
    m_course_finished = true;
}

void FsmNavigator::clear_finish() {
    m_course_finished = false;
    m_finish_decel = 0.0f;
}

bool FsmNavigator::is_valid_finish_stop_dist(float value) {
    return std::isfinite(value) && value >= MIN_FINISH_STOP_DIST_M && value <= MAX_FINISH_STOP_DIST_M;
}

bool FsmNavigator::set_finish_stop_dist(float value) {
    if (!is_valid_finish_stop_dist(value)) return false;
    m_finish_stop_dist_m = value;
    return true;
}

bool FsmNavigator::is_valid_curve_slowdown_gain(float value) {
    return std::isfinite(value) && value >= MIN_CURVE_SLOWDOWN_GAIN && value <= MAX_CURVE_SLOWDOWN_GAIN;
}

bool FsmNavigator::set_curve_slowdown_gain(float value) {
    if (!is_valid_curve_slowdown_gain(value)) return false;
    m_curve_slowdown_gain = value;
    return true;
}

float FsmNavigator::curve_speed_target(const LineTrackingResult& track) {
    // La position vient de la moyenne ponderee des noirceurs ADC : elle varie sans palier entre les capteurs.
    if (track.line_detected) {
        const float shape = PolynomialLineTracker::curve_shape(std::abs(track.line_position));
        m_curve_speed_factor = 1.0f - m_curve_slowdown_gain * shape;
    }
    // Ligne perdue : m_curve_speed_factor n'est pas modifie, la vitesse visee reste celle du moment.
    return std::max(std::min(m_speed_mps, MIN_SPEED_MPS), m_speed_mps * m_curve_speed_factor);
}

float FsmNavigator::get_current_speed() const {
    return m_motion_profiler ? m_motion_profiler->get_current_speed() : 0.0f;
}

float FsmNavigator::compute_bounded_velocity(float desired_v, float dt, float steering_deg) {
    const float current = get_current_speed();
    // Amener la rampe a zero avant une inversion, meme si le pas permet de le franchir.
    if (current * desired_v < 0.0f) desired_v = 0.0f;

    if (m_finish_decel > 0.0f) {
        // Freinage d'arrivee au T : deceleration fixee a la detection, jusqu'a l'arret.
        m_motion_profiler->set_max_accel(m_finish_decel);
        return m_motion_profiler->update(desired_v, dt);
    }
    const float peak_speed = std::max(std::abs(current), std::abs(desired_v));
    m_motion_profiler->set_max_accel(longitudinal_limit(peak_speed, steering_deg));
    return m_motion_profiler->update(desired_v, dt);
}

float FsmNavigator::longitudinal_limit(float speed, float steering_deg) const {
    const float lateral = speed * speed * curvature(steering_deg);
    const float margin_sq = CUP_ACCEL_LIMIT * CUP_ACCEL_LIMIT - lateral * lateral;
    // Si le braquage depasse deja le budget, prioriser le freinage.
    if (margin_sq <= 0.0f) return m_max_acceleration;
    return std::clamp(std::sqrt(margin_sq), MIN_ACCELERATION, m_max_acceleration);
}

float FsmNavigator::limit_curve_speed(float target, float steering_deg) const {
    const float k = curvature(steering_deg);
    if (k <= 0.0f) return target;
    const float limit = std::sqrt(CUP_ACCEL_LIMIT * CURVE_ACCEL_FRACTION / k);
    return std::clamp(target, -limit, limit);
}

bool FsmNavigator::is_valid_speed(float speed_mps) {
    return std::isfinite(speed_mps) && speed_mps >= MIN_SPEED_MPS && speed_mps <= MAX_SPEED_MPS;
}

bool FsmNavigator::is_valid_acceleration(float value) {
    return std::isfinite(value) && value >= MIN_ACCELERATION && value <= CUP_ACCEL_LIMIT;
}

bool FsmNavigator::set_max_acceleration(float value) {
    if (!is_valid_acceleration(value)) return false;
    m_max_acceleration = value;
    return true;
}

bool FsmNavigator::must_cut_power(shared::fsm::MachineStates state, bool req_emergency) {
    return req_emergency ||
           state == shared::fsm::MachineStates::Failure ||
           state == shared::fsm::MachineStates::Abort;
}

float FsmNavigator::compute_motor_power(float bounded_v) {
    const float pct = bounded_v / DEFAULT_SPEED_MPS * REFERENCE_POWER_PCT;
    return std::clamp(pct, -100.0f, 100.0f);
}

float FsmNavigator::limit_approach_speed(float desired_v, float current_dist_cm, float obstacle_stop_dist_cm,
                                       float steering_deg, float dt) const {
    const float distance = std::max(0.0f, (current_dist_cm - obstacle_stop_dist_cm) / 100.0f);
    const float peak_speed = std::max(std::abs(get_current_speed()), std::min(desired_v, m_speed_mps));
    const float decel = longitudinal_limit(peak_speed, steering_deg);
    const float braking_distance = peak_speed * dt + peak_speed * peak_speed / (2.0f * decel);
    if (current_dist_cm >= m_tuning.slowdown_dist_cm && distance > braking_distance) return desired_v;

    // d = v * dt + v² / (2a) : une période réservée à la réaction.
    const float reaction = decel * dt;
    return std::min(desired_v, std::sqrt(reaction * reaction + 2.0f * decel * distance) - reaction);
}

FsmNavOutput FsmNavigator::step(shared::fsm::MachineStates current_state, float dt,
                               float current_dist_cm, const float line_darkness[5],
                               bool start_triggered, float avoid_side, float obstacle_stop_dist_cm) {
    FsmNavOutput out{};
    const float curr_v = get_current_speed();

    auto set_transition = [&](shared::fsm::MachineStates next) {
        if (next == shared::fsm::MachineStates::LineFollowingForward) {
            m_poly_tracker.reset();
        }
        out.state_changed = true;
        out.next_state = next;
        m_state_timer = 0.0f;
        m_state_distance = 0.0f;
    };

    if (current_state == shared::fsm::MachineStates::Abort ||
        current_state == shared::fsm::MachineStates::Failure) {
        clear_finish();
    }

    switch (current_state) {
        case shared::fsm::MachineStates::Init:
            m_state_timer += dt;
            if (m_state_timer >= 0.1f) set_transition(shared::fsm::MachineStates::Unarmed);
            break;

        case shared::fsm::MachineStates::Unarmed:
            m_state_timer += dt;
            if (m_state_timer >= 0.4f) set_transition(shared::fsm::MachineStates::Armed);
            break;

        case shared::fsm::MachineStates::Armed:
            m_state_timer += dt;
            if (start_triggered) {
                reset_controllers();
                set_transition(shared::fsm::MachineStates::LineFollowingForward);
            }
            break;

        case shared::fsm::MachineStates::LineFollowingForward: {
            m_obstacle_avoidance.update_ignore_finish(dt);
            if (m_line_controller) {
                m_line_controller->set_finish_detection(!m_obstacle_avoidance.is_finish_ignored());
            }

            float shaped_darkness[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
            shape_line_darkness(line_darkness, shaped_darkness);

            LineTrackingResult track_res = m_poly_tracker.update(shaped_darkness, dt);

            // Maintien du contrôleur auxiliaire pour l'apprentissage du trim
            if (m_line_controller) {
                m_line_controller->update_analog(shaped_darkness, dt);
            }

            if (track_res.is_finished && !m_obstacle_avoidance.is_finish_ignored()) {
                start_finish_braking(curr_v);
                set_transition(shared::fsm::MachineStates::Stopped);
                break;
            }
            if (current_dist_cm <= obstacle_stop_dist_cm) {
                set_transition(shared::fsm::MachineStates::CollisionRisk);
                break;
            }

            out.desired_steering = track_res.steer_degrees;
            m_last_steer_degrees = track_res.steer_degrees;

            // Ralentissement selon la position de la ligne, puis limites physiques. La rampe borne ensuite chaque variation.
            const float curve_target = limit_curve_speed(curve_speed_target(track_res), out.desired_steering);
            out.desired_velocity = limit_approach_speed(curve_target, current_dist_cm, obstacle_stop_dist_cm, out.desired_steering, dt);
            break;
        }

        case shared::fsm::MachineStates::CollisionRisk:
            if (current_dist_cm > obstacle_stop_dist_cm + m_tuning.avoid_margin_cm) {
                // Obstacle temporaire disparu (ex: piéton) : reprise sans arrêt complet
                set_transition(shared::fsm::MachineStates::LineFollowingForward);
                break;
            }
            if (m_motion_profiler && m_motion_profiler->get_current_speed() < 0.03f) {
                set_transition(shared::fsm::MachineStates::Stopped);
            }
            break;

        case shared::fsm::MachineStates::Stopped:
            if (m_course_finished) {
                // Le delai de rearmement ne compte qu'une fois le robot arrete.
                m_state_timer = (curr_v == 0.0f) ? m_state_timer + dt : 0.0f;
                if (m_state_timer >= FINISH_REARM_DELAY_S) {
                    clear_finish();
                    set_transition(shared::fsm::MachineStates::Armed);
                }
                break;
            }
            m_state_timer += dt;
            if (m_state_timer >= m_tuning.stop_wait_s) {
                const float obstacle_check_dist = obstacle_stop_dist_cm + m_tuning.avoid_margin_cm;
                if (current_dist_cm <= obstacle_check_dist) {
                    set_transition(avoid_side < 0.0f ? shared::fsm::MachineStates::LeftDeviation : shared::fsm::MachineStates::RightDeviation);
                    float trim = m_line_controller ? m_line_controller->steering_trim() * 45.0f : 0.0f;
                    m_obstacle_avoidance.reset(trim);
                    m_obstacle_avoidance.set_ignore_finish(1.0f);
                } else {
                    set_transition(shared::fsm::MachineStates::LineFollowingForward);
                }
            }
            break;

        case shared::fsm::MachineStates::RightDeviation:
        case shared::fsm::MachineStates::LeftDeviation: {
            float side = (current_state == shared::fsm::MachineStates::RightDeviation) ? 1.0f : -1.0f;
            const float estimated_speed = compute_motor_power(curr_v) / REFERENCE_POWER_PCT * DEFAULT_SPEED_MPS;
            auto res = m_obstacle_avoidance.update(side, dt, line_darkness, estimated_speed, m_speed_mps,
                                                   out.desired_steering, out.desired_velocity);
            out.desired_velocity = limit_curve_speed(out.desired_velocity, out.desired_steering);
            if (out.desired_velocity > 0.0f) {
                out.desired_velocity = limit_approach_speed(out.desired_velocity, current_dist_cm, obstacle_stop_dist_cm, out.desired_steering, dt);
            }
            if (res == ObstacleAvoidance::DeviationResult::LineFound) {
                set_transition(shared::fsm::MachineStates::LineFollowingForward);
            } else if (res == ObstacleAvoidance::DeviationResult::SearchLine) {
                set_transition(shared::fsm::MachineStates::Failure);
                out.req_emergency = true;
            }
            break;
        }

        case shared::fsm::MachineStates::Abort:
        case shared::fsm::MachineStates::Failure:
        default:
            out.desired_velocity = 0.0f;
            out.desired_steering = 0.0f;
            out.req_emergency = true;
            break;
    }

    return out;
}

} // namespace services
