#include "FSM.hpp"
#include <iostream>
#include <chrono>
#include <thread>
#include <algorithm>
#include <cstdlib>
#include <string>
#include <limits>

namespace services {

namespace {
// Variable d'environnement AVOID_SIDE (gauche|droite|left|right) : prioritaire sur AVOID_SIDE du fichier de config
// (utilisee par run_sim.sh --direction). -1 = gauche, +1 = droite.
void apply_avoid_side_env(float& avoid_side) {
    const char* side_env = std::getenv("AVOID_SIDE");
    if (!side_env) return;
    const std::string side(side_env);
    if (side == "gauche" || side == "left" || side == "g" || side == "l") avoid_side = -1.0f;
    else if (side == "droite" || side == "right" || side == "d" || side == "r") avoid_side = 1.0f;
    else std::cerr << "[FSM] AVOID_SIDE='" << side << "' inconnu (gauche|droite) -> valeur du fichier de config conservee" << std::endl;
}
} // namespace

FSM::FSM(int hz)
    : m_running(false),
      m_hz(hz > 0 ? hz : 100),
      m_event_pipe("/tmp/peripherals.sock"),
      m_ipc_handler("fsm.conf", "/tmp/fsm.sock") {}

FSM::~FSM() {
    stop();
}

void FSM::transition_to(shared::fsm::MachineStates new_state) {
    if (m_current_state == new_state) return;
    std::cout << "[FSM] Transition: " << static_cast<int>(m_current_state)
              << " -> " << static_cast<int>(new_state) << std::endl;
    m_current_state = new_state;
}

void FSM::update_controllers() {
    m_navigator.update_controllers(m_line_kp, m_line_kd, m_speed_mps);
}

bool FSM::init() {
    std::cout << "[FSM] Initializing Decision & Navigation engine at " << m_hz << " Hz..." << std::endl;

    if (!m_ipc_handler.init(
        [this](const std::string& key, float val) { return apply_config_key(key, val); },
        [this](bool active) {
            std::cout << "[FSM] SetActive command received: " << (active ? "ACTIVE" : "INACTIVE") << std::endl;
            if (active) {
                // Réarmement universel au clic depuis n'importe quel état d'arrêt ou d'erreur
                if (m_current_state == shared::fsm::MachineStates::Stopped ||
                    m_current_state == shared::fsm::MachineStates::Init ||
                    m_current_state == shared::fsm::MachineStates::Failure ||
                    m_current_state == shared::fsm::MachineStates::Abort) {
                    transition_to(shared::fsm::MachineStates::Armed);
                }
            } else {
                transition_to(shared::fsm::MachineStates::Stopped);
            }
            return true;
        },
        [this](uint32_t reason) {
            std::cerr << "[FSM] Emergency Stop command received! Reason: " << reason << std::endl;
            transition_to(shared::fsm::MachineStates::Abort);
            return true;
        }
    )) {
        std::cerr << "[FSM] Failed to initialize IPC handler!" << std::endl;
        return false;
    }

    if (m_ipc_handler.has_key("SPEED_MPS")) {
        m_speed_mps = m_ipc_handler.get_float("SPEED_MPS", std::numeric_limits<float>::quiet_NaN());
        if (!FsmNavigator::is_valid_speed(m_speed_mps)) {
            std::cerr << "[FSM] SPEED_MPS invalide (plage : 0,05 a 0,32 m/s)" << std::endl;
            return false;
        }
    }
    const float max_acceleration = m_ipc_handler.get_float("MAX_ACCELERATION", FsmNavigator::CUP_ACCEL_LIMIT);
    if (!m_navigator.set_max_acceleration(max_acceleration)) {
        std::cerr << "[FSM] MAX_ACCELERATION invalide (plage : 0,05 a 0,735 m/s²)" << std::endl;
        return false;
    }
    const float finish_stop_dist = m_ipc_handler.get_float("FINISH_STOP_DIST_M", FsmNavigator::DEFAULT_FINISH_STOP_DIST_M);
    if (!m_navigator.set_finish_stop_dist(finish_stop_dist)) {
        std::cerr << "[FSM] FINISH_STOP_DIST_M invalide (plage : 0,03 a 0,60 m)" << std::endl;
        return false;
    }
    const float finish_min_sensors = m_ipc_handler.get_float(
        "FINISH_MIN_SENSORS", static_cast<float>(PolynomialLineTracker::DEFAULT_FINISH_MIN_SENSORS));
    if (!m_navigator.set_finish_min_sensors(finish_min_sensors)) {
        std::cerr << "[FSM] FINISH_MIN_SENSORS invalide (plage : 2 a 5 capteurs entiers)" << std::endl;
        return false;
    }
    std::cout << "[FSM] Freinage au T final sur " << m_navigator.finish_stop_dist()
              << " m (seuil : " << m_navigator.finish_min_sensors() << " capteurs)" << std::endl;
    const float curve_gain = m_ipc_handler.get_float("CURVE_SLOWDOWN_GAIN", FsmNavigator::DEFAULT_CURVE_SLOWDOWN_GAIN);
    if (!m_navigator.set_curve_slowdown_gain(curve_gain)) {
        std::cerr << "[FSM] CURVE_SLOWDOWN_GAIN invalide (plage : 0 a 0,80)" << std::endl;
        return false;
    }
    std::cout << "[FSM] Ralentissement en courbe : gain " << m_navigator.curve_slowdown_gain() << std::endl;
    for (const char* key : {"STRAIGHT_CRUISE_SPEED", "MIN_CURVE_SPEED", "REVERSE_SPEED",
                            "AVOID_DIAG_SPEED", "AVOID_RETURN_SPEED",
                            "MAX_POWER_PCT", "CURVE_SAFETY_FACTOR", "AVOID_TIME_1_S", "AVOID_DIAG_TIME_S",
                            "AVOID_TIME_2_S", "AVOID_PARALLEL_TIME_S", "AVOID_TIME_3_S", "AVOID_RETURN_TIME_S",
                            "AVOID_ANGLE_1_DEG", "AVOID_TURN_AWAY_DIST_M", "AVOID_DIAG_DIST_M",
                            "AVOID_ANGLE_2_DEG", "AVOID_TURN_OPPOSITE_DIST_M", "AVOID_PARALLEL_DIST_M",
                            "AVOID_ANGLE_3_DEG", "AVOID_TURN_TO_LINE_DIST_M"}) {
        if (m_ipc_handler.has_key(key)) {
            std::cerr << "[FSM] Cle obsolete ignoree : " << key
                      << " (voir la migration dans la documentation FSM)" << std::endl;
        }
    }
    std::cout << "[FSM] Vitesse commune : " << m_speed_mps << " m/s" << std::endl;
    m_line_kp               = m_ipc_handler.get_float("LINE_KP", m_line_kp);
    m_line_kd               = m_ipc_handler.get_float("LINE_KD", m_line_kd);
    m_obstacle_stop_dist_cm = m_ipc_handler.get_float("OBSTACLE_STOP_DIST_CM", m_obstacle_stop_dist_cm);
    m_avoid_side            = m_ipc_handler.get_float("AVOID_SIDE", m_avoid_side);
    apply_avoid_side_env(m_avoid_side);
    // Reglages de l'evitement (12 etapes) : chaque cle AVOID_* est lue dans fsm.conf et bornee
    for (const auto& field : AvoidanceSettings::fields()) {
        m_avoid.set(field.key, m_ipc_handler.get_float(field.key, m_avoid.get(field.key)));
    }
    const float post_reverse_wait = m_ipc_handler.get_float("AVOID_POST_REVERSE_WAIT_S", m_avoid.post_reverse_wait_s);
    if (!AvoidanceSettings::valid_post_reverse_wait(post_reverse_wait)) {
        std::cerr << "[FSM] AVOID_POST_REVERSE_WAIT_S invalide (plage : 0 a 5 s)" << std::endl;
        return false;
    }
    m_avoid.post_reverse_wait_s = post_reverse_wait;
    std::cout << "[FSM] Pause apres le recul : " << m_avoid.post_reverse_wait_s << " s" << std::endl;
    m_navigator.set_avoidance(m_avoid);
    // Approche d'un obstacle : ralentissement, marge avant l'evitement, attente apres l'arret (cles OBSTACLE_*)
    for (const auto& field : ObstacleTuning::fields()) {
        m_obstacle_tuning.set(field.key, m_ipc_handler.get_float(field.key, m_obstacle_tuning.get(field.key)));
    }
    m_navigator.set_obstacle_tuning(m_obstacle_tuning);
    std::cout << "[FSM] Obstacle : ralentit a " << m_obstacle_tuning.slowdown_dist_cm << " cm, s'arrete a " << m_obstacle_stop_dist_cm
              << " cm, evite si encore a +" << m_obstacle_tuning.avoid_margin_cm << " cm apres " << m_obstacle_tuning.stop_wait_s
              << " s d'arret" << std::endl;
    std::cout << "[FSM] Contournement des obstacles par la " << (m_avoid_side < 0.0f ? "GAUCHE" : "DROITE") << std::endl;
    m_hz = std::clamp(static_cast<int>(m_ipc_handler.get_float("HZ", static_cast<float>(m_hz))), 10, 10000);

    const float darkness_threshold = std::clamp(
        m_ipc_handler.get_float("LINE_DARKNESS_THRESHOLD", PolynomialLineTracker::DEFAULT_DARKNESS_THRESHOLD),
        PolynomialLineTracker::MIN_DARKNESS_THRESHOLD,
        PolynomialLineTracker::MAX_DARKNESS_THRESHOLD);
    m_navigator.set_line_darkness_threshold(darkness_threshold);
    m_shm_bridge.set_darkness_threshold(darkness_threshold);

    m_navigator.init(m_line_kp, m_line_kd, m_speed_mps);

    if (!m_shm_bridge.init(shared::fsm::MachineStates::Init)) {
        std::cerr << "[FSM] Failed to initialize SHM bridge!" << std::endl;
        return false;
    }

    transition_to(shared::fsm::MachineStates::Init);
    m_running.store(true);
    return true;
}

void FSM::run() {
    auto next_deadline = std::chrono::steady_clock::now();
    uint64_t loop_count = 0;

    std::cout << "[FSM] Navigation & Avoidance loop started at " << m_hz << " Hz." << std::endl;

    while (m_running.load(std::memory_order_relaxed)) {
        // 1. Process non-blocking IPC commands (/tmp/fsm.sock)
        m_ipc_handler.process_pending_commands();

        const auto period = std::chrono::nanoseconds(1000000000LL / m_hz);
        const float dt = std::chrono::duration<float>(period).count();
        const int max_watchdog_cycles = (m_hz * 250) / 1000;
        next_deadline += period;

        // 2. Read sensors from SHM
        float current_dist_cm = 100.0f;
        uint8_t line_sensors[5] = {0, 0, 0, 0, 0};
        float line_darkness[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        bool shm_emergency = false;
        bool sensors_alive = true;
        m_shm_bridge.read_sensors(current_dist_cm, line_sensors, line_darkness, shm_emergency, sensors_alive);

        // 4. Watchdog: lost sensors heartbeat
        const bool is_active_nav_state = (
            m_current_state != shared::fsm::MachineStates::Init &&
            m_current_state != shared::fsm::MachineStates::Unarmed &&
            m_current_state != shared::fsm::MachineStates::Armed &&
            m_current_state != shared::fsm::MachineStates::Stopped &&
            m_current_state != shared::fsm::MachineStates::Abort &&
            m_current_state != shared::fsm::MachineStates::Failure
        );

        if (is_active_nav_state) {
            if (m_shm_bridge.check_watchdog(max_watchdog_cycles)) {
                if (m_current_state != shared::fsm::MachineStates::Failure) {
                    std::cerr << "[FSM] Watchdog: Sensor heartbeat timeout (250ms) -> Failure" << std::endl;
                    transition_to(shared::fsm::MachineStates::Failure);
                }
            }
        } else {
            m_shm_bridge.reset_watchdog();
        }

        if (shm_emergency && m_current_state != shared::fsm::MachineStates::Failure) {
            transition_to(shared::fsm::MachineStates::Failure);
        }

        // 5. Navigation & State Machine Step
        bool start_triggered = m_event_pipe.check_start_trigger();

        FsmNavOutput nav_out = m_navigator.step(m_current_state, dt, current_dist_cm, line_darkness,
                                                start_triggered, m_avoid_side, m_obstacle_stop_dist_cm);

        if (nav_out.state_changed) {
            transition_to(nav_out.next_state);
        }

        // 6. Smooth velocity profiling & power computation
        const float bounded_velocity = m_navigator.compute_bounded_velocity(nav_out.desired_velocity, dt,
                                                                            nav_out.desired_steering);
        float motor_power_pct = FsmNavigator::compute_motor_power(bounded_velocity);
        // Coupure immediate seulement en urgence/echec. En Stopped (arrivee, pause), la vitesse suit le profil de freinage
        // (acceleration maximale) jusqu'a zero : une coupure brusque a pleine vitesse fait tomber la bille.
        if (FsmNavigator::must_cut_power(m_current_state, nav_out.req_emergency)) {
            motor_power_pct = 0.0f;
        }

        // 7. Publish targets to SHM
        m_shm_bridge.publish_control_commands(motor_power_pct, nav_out.desired_steering,
                                              nav_out.req_emergency, m_current_state, 0.0f, get_current_config());

        // 8. 1 Hz periodic log
        loop_count++;
        if (loop_count % m_hz == 0) {
            std::cout << "[FSM " << m_hz << "Hz] State: " << static_cast<int>(m_current_state)
                      << " | Vel: " << bounded_velocity << " m/s (" << motor_power_pct << "%)"
                      << " | Steer: " << nav_out.desired_steering << " deg | Dist: " << current_dist_cm << " cm" << std::endl;
        }

        // 9. Deterministic anti-drift deadline pacing
        auto now = std::chrono::steady_clock::now();
        if (now < next_deadline) {
            std::this_thread::sleep_until(next_deadline);
        } else {
            next_deadline = now;
        }
    }

    m_shm_bridge.emergency_stop_shm();
    std::cout << "[FSM] Service loop terminated." << std::endl;
}

void FSM::stop() {
    if (m_running.load()) {
        std::cout << "[FSM] Stopping service..." << std::endl;
        m_running.store(false);
        m_shm_bridge.emergency_stop_shm();
    }
}

bool FSM::apply_config_key(const std::string& key, float value) {
    if (key == "LINE_KP") {
        m_line_kp = value;
        m_ipc_handler.set_float("LINE_KP", value);
        update_controllers();
        return true;
    }
    if (key == "LINE_KD") {
        m_line_kd = value;
        m_ipc_handler.set_float("LINE_KD", value);
        update_controllers();
        return true;
    }
    if (key == "SPEED_MPS") {
        if (!FsmNavigator::is_valid_speed(value)) return false;
        m_speed_mps = value;
        m_ipc_handler.set_float("SPEED_MPS", value);
        update_controllers();
        return true;
    }
    if (key == "MAX_ACCELERATION") {
        if (!FsmNavigator::is_valid_acceleration(value) || !m_ipc_handler.set_float(key, value)) return false;
        return m_navigator.set_max_acceleration(value);
    }
    if (key == "FINISH_STOP_DIST_M") {
        if (!FsmNavigator::is_valid_finish_stop_dist(value) || !m_ipc_handler.set_float(key, value)) return false;
        return m_navigator.set_finish_stop_dist(value);
    }
    if (key == "FINISH_MIN_SENSORS") {
        if (!FsmNavigator::is_valid_finish_min_sensors(value) || !m_ipc_handler.set_float(key, value)) return false;
        return m_navigator.set_finish_min_sensors(value);
    }
    if (key == "CURVE_SLOWDOWN_GAIN") {
        if (!FsmNavigator::is_valid_curve_slowdown_gain(value) || !m_ipc_handler.set_float(key, value)) return false;
        return m_navigator.set_curve_slowdown_gain(value);
    }
    if (key == "OBSTACLE_STOP_DIST_CM") {
        m_obstacle_stop_dist_cm = std::max(value, 2.0f);
        m_ipc_handler.set_float("OBSTACLE_STOP_DIST_CM", m_obstacle_stop_dist_cm);
        return true;
    }
    if (key == "AVOID_SIDE") {
        m_avoid_side = (value < 0.0f) ? -1.0f : 1.0f;
        m_ipc_handler.set_float("AVOID_SIDE", m_avoid_side);
        return true;
    }
    if (m_obstacle_tuning.set(key, value)) {   // OBSTACLE_SLOWDOWN_DIST_CM, OBSTACLE_AVOID_MARGIN_CM, OBSTACLE_STOP_WAIT_S
        m_ipc_handler.set_float(key, m_obstacle_tuning.get(key));
        m_navigator.set_obstacle_tuning(m_obstacle_tuning);
        return true;
    }
    if (key == "AVOID_POST_REVERSE_WAIT_S") {
        if (!AvoidanceSettings::valid_post_reverse_wait(value) || !m_ipc_handler.set_float(key, value)) return false;
        m_avoid.post_reverse_wait_s = value;
        m_navigator.set_avoidance(m_avoid);
        return true;
    }
    if (m_avoid.set(key, value)) {   // AVOID_* de l'evitement (12 etapes) : borne puis memorise dans fsm.conf
        m_ipc_handler.set_float(key, m_avoid.get(key));
        m_navigator.set_avoidance(m_avoid);
        return true;
    }
    if (key == "LINE_DARKNESS_THRESHOLD") {
        const float clamped = std::clamp(value,
                                         PolynomialLineTracker::MIN_DARKNESS_THRESHOLD,
                                         PolynomialLineTracker::MAX_DARKNESS_THRESHOLD);
        m_navigator.set_line_darkness_threshold(clamped);
        m_shm_bridge.set_darkness_threshold(clamped);
        m_ipc_handler.set_float("LINE_DARKNESS_THRESHOLD", clamped);
        return true;
    }
    if (key == "HZ") {
        m_hz = std::clamp(static_cast<int>(value), 10, 10000);
        m_ipc_handler.set_float("HZ", static_cast<float>(m_hz));
        return true;
    }
    return false;
}

shared::fsm::FSMConfig FSM::get_current_config() const {
    shared::fsm::FSMConfig cfg{};
    cfg.hz = static_cast<float>(m_hz);
    cfg.max_acceleration = m_navigator.max_acceleration();
    cfg.straight_cruise_speed = m_speed_mps;
    cfg.max_power_pct = FsmNavigator::compute_motor_power(m_speed_mps);
    cfg.min_curve_speed = 0.0f;
    cfg.curve_safety_factor = 0.8f;
    cfg.line_kp = m_line_kp;
    cfg.line_kd = m_line_kd;
    cfg.obstacle_stop_dist_cm = m_obstacle_stop_dist_cm;
    cfg.reverse_speed = m_speed_mps;
    cfg.avoid_side = m_avoid_side;

    cfg.avoidance.reverse_dist_m = m_avoid.reverse_dist_m;
    cfg.avoidance.angle_1_deg = m_avoid.out_angle_deg;
    cfg.avoidance.time_1_s = m_avoid.out_dist_m / m_speed_mps;
    cfg.avoidance.diag_time_s = 0.0f;
    cfg.avoidance.diag_speed = m_speed_mps;
    cfg.avoidance.angle_2_deg = m_avoid.sweep_angle_deg;
    cfg.avoidance.time_2_s = m_avoid.sweep_dist_m / m_speed_mps;
    cfg.avoidance.parallel_time_s = 0.0f;
    cfg.avoidance.angle_3_deg = 0.0f;
    cfg.avoidance.time_3_s = 0.0f;
    cfg.avoidance.return_time_s = m_avoid.return_dist_m / m_speed_mps;
    cfg.avoidance.return_speed = m_speed_mps;

    return cfg;
}

} // namespace services
