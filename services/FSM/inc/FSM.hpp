#pragma once

#include <atomic>
#include <string>
#include "fsm/machine_component.hpp"
#include "control/picar_constants.hpp"
#include "FsmNavigator.hpp"
#include "FsmEventPipe.hpp"
#include "FsmIpcHandler.hpp"
#include "FsmShmBridge.hpp"

namespace services {

class FSM {
public:
    explicit FSM(int hz = 100);
    ~FSM();

    bool init();
    void run();
    void stop();

    bool is_running() const { return m_running.load(); }
    shared::fsm::MachineStates get_current_state() const { return m_current_state; }
    void set_state(shared::fsm::MachineStates state) { transition_to(state); }

private:
    void transition_to(shared::fsm::MachineStates new_state);

    std::atomic<bool> m_running{false};
    int m_hz{100};
    shared::fsm::MachineStates m_current_state{shared::fsm::MachineStates::Init};

    // Kinematic & control parameters
    float m_speed_mps{FsmNavigator::DEFAULT_SPEED_MPS};
    float m_line_kp{picar::constants::DEFAULT_LINE_KP};
    float m_line_kd{picar::constants::DEFAULT_LINE_KD};
    float m_obstacle_stop_dist_cm{picar::constants::DEFAULT_OBSTACLE_STOP_DIST_CM};
    float m_avoid_side{1.0f};
    AvoidanceSettings m_avoid;   // reglages de l'evitement d'obstacle : angles et distances des 12 etapes (cles AVOID_*)
    ObstacleTuning m_obstacle_tuning;   // approche d'un obstacle : distance de ralentissement, marge, attente (cles OBSTACLE_*)

    FsmNavigator m_navigator;
    FsmEventPipe m_event_pipe;
    FsmIpcHandler m_ipc_handler;
    FsmShmBridge m_shm_bridge;

    bool apply_config_key(const std::string& key, float value);
    void update_controllers();
    shared::fsm::FSMConfig get_current_config() const;
};

} // namespace services
