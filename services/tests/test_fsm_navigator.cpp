// Tests du ralentissement a l'approche d'un obstacle (FsmNavigator::limit_approach_speed).
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

#include "FsmNavigator.hpp"

using services::FsmNavigator;

static bool near(float a, float b, float eps = 1e-4f) { return std::fabs(a - b) < eps; }

static float approach_limit(float distance) {
    const float a = FsmNavigator::CUP_ACCEL_LIMIT;
    const float reaction = a * 0.02f;
    return std::sqrt(reaction * reaction + 2.0f * a * distance) - reaction;
}

int main() {
    FsmNavigator nav;
    // kp, kd et vitesse commune (m/s)
    nav.init(0.75f, 0.2f, 0.45f);

    const float stop_cm = 20.0f;
    const float cruise = 0.45f;

    // Loin de l'obstacle (>= 45 cm) : la consigne n'est pas modifiee
    assert(near(nav.limit_approach_speed(cruise, 100.0f, stop_cm), cruise));
    assert(near(nav.limit_approach_speed(cruise, 45.0f, stop_cm), cruise));

    // Dans la zone de ralentissement : la vitesse tient compte du pas de reaction
    // (consigne 1,0 m/s : superieure a la limite, c'est donc la limite qui s'applique)
    const float v35 = nav.limit_approach_speed(1.0f, 35.0f, stop_cm);
    assert(near(v35, approach_limit(0.15f)));

    // Plus on est pres, plus la vitesse autorisee diminue
    const float v25 = nav.limit_approach_speed(1.0f, 25.0f, stop_cm);
    assert(v25 < v35);
    assert(near(v25, approach_limit(0.05f)));

    // A 25 cm, la croisiere (0,45 m/s) depasse la limite (~0,27 m/s) : elle est bien reduite
    assert(nav.limit_approach_speed(cruise, 25.0f, stop_cm) < cruise);

    // A la distance d'arret (ou en dessous) : vitesse nulle
    assert(near(nav.limit_approach_speed(cruise, 20.0f, stop_cm), 0.0f));
    assert(near(nav.limit_approach_speed(cruise, 10.0f, stop_cm), 0.0f));

    // Une consigne deja plus lente que la limite n'est jamais augmentee
    assert(near(nav.limit_approach_speed(0.05f, 35.0f, stop_cm), 0.05f));

    // A vitesse egale, la rampe douce anticipe davantage l'arret.
    {
        constexpr float dt = 0.02f;
        constexpr float speed = 0.32f;
        FsmNavigator braking;
        braking.init(0.58f, 0.035f, speed);
        assert(near(braking.max_acceleration(), 0.735f));
        for (int i = 0; i < 100; ++i) braking.compute_bounded_velocity(speed, dt);
        assert(near(braking.get_current_speed(), speed));
        const float nominal = braking.limit_approach_speed(speed, 31.0f, 20.0f);
        assert(braking.set_max_acceleration(0.40f));
        assert(near(braking.get_current_speed(), speed));
        assert(nominal == speed);
        assert(braking.limit_approach_speed(speed, 31.0f, 20.0f) < nominal);
        assert(!braking.set_max_acceleration(0.736f));
        assert(!braking.set_max_acceleration(std::numeric_limits<float>::quiet_NaN()));
        assert(near(braking.max_acceleration(), 0.40f));
        assert(near(braking.compute_bounded_velocity(0.0f, dt), speed - 0.40f * dt));
        assert(braking.set_max_acceleration(FsmNavigator::MIN_ACCELERATION));
        assert(braking.limit_approach_speed(speed, 46.0f, 20.0f) < speed);
    }

    // Le segment progresse sur la distance signee et la vitesse de chaque phase vient du meme reglage.
    {
        using services::AvoidanceSettings;
        using services::ObstacleAvoidance;
        using Result = ObstacleAvoidance::DeviationResult;
        constexpr float dt = 0.02f;
        const float no_line[5] = {};
        const float line[5] = {0, 0, 1, 0, 0};
        const int steps[] = {1, 2, 3, 4};
        const float angles[] = {0, 45, -25, 0};
        AvoidanceSettings cfg;
        cfg.post_reverse_wait_s = 0.0f;
        const float distances[] = {cfg.reverse_dist_m, cfg.out_dist_m, cfg.sweep_dist_m};

        for (float speed : {0.16f, 0.24f}) {
            ObstacleAvoidance avoid;
            avoid.set_settings(cfg);
            avoid.reset(0.0f);
            float steer = 0.0f;
            float target = 0.0f;
            for (int seg = 0; seg < 3; ++seg) {
                const float direction = seg == 0 ? -1.0f : 1.0f;
                // Plus que la distance du segment, mais dans le mauvais sens.
                for (int n = 0; n < 100; ++n) {
                    assert(avoid.update(1.0f, dt, no_line, -direction * speed, speed, steer, target) == Result::Running);
                    assert(avoid.get_step() == steps[seg]);
                    assert(near(steer, angles[seg]) && near(target, direction * speed));
                }
                int cycles = 0;
                do {
                    assert(avoid.update(1.0f, dt, no_line, direction * speed, speed, steer, target) == Result::Running);
                    ++cycles;
                } while (avoid.get_step() == steps[seg] && target != 0.0f && cycles < 1000);
                if (seg == 0) {
                    assert(near(target, 0.0f) && near(steer, 0.0f));
                    assert(avoid.update(1.0f, dt, no_line, 0.0f, speed, steer, target) == Result::Running);
                }
                assert(avoid.get_step() == steps[seg + 1]);
                const float distance = cycles * dt * speed;
                assert(distance + 1e-5f >= distances[seg]);
                assert(distance <= distances[seg] + dt * speed + 1e-5f);
            }
            assert(near(steer, 0.0f) && near(target, speed));
            assert(avoid.update(1.0f, dt, line, speed, speed, steer, target) == Result::LineFound);
            assert(near(target, 0.0f));
            Result exhausted = Result::Running;
            for (int n = 0; n < 300 && exhausted == Result::Running; ++n) {
                exhausted = avoid.update(1.0f, dt, no_line, speed, speed, steer, target);
            }
            assert(exhausted == Result::SearchLine && near(target, 0.0f));
        }

        ObstacleAvoidance stalled;
        stalled.reset(0.0f);
        float steer = 0.0f;
        float target = 0.0f;
        Result result = Result::Running;
        for (int n = 0; n < 2300 && result == Result::Running; ++n) {
            result = stalled.update(-1.0f, dt, no_line, 0.0f, 0.16f, steer, target);
        }
        assert(stalled.get_step() == 1 && result == Result::SearchLine && near(target, 0.0f));

        AvoidanceSettings tunable;
        assert(tunable.set("AVOID_SWEEP_DIST_M", 0.65f));
        assert(near(tunable.sweep_dist_m, 0.65f));
        assert(tunable.set("AVOID_OUT_ANGLE_DEG", 35.0f));
        assert(near(tunable.out_angle_deg, 35.0f));
        assert(!tunable.set("AVOID_PARALLEL_DIST_M", 0.25f));
        assert(!tunable.set("AVOID_DIAG_SPEED", 0.30f));
        assert(!tunable.set("AVOID_RETURN_SPEED", 0.30f));
    }

    // La pause démarre au premier zéro, et une mise à jour ne touche que la manœuvre suivante.
    {
        using services::AvoidanceSettings;
        using services::ObstacleAvoidance;
        using Result = ObstacleAvoidance::DeviationResult;
        assert(near(AvoidanceSettings{}.post_reverse_wait_s, 0.20f));
        assert(AvoidanceSettings::valid_post_reverse_wait(0.0f));
        assert(AvoidanceSettings::valid_post_reverse_wait(5.0f));
        assert(!AvoidanceSettings::valid_post_reverse_wait(-0.01f));
        assert(!AvoidanceSettings::valid_post_reverse_wait(5.01f));
        assert(!AvoidanceSettings::valid_post_reverse_wait(std::numeric_limits<float>::quiet_NaN()));

        constexpr float dt = 0.02f;
        constexpr float speed = 0.24f;
        constexpr float reverse_trim = 3.0f;
        const float no_line[5] = {};
        ObstacleAvoidance avoid;
        AvoidanceSettings settings;
        settings.reverse_dist_m = 0.02f;
        settings.post_reverse_wait_s = 0.50f;
        avoid.set_settings(settings);
        avoid.reset(reverse_trim);
        float steer = 0.0f;
        float target = 0.0f;
        auto update = [&](float current_speed) {
            assert(avoid.update(1.0f, dt, no_line, current_speed, speed, steer, target) == Result::Running);
        };

        for (int n = 0; n < 15; ++n) update(-speed);
        assert(near(target, 0.0f) && near(steer, reverse_trim));

        settings.post_reverse_wait_s = 0.0f;
        avoid.set_settings(settings);
        for (int n = 0; n < 25; ++n) update(-0.05f);
        for (int n = 0; n < 25; ++n) {
            update(0.0f);
            assert(near(target, 0.0f) && near(steer, reverse_trim));
        }
        update(0.0f);
        assert(near(target, speed) && near(steer, 45.0f));

        avoid.reset(reverse_trim);
        for (int n = 0; n < 15; ++n) update(-speed);
        update(0.0f);
        assert(near(target, speed));

        // Une échéance globale interrompt la pause même si le robot reste à zéro.
        settings.post_reverse_wait_s = 0.5f;
        avoid.set_settings(settings);
        avoid.reset(reverse_trim);
        assert(avoid.update(1.0f, 44.9f, no_line, -speed, speed, steer, target) == Result::Running);
        assert(avoid.update(1.0f, 0.55f, no_line, 0.0f, speed, steer, target) == Result::Running);
        assert(avoid.update(1.0f, 0.10f, no_line, 0.0f, speed, steer, target) == Result::SearchLine);
        assert(near(target, 0.0f));

        // L'arrêt d'urgence prime sur la sous-phase de pause.
        using shared::fsm::MachineStates;
        FsmNavigator nav_with_pause;
        nav_with_pause.init(0.58f, 0.035f, speed);
        nav_with_pause.set_avoidance(settings);
        for (int n = 0; n < 15; ++n) {
            const auto motion = nav_with_pause.step(MachineStates::RightDeviation, dt, 100.0f, no_line, false, 1.0f, 20.0f);
            nav_with_pause.compute_bounded_velocity(motion.desired_velocity, dt, motion.desired_steering);
        }
        const auto abort = nav_with_pause.step(MachineStates::Abort, dt, 100.0f, no_line, false, 1.0f, 20.0f);
        assert(abort.req_emergency && near(abort.desired_velocity, 0.0f));
        assert(FsmNavigator::must_cut_power(MachineStates::Abort, abort.req_emergency));
    }

    // --- Evitement en arc en S : recul optionnel (0 m), marge aveugle en debut d'arc, detection continue en SweepBack ---
    {
        using services::AvoidanceSettings;
        using services::ObstacleAvoidance;
        using Result = ObstacleAvoidance::DeviationResult;
        using shared::fsm::MachineStates;
        constexpr float dt = 0.02f;
        constexpr float speed = 0.24f;
        const float no_line[5] = {};
        const float line[5] = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f};

        // 1. Recul = 0 m : saute Reverse et PostReverseWait et demarre directement a l'etape 2 (TurnOut)
        {
            AvoidanceSettings no_rev;
            no_rev.reverse_dist_m = 0.0f;
            no_rev.post_reverse_wait_s = 1.0f;
            ObstacleAvoidance avoid;
            avoid.set_settings(no_rev);
            avoid.reset(0.0f);
            float steer = 0.0f;
            float target = 0.0f;
            assert(avoid.get_step() == 2);
            assert(avoid.update(1.0f, dt, line, speed, speed, steer, target) == Result::Running);
            assert(avoid.get_step() == 2 && near(steer, 45.0f) && near(target, speed));
        }

        // 2. Aucun faux positif en Reverse, TurnOut, ni dans les 35 % initiaux de SweepBack ; LineFound immediat ensuite
        AvoidanceSettings cfg;
        cfg.post_reverse_wait_s = 0.0f;
        cfg.reverse_dist_m = 0.02f;
        cfg.out_dist_m = 0.04f;
        cfg.sweep_angle_deg = 25.0f;
        cfg.sweep_dist_m = 0.40f;   // 35 % = 0.14 m (~29 cycles a 0.24 m/s * 0.02 s = 0.0048 m/cycle)
        cfg.return_dist_m = 0.20f;

        ObstacleAvoidance avoid;
        avoid.set_settings(cfg);
        avoid.reset(0.0f);
        float steer = 0.0f;
        float target = 0.0f;
        int cycles = 0;
        while (avoid.get_step() != 3 && cycles < 500) {
            const float current_v = (avoid.get_step() == 1 && near(target, 0.0f) && cycles > 0)
                                        ? 0.0f
                                        : (avoid.get_step() == 1 ? -speed : speed);
            assert(avoid.update(1.0f, dt, line, current_v, speed, steer, target) == Result::Running);
            ++cycles;
        }
        assert(avoid.get_step() == 3);
        // Premiers cycles de SweepBack (< 35 % de 0.40 m) : meme avec la ligne sous les capteurs, reste Running
        for (int i = 0; i < 10; ++i) {
            assert(avoid.update(1.0f, dt, line, speed, speed, steer, target) == Result::Running);
            assert(avoid.get_step() == 3 && near(steer, -25.0f) && near(target, speed));
        }
        // Une fois >= 35 % de SweepBack atteint, la detection s'active et retourne LineFound
        Result sweep_res = Result::Running;
        int sweep_ticks = 10;
        while (sweep_res == Result::Running && sweep_ticks < 60) {
            sweep_res = avoid.update(1.0f, dt, line, speed, speed, steer, target);
            ++sweep_ticks;
        }
        assert(sweep_res == Result::LineFound && avoid.get_step() == 3 && near(target, 0.0f));
        // Verification que la detection a eu lieu vers 35 % (~29-31 ticks), bien avant la fin de l'arc (~83 ticks)
        assert(sweep_ticks >= 25 && sweep_ticks <= 35);

        // 3. Integration FsmNavigator : la detection sur l'arc SweepBack ramene en LineFollowingForward (gauche et droite)
        for (MachineStates dev_state : {MachineStates::RightDeviation, MachineStates::LeftDeviation}) {
            FsmNavigator nav_dev;
            nav_dev.init(0.58f, 0.035f, speed);
            nav_dev.set_avoidance(cfg);
            const float avoid_side = (dev_state == MachineStates::RightDeviation) ? 1.0f : -1.0f;

            services::ObstacleTuning tuning;
            tuning.stop_wait_s = 0.0f;
            nav_dev.set_obstacle_tuning(tuning);
            const auto enter = nav_dev.step(MachineStates::Stopped, dt, 10.0f, no_line, false, avoid_side, 20.0f);
            assert(enter.state_changed && enter.next_state == dev_state);

            // Avance jusqu'a l'arc de retour (SweepBack) puis au-dela des 35 % aveugles
            bool in_sweep = false;
            int sweep_progress = 0;
            for (int tick = 0; tick < 600 && sweep_progress < 45; ++tick) {
                const auto out = nav_dev.step(dev_state, dt, 100.0f, no_line, false, avoid_side, 20.0f);
                assert(!out.state_changed);
                nav_dev.compute_bounded_velocity(out.desired_velocity, dt, out.desired_steering);
                if (near(out.desired_steering, -avoid_side * cfg.sweep_angle_deg)) {
                    in_sweep = true;
                    ++sweep_progress;
                }
            }
            assert(in_sweep && sweep_progress >= 45);

            // Ligne detectee en plein arc SweepBack -> transition directe vers LineFollowingForward
            const auto found = nav_dev.step(dev_state, dt, 100.0f, line, false, avoid_side, 20.0f);
            assert(found.state_changed && found.next_state == MachineStates::LineFollowingForward);
            assert(!found.req_emergency);
        }
        std::cout << "[test_fsm_navigator] evitement arc en S (4 etapes): OK" << std::endl;
    }

    // --- Arret final en T : nombre de capteurs configurables (FINISH_MIN_SENSORS, 2 a 5) ---
    {
        using shared::fsm::MachineStates;
        constexpr float dt = 0.02f;
        const float three_dark[5] = {0.0f, 1.0f, 1.0f, 1.0f, 0.0f};
        const float four_dark[5]  = {1.0f, 1.0f, 1.0f, 1.0f, 0.0f};
        const float five_dark[5]  = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f};

        FsmNavigator nav_finish;
        nav_finish.init(0.58f, 0.035f, 0.24f);
        assert(nav_finish.finish_min_sensors() == 4);

        // Validation des bornes et entiers
        assert(!FsmNavigator::is_valid_finish_min_sensors(1.0f));
        assert(!FsmNavigator::is_valid_finish_min_sensors(6.0f));
        assert(!FsmNavigator::is_valid_finish_min_sensors(3.5f));
        assert(!FsmNavigator::is_valid_finish_min_sensors(std::numeric_limits<float>::quiet_NaN()));
        assert(!nav_finish.set_finish_min_sensors(1.0f) && nav_finish.finish_min_sensors() == 4);

        // Par defaut (4) : 3 capteurs ne declenchent pas, 4 capteurs declenchent Stopped
        assert(!nav_finish.step(MachineStates::LineFollowingForward, dt, 100.0f, three_dark, false, 1.0f, 20.0f).state_changed);
        const auto stop4 = nav_finish.step(MachineStates::LineFollowingForward, dt, 100.0f, four_dark, false, 1.0f, 20.0f);
        assert(stop4.state_changed && stop4.next_state == MachineStates::Stopped);

        // Avec 5 capteurs requis : 4 capteurs a 1.0 ne declenchent PAS (meme via la somme total), 5 capteurs declenchent
        nav_finish.reset_controllers();
        assert(nav_finish.set_finish_min_sensors(5.0f) && nav_finish.finish_min_sensors() == 5);
        assert(!nav_finish.step(MachineStates::LineFollowingForward, dt, 100.0f, four_dark, false, 1.0f, 20.0f).state_changed);
        const auto stop5 = nav_finish.step(MachineStates::LineFollowingForward, dt, 100.0f, five_dark, false, 1.0f, 20.0f);
        assert(stop5.state_changed && stop5.next_state == MachineStates::Stopped);

        // Avec 3 capteurs requis : 3 capteurs declenchent
        nav_finish.reset_controllers();
        assert(nav_finish.set_finish_min_sensors(3.0f) && nav_finish.finish_min_sensors() == 3);
        const auto stop3 = nav_finish.step(MachineStates::LineFollowingForward, dt, 100.0f, three_dark, false, 1.0f, 20.0f);
        assert(stop3.state_changed && stop3.next_state == MachineStates::Stopped);

        std::cout << "[test_fsm_navigator] FINISH_MIN_SENSORS (2 a 5): OK" << std::endl;
    }

    // --- Arret : coupure brutale seulement en urgence ; a l'arrivee (Stopped) la puissance descend progressivement ---
    {
        using shared::fsm::MachineStates;
        assert(!FsmNavigator::must_cut_power(MachineStates::Stopped, false));            // arrivee / pause : freinage progressif
        assert(!FsmNavigator::must_cut_power(MachineStates::LineFollowingForward, false));
        assert(!FsmNavigator::must_cut_power(MachineStates::Armed, false));
        assert(FsmNavigator::must_cut_power(MachineStates::Failure, false));             // echec : coupure immediate
        assert(FsmNavigator::must_cut_power(MachineStates::Abort, false));               // arret d'urgence
        assert(FsmNavigator::must_cut_power(MachineStates::LineFollowingForward, true)); // urgence demandee par la navigation

        // Du plein regime a l'arret : la puissance ne baisse jamais de plus de ~2,3 points par cycle de 20 ms
        FsmNavigator stopper;
        stopper.init(0.58f, 0.035f, 0.32f);
        float v = 0.0f;
        for (int i = 0; i < 100; ++i) v = stopper.compute_bounded_velocity(0.32f, 0.02f);    // monte a la croisiere
        assert(near(stopper.compute_motor_power(v), 50.0f));
        float prev_power = 50.0f;
        int steps_to_stop = 0;
        for (int i = 0; i < 200; ++i) {
            v = stopper.compute_bounded_velocity(0.0f, 0.02f);                               // consigne nulle : arrivee
            const float power = stopper.compute_motor_power(v);
            assert(prev_power - power <= 2.4f);                                              // jamais de chute brutale
            prev_power = power;
            if (power <= 0.0f && steps_to_stop == 0) steps_to_stop = i + 1;
        }
        assert(steps_to_stop >= 20 && steps_to_stop <= 24);                                  // ~0,43 s pour s'arreter depuis 0,32 m/s
        assert(near(prev_power, 0.0f));
    }

    // Calibration PWM fixe, vitesse valide et inversion par zero.
    {
        using shared::fsm::MachineStates;
        const float line[5] = {0, 0, 1, 0, 0};
        const float no_line[5] = {};
        assert(near(FsmNavigator::compute_motor_power(0.32f), 50.0f));
        assert(near(FsmNavigator::compute_motor_power(0.16f), 25.0f));
        assert(near(FsmNavigator::compute_motor_power(-0.16f), -25.0f));
        assert(near(FsmNavigator::compute_motor_power(1.0f), 100.0f));
        assert(FsmNavigator::is_valid_speed(0.16f));
        assert(!FsmNavigator::is_valid_speed(0.0f));
        assert(!FsmNavigator::is_valid_speed(0.50f));
        assert(!FsmNavigator::is_valid_speed(std::numeric_limits<float>::infinity()));
        assert(!FsmNavigator::is_valid_speed(std::numeric_limits<float>::quiet_NaN()));

        for (float speed : {0.16f, 0.24f}) {
            FsmNavigator navigator;
            navigator.init(0.58f, 0.035f, speed);
            assert(navigator.set_max_acceleration(0.40f));
            auto follow = navigator.step(MachineStates::LineFollowingForward, 0.02f, 100.0f, line, false, 1.0f, 20.0f);
            assert(near(follow.desired_velocity, speed));
            auto reverse = navigator.step(MachineStates::RightDeviation, 0.02f, 100.0f, no_line, false, 1.0f, 20.0f);
            assert(near(reverse.desired_velocity, -speed));
            for (int tick = 0; tick < 40; ++tick) navigator.compute_bounded_velocity(speed, 0.02f);
            assert(near(navigator.compute_motor_power(navigator.get_current_speed()), speed / 0.32f * 50.0f));
            bool reached_zero = false;
            for (int tick = 0; tick < 70; ++tick) {
                const float velocity = navigator.compute_bounded_velocity(-speed, 0.02f);
                if (velocity == 0.0f) reached_zero = true;
                if (velocity < 0.0f) assert(reached_zero);
            }
        }
    }

    // --- Approche d'un obstacle : distance de ralentissement, marge avant l'evitement, attente apres l'arret ---
    {
        using shared::fsm::MachineStates;
        using services::ObstacleTuning;

        // Valeurs par defaut = comportement d'avant (45 cm, +5 cm, 0,2 s)
        ObstacleTuning def;
        assert(near(def.slowdown_dist_cm, 45.0f) && near(def.avoid_margin_cm, 5.0f) && near(def.stop_wait_s, 0.2f));

        // set() borne, refuse les cles inconnues, get() relit
        ObstacleTuning t;
        assert(ObstacleTuning::fields().size() == 3);
        assert(t.set("OBSTACLE_SLOWDOWN_DIST_CM", 80.0f) && near(t.get("OBSTACLE_SLOWDOWN_DIST_CM"), 80.0f));
        assert(t.set("OBSTACLE_STOP_WAIT_S", -3.0f) && near(t.stop_wait_s, 0.0f));
        assert(t.set("OBSTACLE_AVOID_MARGIN_CM", 5000.0f) && near(t.avoid_margin_cm, 100.0f));
        assert(!t.set("OBSTACLE_INCONNUE", 1.0f));

        // Distance de ralentissement : a 70 cm, rien par defaut ; avec 80 cm, la vitesse est plafonnee (avec une periode de reaction)
        FsmNavigator n;
        n.init(0.75f, 0.2f, 0.45f);
        assert(near(n.limit_approach_speed(1.0f, 70.0f, 20.0f), 1.0f));
        ObstacleTuning far_slowdown;
        far_slowdown.slowdown_dist_cm = 80.0f;
        n.set_obstacle_tuning(far_slowdown);
        assert(near(n.limit_approach_speed(1.0f, 70.0f, 20.0f), approach_limit(0.50f)));

        // Apres l'arret (Stopped), l'obstacle a 28 cm : avec la marge par defaut (+5 = 25 cm) on reprend la ligne ;
        // avec une marge de 10 cm (30 cm) on evite, apres l'attente choisie (0,5 s = 25 pas de 20 ms)
        const float dark[5] = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
        auto first_change = [&](FsmNavigator& nav, MachineStates& next) {
            for (int i = 1; i <= 100; ++i) {
                auto out = nav.step(MachineStates::Stopped, 0.02f, 28.0f, dark, false, 1.0f, 20.0f);
                if (out.state_changed) { next = out.next_state; return i; }
            }
            return -1;
        };
        MachineStates next = MachineStates::Init;
        FsmNavigator keep_line;
        keep_line.init(0.75f, 0.2f, 0.45f);
        int steps = first_change(keep_line, next);
        assert(next == MachineStates::LineFollowingForward && steps >= 9 && steps <= 11);       // 0,2 s

        FsmNavigator avoid;
        avoid.init(0.75f, 0.2f, 0.45f);
        ObstacleTuning tuned;
        tuned.avoid_margin_cm = 10.0f;
        tuned.stop_wait_s = 0.5f;
        avoid.set_obstacle_tuning(tuned);
        steps = first_change(avoid, next);
        assert(next == MachineStates::RightDeviation && steps >= 24 && steps <= 26);            // 0,5 s
    }

    // --- Suivi de ligne : Loi polynomiale de degre 2 C1-continue par regions [Int1..Int5] ---
    {
        using services::PolynomialLineTracker;
        using services::LineRegion;
        using shared::fsm::MachineStates;

        // 1. Sommet de la parabole au centre (Int3, x = 0) avec offset
        {
            PolynomialLineTracker tracker(1.0f, 0.0f, 3.5f); // kp_scale=1, kd=0, offset=3.5 deg
            const float center_line[5] = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f}; // Int3 actif au centre
            auto res = tracker.update(center_line, 0.02f);
            assert(near(res.line_position, 0.0f, 1e-3f));
            assert(near(res.steer_degrees, 3.5f, 1e-3f)); // Sommet a 0 deg + offset
            assert(res.region == LineRegion::Central_Int3);
            assert(res.line_detected);
            assert(!res.is_finished);
        }

        // 2. Fluidite C1 et monotonicite stricte entre les 3 regions (0.00 -> 1.00 sans saut)
        {
            float prev = -0.001f;
            float prev_slope = -0.001f;
            for (int i = 0; i <= 100; ++i) {
                const float u = static_cast<float>(i) / 100.0f;
                const float angle = PolynomialLineTracker::eval_region_polynomial(u);
                assert(angle >= prev); // Strictement croissant
                if (i >= 2) {
                    const float slope = (angle - prev) / 0.01f;
                    // Pente continue et sans saut brutal a travers les frontieres 0.35 et 0.70
                    assert(slope >= prev_slope - 1e-3f);
                    assert(slope - prev_slope < 2.5f);
                    prev_slope = slope;
                }
                prev = angle;
            }
            // Douceur autour du centre (imperfections) et plafond strict a 25 deg aux extremites
            assert(PolynomialLineTracker::eval_region_polynomial(0.15f) < 0.6f);
            assert(near(PolynomialLineTracker::eval_region_polynomial(0.35f), 2.5f, 1e-2f));
            assert(PolynomialLineTracker::eval_region_polynomial(0.50f) > 4.5f &&
                   PolynomialLineTracker::eval_region_polynomial(0.50f) < 6.5f);
            assert(near(PolynomialLineTracker::eval_region_polynomial(0.70f), 12.0f, 1e-2f));
            assert(near(PolynomialLineTracker::eval_region_polynomial(1.00f), 25.0f, 1e-2f));
        }

        // 3. Symetrie a gauche (Int2 et Int1 negatifs) et classification par region
        {
            PolynomialLineTracker tracker(1.0f, 0.0f, 0.0f);
            const float pos_left_half[5] = {0.0f, 1.0f, 0.0f, 0.0f, 0.0f}; // Int2
            auto r_l = tracker.update(pos_left_half, 0.02f);
            assert(near(r_l.line_position, -0.5f, 1e-3f));
            assert(near(r_l.steer_degrees, -PolynomialLineTracker::eval_region_polynomial(0.5f), 1e-2f));
            assert(r_l.region == LineRegion::Inter_Int2_Int4);

            tracker.reset();
            const float pos_left_extreme[5] = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f}; // Int1
            auto r_le = tracker.update(pos_left_extreme, 0.02f);
            assert(near(r_le.line_position, -1.0f, 1e-3f));
            assert(near(r_le.steer_degrees, -25.0f, 1e-2f));
            assert(r_le.region == LineRegion::Extreme_Int1_Int5);
        }

        // 4. Detection de la barre d'arret en T (>= 4 capteurs noirs)
        {
            PolynomialLineTracker tracker(1.0f, 0.0f, 0.0f);
            const float t_stop[5] = {1.0f, 1.0f, 1.0f, 1.0f, 0.0f};
            auto r_stop = tracker.update(t_stop, 0.02f);
            assert(r_stop.is_finished);
        }

        // 5. Absence de marche discontinue au seuil de bruit dans shape_line_darkness
        {
            const float below[5] = {0.0f, 0.0f, 1.0f, 0.049f, 0.0f};
            const float just_above[5] = {0.0f, 0.0f, 1.0f, 0.055f, 0.0f};
            float s_below[5] = {0}, s_above[5] = {0};
            FsmNavigator::shape_line_darkness(below, s_below);
            FsmNavigator::shape_line_darkness(just_above, s_above);
            assert(near(s_below[3], 0.0f, 1e-4f));
            assert(s_above[3] > 0.0f && s_above[3] < 0.01f); // Continu, aucun saut de 22% !
        }

        // 6. Integration FsmNavigator a 50 Hz (LINE_KP nominal = 0.58) :
        //    doux sur imperfections (anti-wiggle), plafond a 25 deg, et escalade jusqu'a +-25 deg en perte de ligne
        {
            FsmNavigator nav;
            nav.init(0.58f, 0.035f, 0.32f);

            // Centre parfait -> ~0 deg
            const float dark_center[5] = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
            auto out_c = nav.step(MachineStates::LineFollowingForward, 0.02f, 100.0f, dark_center, false, 1.0f, 20.0f);
            assert(near(out_c.desired_steering, 0.0f, 0.1f));

            // Petite imperfection au centre (Int3=0.85, Int4=0.15) -> correction tres douce (< 1.5 deg)
            const float dark_imperfect[5] = {0.0f, 0.0f, 0.85f, 0.15f, 0.0f};
            auto out_imp = nav.step(MachineStates::LineFollowingForward, 0.02f, 100.0f, dark_imperfect, false, 1.0f, 20.0f);
            assert(out_imp.desired_steering > 0.0f && out_imp.desired_steering < 1.5f);

            // Basculement vers Int5 sur quelques cycles : plafond strict a 25 deg (sans depasser 25 deg)
            const float dark_extreme[5] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
            float steer_ext = 0.0f;
            for (int k = 0; k < 10; ++k) {
                auto out_ext = nav.step(MachineStates::LineFollowingForward, 0.02f, 100.0f, dark_extreme, false, 1.0f, 20.0f);
                assert(out_ext.desired_steering <= 25.0f + 1e-3f);
                steer_ext = out_ext.desired_steering;
            }
            assert(steer_ext >= 24.0f && steer_ext <= 25.0f + 1e-3f);

            // Perte de ligne apres deviation a droite -> escalade progressive depassant 15 deg jusqu'a +25 deg
            nav.reset_controllers();
            const float dark_right[5] = {0.0f, 0.0f, 0.4f, 0.7f, 0.0f};
            nav.step(MachineStates::LineFollowingForward, 0.02f, 100.0f, dark_right, false, 1.0f, 20.0f);

            const float no_line[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
            float prev_lost_steer = 0.0f;
            for (int k = 0; k < 25; ++k) {
                auto out_lost = nav.step(MachineStates::LineFollowingForward, 0.02f, 100.0f, no_line, false, 1.0f, 20.0f);
                assert(out_lost.desired_velocity > 0.0f && out_lost.desired_velocity <= 0.32f);
                assert(out_lost.desired_steering >= prev_lost_steer); // Escalade monotone croissante !
                assert(out_lost.desired_steering <= 25.0f + 1e-3f);
                prev_lost_steer = out_lost.desired_steering;
            }
            assert(prev_lost_steer > 15.0f); // Jamais bride a 15 deg
            assert(near(prev_lost_steer, 25.0f, 1e-2f)); // Plafond doux a 25 deg

            // Reacquisition fluide a gauche sans claquement brutal
            const float dark_left[5] = {0.0f, 1.0f, 0.0f, 0.0f, 0.0f};
            float steer_reacq = 0.0f;
            for (int k = 0; k < 5; ++k) {
                auto out_reacq = nav.step(MachineStates::LineFollowingForward, 0.02f, 100.0f, dark_left, false, 1.0f, 20.0f);
                steer_reacq = out_reacq.desired_steering;
            }
            assert(steer_reacq < -3.0f && steer_reacq >= -25.0f);
        }
    }

    // --- Freinage reglable a l'arrivee sur le T final (FINISH_STOP_DIST_M) ---
    {
        using shared::fsm::MachineStates;
        constexpr float dt = 0.02f;
        const float t_bar[5] = {1, 1, 1, 1, 1};

        // Validation de la distance
        assert(FsmNavigator::is_valid_finish_stop_dist(0.03f));
        assert(FsmNavigator::is_valid_finish_stop_dist(0.60f));
        assert(!FsmNavigator::is_valid_finish_stop_dist(0.029f));
        assert(!FsmNavigator::is_valid_finish_stop_dist(0.61f));
        assert(!FsmNavigator::is_valid_finish_stop_dist(-0.2f));
        assert(!FsmNavigator::is_valid_finish_stop_dist(std::numeric_limits<float>::quiet_NaN()));
        assert(!FsmNavigator::is_valid_finish_stop_dist(std::numeric_limits<float>::infinity()));
        {
            FsmNavigator n;
            assert(near(n.finish_stop_dist(), FsmNavigator::DEFAULT_FINISH_STOP_DIST_M));
            assert(!n.set_finish_stop_dist(0.9f) && near(n.finish_stop_dist(), 0.20f));
            assert(n.set_finish_stop_dist(0.35f) && near(n.finish_stop_dist(), 0.35f));
        }

        // Rouler a speed, voir le T, puis freiner jusqu'a l'arret. Retourne la distance estimee parcourue.
        struct Arrival { float decel; float distance; float rearm_after_stop_s; };
        auto run_arrival = [&](float speed, float accel, float stop_dist) {
            FsmNavigator n;
            n.init(0.58f, 0.035f, speed);
            assert(n.set_max_acceleration(accel));
            assert(n.set_finish_stop_dist(stop_dist));
            for (int i = 0; i < 200; ++i) n.compute_bounded_velocity(speed, dt);
            assert(near(n.get_current_speed(), speed));

            auto seen = n.step(MachineStates::LineFollowingForward, dt, 100.0f, t_bar, false, 1.0f, 20.0f);
            assert(seen.state_changed && seen.next_state == MachineStates::Stopped);
            Arrival res{n.finish_deceleration(), 0.0f, 0.0f};
            float v = n.compute_bounded_velocity(seen.desired_velocity, dt, seen.desired_steering);
            res.distance += v * dt;

            bool stopped = false;
            for (int i = 0; i < 2000; ++i) {
                auto out = n.step(MachineStates::Stopped, dt, 100.0f, t_bar, false, 1.0f, 20.0f);
                if (out.state_changed) {
                    assert(out.next_state == MachineStates::Armed);
                    assert(stopped);                       // jamais rearme en roulant
                    assert(near(n.finish_deceleration(), 0.0f));
                    return res;
                }
                assert(out.desired_velocity == 0.0f && out.desired_steering == 0.0f);
                v = n.compute_bounded_velocity(out.desired_velocity, dt, out.desired_steering);
                assert(v >= 0.0f);
                if (stopped) res.rearm_after_stop_s += dt;
                if (v == 0.0f) stopped = true;
                res.distance += v * dt;
            }
            assert(false && "la FSM devrait repasser en Armed");
            return res;
        };

        for (float speed : {0.20f, 0.32f}) {
            for (float accel : {0.735f, 0.40f}) {
                const float stop_dist = 0.20f;
                const auto r = run_arrival(speed, accel, stop_dist);
                const float expected_decel = std::clamp(speed * speed / (2.0f * stop_dist), FsmNavigator::MIN_ACCELERATION, accel);
                assert(near(r.decel, expected_decel));
                // Distance discrete = v²/(2a) a un cycle de deplacement pres
                assert(std::fabs(r.distance - speed * speed / (2.0f * r.decel)) <= speed * dt);
                if (expected_decel < accel) assert(std::fabs(r.distance - stop_dist) <= speed * dt);
                assert(r.rearm_after_stop_s >= FsmNavigator::FINISH_REARM_DELAY_S - dt - 1e-4f);
                assert(r.rearm_after_stop_s <= FsmNavigator::FINISH_REARM_DELAY_S + dt + 1e-4f);
            }
        }

        // Distance trop courte : plafonnee par MAX_ACCELERATION (comportement d'avant)
        assert(near(run_arrival(0.32f, 0.735f, 0.03f).decel, 0.735f));
        assert(near(run_arrival(0.32f, 0.40f, 0.03f).decel, 0.40f));
        // Distance longue a basse vitesse : plancher MIN_ACCELERATION
        assert(near(run_arrival(0.05f, 0.735f, 0.60f).decel, FsmNavigator::MIN_ACCELERATION));
        // Freinage long (2,5 s) : la FSM reste en Stopped jusqu'a l'arret
        {
            const auto r = run_arrival(0.32f, 0.735f, 0.40f);
            assert(near(r.decel, 0.128f));
            assert(std::fabs(r.distance - 0.40f) <= 0.32f * dt);
        }

        // Modification a chaud pendant le freinage : la deceleration en cours ne change pas
        {
            FsmNavigator n;
            n.init(0.58f, 0.035f, 0.32f);
            for (int i = 0; i < 200; ++i) n.compute_bounded_velocity(0.32f, dt);
            n.step(MachineStates::LineFollowingForward, dt, 100.0f, t_bar, false, 1.0f, 20.0f);
            const float decel = n.finish_deceleration();
            assert(near(decel, 0.256f));
            n.compute_bounded_velocity(0.0f, dt);
            assert(n.set_finish_stop_dist(0.05f));
            n.step(MachineStates::Stopped, dt, 100.0f, t_bar, false, 1.0f, 20.0f);
            const float before = n.get_current_speed();
            assert(near(n.compute_bounded_velocity(0.0f, dt), before - decel * dt));
            assert(near(n.finish_deceleration(), decel));
        }

        // Urgence pendant le freinage : coupure immediate et freinage d'arrivee annule
        {
            FsmNavigator n;
            n.init(0.58f, 0.035f, 0.32f);
            for (int i = 0; i < 200; ++i) n.compute_bounded_velocity(0.32f, dt);
            n.step(MachineStates::LineFollowingForward, dt, 100.0f, t_bar, false, 1.0f, 20.0f);
            assert(n.finish_deceleration() > 0.0f);
            auto out = n.step(MachineStates::Abort, dt, 100.0f, t_bar, false, 1.0f, 20.0f);
            assert(out.req_emergency);
            assert(FsmNavigator::must_cut_power(MachineStates::Abort, out.req_emergency));
            assert(near(n.finish_deceleration(), 0.0f));
        }

        // Nouveau depart : reset_controllers efface l'etat d'arrivee
        {
            FsmNavigator n;
            n.init(0.58f, 0.035f, 0.32f);
            for (int i = 0; i < 200; ++i) n.compute_bounded_velocity(0.32f, dt);
            n.step(MachineStates::LineFollowingForward, dt, 100.0f, t_bar, false, 1.0f, 20.0f);
            n.reset_controllers();
            assert(near(n.finish_deceleration(), 0.0f));
        }
    }

    // --- Ralentissement en courbe (CURVE_SLOWDOWN_GAIN) : meme courbe que le braquage, position calculee sur l'ADC ---
    {
        using services::LineTrackingResult;
        using services::PolynomialLineTracker;
        using shared::fsm::MachineStates;
        constexpr float dt = 0.02f;
        constexpr float speed = 0.32f;
        const float int3[5] = {0, 0, 1, 0, 0};
        const float int1[5] = {1, 0, 0, 0, 0};
        const float no_line[5] = {};
        auto seen = [](float x) {
            LineTrackingResult r{};
            r.line_position = x;
            r.line_detected = true;
            return r;
        };
        const LineTrackingResult lost{};

        // Validation du gain : 0 a 0,80, desactive par defaut
        assert(FsmNavigator::is_valid_curve_slowdown_gain(0.0f));
        assert(FsmNavigator::is_valid_curve_slowdown_gain(0.80f));
        assert(!FsmNavigator::is_valid_curve_slowdown_gain(-0.01f));
        assert(!FsmNavigator::is_valid_curve_slowdown_gain(0.81f));
        assert(!FsmNavigator::is_valid_curve_slowdown_gain(std::numeric_limits<float>::quiet_NaN()));
        assert(!FsmNavigator::is_valid_curve_slowdown_gain(std::numeric_limits<float>::infinity()));
        {
            FsmNavigator n;
            assert(near(n.curve_slowdown_gain(), FsmNavigator::DEFAULT_CURVE_SLOWDOWN_GAIN));
            assert(near(n.curve_slowdown_gain(), 0.0f));
            assert(!n.set_curve_slowdown_gain(0.9f) && near(n.curve_slowdown_gain(), 0.0f));
            assert(n.set_curve_slowdown_gain(0.4f) && near(n.curve_slowdown_gain(), 0.4f));
        }

        // Forme : la courbe du braquage ramenee a [0, 1]
        assert(near(PolynomialLineTracker::curve_shape(0.0f), 0.0f));
        assert(near(PolynomialLineTracker::curve_shape(0.35f), 0.10f, 1e-3f));
        assert(near(PolynomialLineTracker::curve_shape(0.70f), 0.48f, 1e-3f));
        assert(near(PolynomialLineTracker::curve_shape(1.0f), 1.0f, 1e-3f));

        // Gain 0 : vitesse de reference partout (comportement d'avant)
        {
            FsmNavigator n;
            n.init(0.58f, 0.035f, speed);
            for (float x : {-1.0f, -0.5f, 0.0f, 0.35f, 0.7f, 1.0f}) assert(n.curve_speed_target(seen(x)) == speed);
        }

        // Gain 0,40 : 0 % au centre, reduction croissante et symetrique, SPEED x (1 - G) aux extremites
        {
            FsmNavigator n;
            n.init(0.58f, 0.035f, speed);
            assert(n.set_curve_slowdown_gain(0.4f));
            assert(near(n.curve_speed_target(seen(0.0f)), speed));
            assert(near(n.curve_speed_target(seen(0.35f)), speed * (1.0f - 0.4f * 0.10f), 1e-3f));
            assert(near(n.curve_speed_target(seen(0.70f)), speed * (1.0f - 0.4f * 0.48f), 1e-3f));
            assert(near(n.curve_speed_target(seen(1.0f)), speed * 0.6f));
            assert(near(n.curve_speed_target(seen(-1.0f)), speed * 0.6f));
            float prev = speed;
            for (int i = 1; i <= 100; ++i) {
                const float x = static_cast<float>(i) / 100.0f;
                const float right = n.curve_speed_target(seen(x));
                assert(near(right, n.curve_speed_target(seen(-x))));
                assert(right <= prev + 1e-6f);
                prev = right;
            }
        }

        // Plancher : jamais sous 0,05 m/s
        {
            FsmNavigator n;
            n.init(0.58f, 0.035f, 0.06f);
            assert(n.set_curve_slowdown_gain(0.8f));
            assert(near(n.curve_speed_target(seen(1.0f)), 0.05f));
        }

        // Ligne perdue : la vitesse visee du moment est gardee ; un nouveau depart l'efface
        {
            FsmNavigator n;
            n.init(0.58f, 0.035f, speed);
            assert(n.set_curve_slowdown_gain(0.5f));
            const float held = n.curve_speed_target(seen(0.7f));
            assert(held < speed);
            for (int i = 0; i < 50; ++i) assert(n.curve_speed_target(lost) == held);
            assert(near(n.curve_speed_target(seen(0.0f)), speed));
            n.curve_speed_target(seen(1.0f));
            n.reset_controllers();
            assert(near(n.curve_speed_target(lost), speed));
        }

        // Dans step() : ligne sous Int1 plus lente que sous Int3
        {
            FsmNavigator center;
            FsmNavigator outer;
            center.init(0.58f, 0.035f, speed);
            outer.init(0.58f, 0.035f, speed);
            assert(center.set_curve_slowdown_gain(0.4f) && outer.set_curve_slowdown_gain(0.4f));
            const auto c = center.step(MachineStates::LineFollowingForward, dt, 100.0f, int3, false, 1.0f, 20.0f);
            const auto o = outer.step(MachineStates::LineFollowingForward, dt, 100.0f, int1, false, 1.0f, 20.0f);
            assert(near(c.desired_velocity, speed));
            assert(near(o.desired_velocity, speed * 0.6f));
        }

        // Noirceurs analogiques (ADC) : la ligne glisse de Int3 vers Int4 sans palier de vitesse
        {
            FsmNavigator n;
            n.init(0.58f, 0.035f, speed);
            assert(n.set_curve_slowdown_gain(0.8f));
            float prev = n.step(MachineStates::LineFollowingForward, dt, 100.0f, int3, false, 1.0f, 20.0f).desired_velocity;
            for (int i = 1; i <= 50; ++i) {
                const float t = static_cast<float>(i) / 50.0f;
                const float sliding[5] = {0.0f, 0.0f, 1.0f - t, t, 0.0f};
                const float v = n.step(MachineStates::LineFollowingForward, dt, 100.0f, sliding, false, 1.0f, 20.0f).desired_velocity;
                assert(v <= prev + 1e-6f);
                assert(prev - v < 0.01f);
                prev = v;
            }
            assert(prev < speed);
        }

        // Rampe : aucune variation de vitesse ne depasse MAX_ACCELERATION x dt (centre -> Int1 -> ligne perdue -> centre)
        for (float accel : {0.735f, 0.40f}) {
            FsmNavigator n;
            n.init(0.58f, 0.035f, speed);
            assert(n.set_max_acceleration(accel));
            assert(n.set_curve_slowdown_gain(0.8f));
            float v_prev = n.get_current_speed();
            auto drive = [&](const float darkness[5], int cycles) {
                for (int i = 0; i < cycles; ++i) {
                    const auto out = n.step(MachineStates::LineFollowingForward, dt, 100.0f, darkness, false, 1.0f, 20.0f);
                    const float v = n.compute_bounded_velocity(out.desired_velocity, dt, out.desired_steering);
                    assert(std::fabs(v - v_prev) <= accel * dt + 1e-6f);
                    v_prev = v;
                }
            };
            drive(int3, 100);
            assert(near(v_prev, speed));
            drive(int1, 100);
            assert(near(v_prev, speed * 0.2f));
            drive(no_line, 100);
            assert(near(v_prev, speed * 0.2f));   // ligne perdue : vitesse du moment gardee
            drive(int3, 100);
            assert(near(v_prev, speed));
        }

        // Le contournement n'est pas ralenti par ce reglage
        {
            FsmNavigator n;
            n.init(0.58f, 0.035f, speed);
            assert(n.set_curve_slowdown_gain(0.8f));
            n.step(MachineStates::LineFollowingForward, dt, 100.0f, int1, false, 1.0f, 20.0f);
            const auto reverse = n.step(MachineStates::RightDeviation, dt, 100.0f, no_line, false, 1.0f, 20.0f);
            assert(near(reverse.desired_velocity, -speed));
        }
    }

    std::cout << "test_fsm_navigator: tous les tests passent" << std::endl;
    return 0;
}
