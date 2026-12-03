#include "SensorAcquisition.hpp"
#include <chrono>
#include <iostream>

namespace services {

SensorAcquisition::SensorAcquisition(int trig_pin, int echo_pin, float filter_alpha, size_t median_window)
    : m_trig_pin(trig_pin),
      m_echo_pin(echo_pin),
      m_filter_alpha(filter_alpha),
      m_median_window(median_window) {}

SensorAcquisition::~SensorAcquisition() {
    stop_ultrasonic_worker();
}

bool SensorAcquisition::init() {
    stop_ultrasonic_worker();

    try {
        m_driver = std::make_unique<PiCarHatsSensorDriver>(m_trig_pin, m_echo_pin);
        std::cout << "[SensorAcquisition] Hardware driver initialized (Trig=" << m_trig_pin << ", Echo=" << m_echo_pin << ")." << std::endl;
        if (auto* picar_driver = dynamic_cast<PiCarHatsSensorDriver*>(m_driver.get())) {
            m_calibration = picar_driver->get_calibration();
            for (int i = 0; i < 5; ++i) {
                m_thresholds[i] = static_cast<uint16_t>((m_calibration.black_adc[i] + m_calibration.white_adc[i]) * 0.5f);
                m_calib_half_span[i] = std::max(5.0f, (m_calibration.white_adc[i] - m_calibration.black_adc[i]) * 0.5f);
            }
        }
    } catch (const std::exception& e) {
        std::cout << "[SensorAcquisition] Note: Hardware sensor driver fallback (" << e.what() << ")." << std::endl;
        m_driver.reset();
    }

    try {
        m_line_device = std::make_unique<picar::hal::I2CDevice>(
            picar::i2c::ADDR_LINE_FOLLOWER, picar::i2c::ADDR_LINE_FOLLOWER_ALT);
        if (m_line_device->is_connected()) {
            std::cout << "[SensorAcquisition] Suiveur de ligne I2C prêt sur 0x"
                      << std::hex << static_cast<int>(m_line_device->get_active_address()) << std::dec << std::endl;
        } else {
            std::cout << "[SensorAcquisition] Suiveur de ligne I2C non détecté, mode fallback actif." << std::endl;
        }
    } catch (const std::exception& e) {
        std::cout << "[SensorAcquisition] I2C exception (" << e.what() << "), fallback actif." << std::endl;
        m_line_device.reset();
    }

    m_pipeline = std::make_unique<UltrasonicPipeline>(m_median_window, m_filter_alpha);
    reset_pipeline(100.0f);

    if (m_driver) {
        start_ultrasonic_worker();
    }
    return true;
}

void SensorAcquisition::start_ultrasonic_worker() {
    if (m_us_running.load(std::memory_order_relaxed)) return;
    m_us_running.store(true, std::memory_order_relaxed);
    m_us_thread = std::thread(&SensorAcquisition::ultrasonic_worker, this);
}

void SensorAcquisition::stop_ultrasonic_worker() {
    m_us_running.store(false, std::memory_order_relaxed);
    if (m_us_thread.joinable()) {
        m_us_thread.join();
    }
}

void SensorAcquisition::ultrasonic_worker() {
    using clock = std::chrono::steady_clock;
    constexpr auto period = std::chrono::milliseconds(20); // ~50 Hz asynchrone
    auto next_tick = clock::now();

    while (m_us_running.load(std::memory_order_relaxed)) {
        next_tick += period;

        if (m_driver) {
            float raw = m_driver->read_raw_ultrasonic_cm();
            if (raw < 0.0f) {
                m_async_us_errors.fetch_add(1, std::memory_order_relaxed);
            } else {
                m_async_us_errors.store(0, std::memory_order_relaxed);
                m_async_raw_dist.store(raw, std::memory_order_relaxed);
            }
        }

        auto now = clock::now();
        if (now < next_tick) {
            std::this_thread::sleep_until(next_tick);
        } else {
            next_tick = now;
        }
    }
}

void SensorAcquisition::reset_pipeline(float initial_dist) {
    if (m_pipeline) {
        m_pipeline->reset(initial_dist);
    }
    m_last_raw_dist = initial_dist;
    m_last_filtered_dist = initial_dist;
    m_async_raw_dist.store(initial_dist, std::memory_order_relaxed);
    m_async_us_errors.store(0, std::memory_order_relaxed);
}

void SensorAcquisition::read_line(float darkness[5], uint8_t binarized[5], uint32_t raw_adc[5], bool& has_line, uint64_t loop_tick, int hz) {
    // Lecture I2C directe jusqu'a 200 Hz pour garantir une fraicheur optimale a 50/100 Hz sans congestion
    const uint64_t line_interval = (hz > 200) ? static_cast<uint64_t>(hz / 200) : 1;
    if (loop_tick % line_interval == 0) {
        if (m_line_device && m_line_device->is_connected()) {
            uint8_t buffer[picar::i2c::line_follower::RAW_BUFFER_SIZE] = {0};
            if (m_line_device->read_block_data(picar::i2c::line_follower::REG_START, buffer, picar::i2c::line_follower::RAW_BUFFER_SIZE)) {
                uint16_t adc[5] = {0};
                picar::i2c::line_follower::parse_raw_adc(buffer, adc);
                for (int i = 0; i < 5; ++i) {
                    m_cached_raw_adc[i] = adc[i];
                }
                picar::i2c::line_follower::binarize_sensors(adc, m_thresholds, m_cached_binarized);
                picar::i2c::line_follower::convert_raw_to_darkness(adc, m_calibration, m_cached_darkness);
            }
        } else if (m_driver) {
            m_driver->read_line_darkness(m_cached_darkness);
            for (int i = 0; i < 5; ++i) {
                float span = m_calibration.white_adc[i] - m_calibration.black_adc[i];
                float estimated_adc = m_calibration.white_adc[i] - m_cached_darkness[i] * span;
                m_cached_raw_adc[i] = static_cast<uint32_t>(std::clamp(estimated_adc, 0.0f, 1023.0f));
                m_cached_binarized[i] = (m_cached_raw_adc[i] < m_thresholds[i]) ? 1 : 0;
            }
        }
    }

    has_line = false;
    for (int i = 0; i < 5; ++i) {
        darkness[i] = m_cached_darkness[i];
        binarized[i] = m_cached_binarized[i];
        raw_adc[i] = m_cached_raw_adc[i];
        if (binarized[i] != 0) has_line = true;
    }
}

float SensorAcquisition::acquire_distance(uint64_t loop_tick, int hz, float dt, float current_speed) {
    if (!m_driver) {
        return m_last_filtered_dist;
    }

    // Lecture non-bloquante de la derniere mesure ultrason asynchrone a ~50 Hz
    const uint64_t us_interval = (hz > 50) ? static_cast<uint64_t>(hz / 50) : 1;
    if (loop_tick % us_interval == 0) {
        m_last_raw_dist = m_async_raw_dist.load(std::memory_order_relaxed);
        if (m_pipeline) {
            m_last_filtered_dist = m_pipeline->process(m_last_raw_dist, dt * static_cast<float>(us_interval), current_speed);
        } else {
            m_last_filtered_dist = m_last_raw_dist;
        }
    }

    return m_last_filtered_dist;
}

void SensorAcquisition::update_filter_params(float alpha, size_t window) {
    m_filter_alpha = alpha;
    m_median_window = window;
    m_pipeline = std::make_unique<UltrasonicPipeline>(m_median_window, m_filter_alpha);
    reset_pipeline(m_last_filtered_dist);
}

void SensorAcquisition::set_line_threshold(uint16_t threshold) {
    uint16_t clamped = std::clamp<uint16_t>(threshold, 1, 1023);
    for (int i = 0; i < 5; ++i) {
        m_thresholds[i] = clamped;
        m_calibration.black_adc[i] = static_cast<float>(clamped) - m_calib_half_span[i];
        m_calibration.white_adc[i] = static_cast<float>(clamped) + m_calib_half_span[i];
    }
}

} // namespace services
