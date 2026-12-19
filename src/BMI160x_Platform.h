#pragma once

#include <stdint.h>
#include <stddef.h>
#include <math.h>

#if defined(ARDUINO)
    #include <Arduino.h>
#endif

#if defined(ARDUINO) && defined(ESP32)
    #include <freertos/FreeRTOS.h>
    #include <freertos/semphr.h>
    #define BMI160X_HAS_FREERTOS 1
#else
    #define BMI160X_HAS_FREERTOS 0
#endif

/**
 * @file BMI160x_Platform.h
 * @brief Compile-time platform abstraction for cross-MCU Arduino & ESP32 support.
 *
 * Isolates MCU-specific primitives (FreeRTOS mutexes on ESP32, microsecond timing,
 * delays, and single-precision math constants) so the rest of the library compiles
 * cleanly on AVR (Arduino Uno/Nano/Mega), SAMD, RP2040, STM32, Teensy, ESP8266,
 * ESP32, and native host C++ test runners.
 */

namespace BMI160xPlatform {

    static constexpr float PI_F         = 3.14159265358979323846f;
    static constexpr float DEG_TO_RAD_F = 0.01745329251994329577f;
    static constexpr float RAD_TO_DEG_F = 57.2957795130823208768f;

    /**
     * @brief Current monotonic time in microseconds (32-bit, rollover-safe with unsigned subtraction).
     */
    inline uint32_t microsNow() {
    #if defined(ARDUINO)
        return static_cast<uint32_t>(micros());
    #else
        return 0;
    #endif
    }

    /**
     * @brief Blocking delay in milliseconds.
     */
    inline void delayMs(uint32_t ms) {
    #if defined(ARDUINO)
        delay(ms);
    #else
        (void)ms;
    #endif
    }

    /**
     * @brief Blocking delay in microseconds.
     */
    inline void delayUs(uint32_t us) {
    #if defined(ARDUINO)
        delayMicroseconds(us);
    #else
        (void)us;
    #endif
    }

    /**
     * @class RecursiveMutex
     * @brief Thread-safety lock: wraps FreeRTOS recursive mutex on ESP32, zero-cost no-op elsewhere.
     */
    class RecursiveMutex {
    public:
    #if BMI160X_HAS_FREERTOS
        RecursiveMutex() {
        #if defined(configSUPPORT_STATIC_ALLOCATION) && (configSUPPORT_STATIC_ALLOCATION == 1)
            _handle = xSemaphoreCreateRecursiveMutexStatic(&_mutex_buf);
        #else
            _handle = xSemaphoreCreateRecursiveMutex();
        #endif
        }

        ~RecursiveMutex() {
            if (_handle != nullptr) {
                vSemaphoreDelete(_handle);
                _handle = nullptr;
            }
        }

        bool lock(uint32_t timeout_ms = 50) {
            if (_handle == nullptr) return true;
            return (xSemaphoreTakeRecursive(_handle, pdMS_TO_TICKS(timeout_ms)) == pdTRUE);
        }

        void unlock() {
            if (_handle != nullptr) {
                xSemaphoreGiveRecursive(_handle);
            }
        }

    private:
        SemaphoreHandle_t _handle = nullptr;
        #if defined(configSUPPORT_STATIC_ALLOCATION) && (configSUPPORT_STATIC_ALLOCATION == 1)
        StaticSemaphore_t _mutex_buf;
        #endif
    #else
        RecursiveMutex() = default;
        ~RecursiveMutex() = default;

        bool lock(uint32_t timeout_ms = 50) {
            (void)timeout_ms;
            return true;
        }

        void unlock() {}
    #endif

        RecursiveMutex(const RecursiveMutex &) = delete;
        RecursiveMutex &operator=(const RecursiveMutex &) = delete;
    };

    /**
     * @class ScopedLock
     * @brief RAII lock guard that automatically releases RecursiveMutex on scope exit.
     */
    class ScopedLock {
    public:
        explicit ScopedLock(RecursiveMutex &mutex, uint32_t timeout_ms = 50)
            : _mutex(mutex), _locked(mutex.lock(timeout_ms)) {}

        ~ScopedLock() {
            if (_locked) {
                _mutex.unlock();
            }
        }

        bool acquired() const { return _locked; }

    private:
        RecursiveMutex &_mutex;
        bool _locked;

        ScopedLock(const ScopedLock &) = delete;
        ScopedLock &operator=(const ScopedLock &) = delete;
    };

} // namespace BMI160xPlatform
