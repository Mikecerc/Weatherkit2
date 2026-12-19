#pragma once

#include "Status.hpp"

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include <cstdint>
#include <memory>
#include <new>
#include <type_traits>
#include <utility>

namespace wk {

// Round up so short waits remain nonzero on slower tick configurations.
[[nodiscard]] constexpr TickType_t ticksForMs(std::uint32_t ms) noexcept {
    const auto ticks = (std::uint64_t{ms} * configTICK_RATE_HZ + 999U) / 1000U;
    return static_cast<TickType_t>(ticks < portMAX_DELAY ? ticks : portMAX_DELAY - 1U);
}

class Mutex {
public:
    Mutex() noexcept : handle_{xSemaphoreCreateMutex()} {}
    ~Mutex() { if (handle_ != nullptr) { vSemaphoreDelete(handle_); } }
    Mutex(const Mutex&) = delete;
    Mutex& operator=(const Mutex&) = delete;

    [[nodiscard]] bool valid() const noexcept { return handle_ != nullptr; }

    class Lock {
    public:
        Lock(Mutex& mutex, TickType_t timeout) noexcept :
            handle_{mutex.handle_},
            held_{handle_ != nullptr && xSemaphoreTake(handle_, timeout) == pdTRUE} {}
        ~Lock() { if (held_) { xSemaphoreGive(handle_); } }
        Lock(const Lock&) = delete;
        Lock& operator=(const Lock&) = delete;
        [[nodiscard]] explicit operator bool() const noexcept { return held_; }
    private:
        SemaphoreHandle_t handle_;
        bool held_;
    };

private:
    SemaphoreHandle_t handle_;
};

class BinarySemaphore {
public:
    BinarySemaphore() noexcept : handle_{xSemaphoreCreateBinary()} {}
    ~BinarySemaphore() { if (handle_ != nullptr) { vSemaphoreDelete(handle_); } }
    BinarySemaphore(const BinarySemaphore&) = delete;
    BinarySemaphore& operator=(const BinarySemaphore&) = delete;

    [[nodiscard]] bool valid() const noexcept { return handle_ != nullptr; }
    [[nodiscard]] bool take(TickType_t timeout) noexcept {
        return valid() && xSemaphoreTake(handle_, timeout) == pdTRUE;
    }
    [[nodiscard]] bool give() noexcept {
        return valid() && xSemaphoreGive(handle_) == pdTRUE;
    }
    [[nodiscard]] bool giveFromIsr(BaseType_t& wake) noexcept {
        return valid() && xSemaphoreGiveFromISR(handle_, &wake) == pdTRUE;
    }
private:
    SemaphoreHandle_t handle_;
};

// As with native FreeRTOS objects, stop producers and consumers before destruction.
template<class T>
class Queue {
    static_assert(std::is_trivially_copyable_v<T>, "FreeRTOS copies queue items as bytes");
public:
    explicit Queue(UBaseType_t capacity) noexcept :
        handle_{capacity == 0U ? nullptr : xQueueCreate(capacity, sizeof(T))} {}
    ~Queue() { if (handle_ != nullptr) { vQueueDelete(handle_); } }
    Queue(const Queue&) = delete;
    Queue& operator=(const Queue&) = delete;

    [[nodiscard]] bool valid() const noexcept { return handle_ != nullptr; }
    [[nodiscard]] bool send(const T& value, TickType_t timeout) noexcept {
        return valid() && xQueueSend(handle_, &value, timeout) == pdTRUE;
    }
    [[nodiscard]] bool receive(T& value, TickType_t timeout) noexcept {
        return valid() && xQueueReceive(handle_, &value, timeout) == pdTRUE;
    }
private:
    QueueHandle_t handle_;
};

template<class T>
class Queue<std::unique_ptr<T>> {
    static_assert(!std::is_array_v<T>, "Queue supports scalar default-delete unique_ptr");
public:
    explicit Queue(UBaseType_t capacity) noexcept : queue_{capacity} {}
    ~Queue() {
        T* item = nullptr;
        while (queue_.receive(item, 0)) {
            const std::unique_ptr<T> owner{item};
        }
    }
    Queue(const Queue&) = delete;
    Queue& operator=(const Queue&) = delete;

    [[nodiscard]] bool valid() const noexcept { return queue_.valid(); }
    [[nodiscard]] bool send(std::unique_ptr<T>& value, TickType_t timeout) noexcept {
        if (!value) { return false; }
        T* const item = value.release();
        if (queue_.send(item, timeout)) { return true; }
        value.reset(item);
        return false;
    }
    [[nodiscard]] bool receive(std::unique_ptr<T>& value, TickType_t timeout) noexcept {
        T* item = nullptr;
        if (!queue_.receive(item, timeout)) { return false; }
        value.reset(item);
        return true;
    }
private:
    Queue<T*> queue_;
};

// Owner controls task lifetime. The task function must run until the owner stops it.
class Task {
public:
    Task() noexcept = default;
    ~Task() { if (handle_ != nullptr) { vTaskDelete(handle_); } }
    Task(const Task&) = delete;
    Task& operator=(const Task&) = delete;

    [[nodiscard]] Status start(TaskFunction_t function, const char* name,
                               configSTACK_DEPTH_TYPE stackWords, void* context,
                               UBaseType_t priority) noexcept {
        if (handle_ != nullptr) { return Status::Busy; }
        if (function == nullptr || name == nullptr || stackWords == 0U ||
            priority >= configMAX_PRIORITIES) { return Status::InvalidArgument; }
        return xTaskCreate(function, name, stackWords, context, priority, &handle_) == pdPASS
            ? Status::Ok : Status::NoMemory;
    }
    [[nodiscard]] TaskHandle_t handle() const noexcept { return handle_; }
private:
    TaskHandle_t handle_{nullptr};
};

// Scalar and array new/delete, including nothrow, use heap_4 (RtosMemory.cpp).
// Use this helper for recoverable allocation failure.
template<class T, class... Args>
[[nodiscard]] std::unique_ptr<T> makeOwned(Args&&... args) noexcept {
    return std::unique_ptr<T>{new (std::nothrow) T(std::forward<Args>(args)...)};
}

inline void notifyFromIsr(TaskHandle_t task) noexcept {
    if (task != nullptr) {
        BaseType_t wake = pdFALSE;
        vTaskNotifyGiveFromISR(task, &wake);
        portYIELD_FROM_ISR(wake);
    }
}

} // namespace wk
