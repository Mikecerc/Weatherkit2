#include "Drivers/Common/RtosWrappers.hpp"

#include <cstddef>
#include <cstdlib>
#include <limits>

namespace {

[[nodiscard]] void* allocate(std::size_t size) noexcept {
    return pvPortMalloc(size == 0U ? 1U : size);
}

[[nodiscard]] void* allocateAligned(std::size_t size, std::align_val_t requested) noexcept {
    const auto alignment = static_cast<std::size_t>(requested);
    if (alignment <= portBYTE_ALIGNMENT) { return allocate(size); }
    if (size == 0U) { size = 1U; }
    const auto padding = alignment - 1U + sizeof(void*);
    if (size > std::numeric_limits<std::size_t>::max() - padding) { return nullptr; }
    void* const block = allocate(size + padding);
    if (block == nullptr) { return nullptr; }

    void* aligned = static_cast<std::byte*>(block) + sizeof(void*);
    auto available = size + alignment - 1U;
    if (std::align(alignment, size, aligned, available) == nullptr) {
        vPortFree(block);
        return nullptr;
    }
    // Keep the original allocation in the bytes just before the aligned region.
    auto* const metadata = static_cast<std::byte*>(aligned) - sizeof(void*);
    ::new (metadata) void*(block);
    return aligned;
}

void freeAligned(void* ptr, std::align_val_t requested) noexcept {
    if (ptr == nullptr) { return; }
    if (static_cast<std::size_t>(requested) <= portBYTE_ALIGNMENT) {
        vPortFree(ptr);
        return;
    }
    auto* const metadata = static_cast<std::byte*>(ptr) - sizeof(void*);
    vPortFree(*std::launder(reinterpret_cast<void**>(metadata)));
}

[[nodiscard]] void* requireMemory(void* ptr) noexcept {
    if (ptr == nullptr) { WK_FreeRtosAssert(); }
    return ptr;
}

static_assert(portBYTE_ALIGNMENT >= alignof(std::max_align_t));

} // namespace

void* operator new(std::size_t size) { return requireMemory(allocate(size)); }
void* operator new[](std::size_t size) { return requireMemory(allocate(size)); }
void* operator new(std::size_t size, const std::nothrow_t&) noexcept { return allocate(size); }
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept { return allocate(size); }

void operator delete(void* ptr) noexcept { vPortFree(ptr); }
void operator delete[](void* ptr) noexcept { vPortFree(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { vPortFree(ptr); }
void operator delete[](void* ptr, std::size_t) noexcept { vPortFree(ptr); }
void operator delete(void* ptr, const std::nothrow_t&) noexcept { vPortFree(ptr); }
void operator delete[](void* ptr, const std::nothrow_t&) noexcept { vPortFree(ptr); }

void* operator new(std::size_t size, std::align_val_t alignment) {
    return requireMemory(allocateAligned(size, alignment));
}
void* operator new[](std::size_t size, std::align_val_t alignment) {
    return requireMemory(allocateAligned(size, alignment));
}
void* operator new(std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    return allocateAligned(size, alignment);
}
void* operator new[](std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    return allocateAligned(size, alignment);
}
void operator delete(void* ptr, std::align_val_t alignment) noexcept { freeAligned(ptr, alignment); }
void operator delete[](void* ptr, std::align_val_t alignment) noexcept { freeAligned(ptr, alignment); }
void operator delete(void* ptr, std::size_t, std::align_val_t alignment) noexcept {
    freeAligned(ptr, alignment);
}
void operator delete[](void* ptr, std::size_t, std::align_val_t alignment) noexcept {
    freeAligned(ptr, alignment);
}
void operator delete(void* ptr, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    freeAligned(ptr, alignment);
}
void operator delete[](void* ptr, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    freeAligned(ptr, alignment);
}
