#ifndef WEATHERKIT_APP_MAIN_HPP
#define WEATHERKIT_APP_MAIN_HPP

#ifdef __cplusplus
extern "C" {
#endif

void App_Init(void);

#ifdef __cplusplus
}

namespace lora_ulp { class NetworkManager; }
// Borrowed for the firmware lifetime. Null until radio initialization succeeds.
[[nodiscard]] lora_ulp::NetworkManager* App_Network() noexcept;
#endif

#endif
