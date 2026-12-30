#pragma once
#include <cstdint>

// Native ABI shared by the Python driver and the autonomous Linux tracker.
struct Context;
struct ControlState { int32_t connected, telemetryAgeMs, homingMask, mitFaultMask; };
struct SendTiming { int64_t sequence, startedNs, finishedNs; double intervalMs, durationMs; };

extern "C" {
Context* a32_create() noexcept;
void a32_destroy(Context*) noexcept;
int a32_connect_usb(Context*, const char*) noexcept;
int a32_connect_eth(Context*, const char*, unsigned short) noexcept;
int a32_disconnect(Context*) noexcept;
int a32_control_state(Context*, ControlState*) noexcept;
int a32_state(Context*, char*, int) noexcept;
int a32_last_error(Context*, char*, int) noexcept;
int a32_send_targets(Context*, const float*, const float*, SendTiming*) noexcept;
int a32_set_motion_timeout(Context*, int) noexcept;
int a32_enable_all(Context*, int) noexcept;
int a32_soft_power(Context*, int restore) noexcept;
int a32_stop_sending(Context*) noexcept;
int a32_disable_drivers(Context*) noexcept;
int a32_home_slot(Context*,int,float) noexcept;
int a32_home_reset_slot(Context*,int) noexcept;
}
