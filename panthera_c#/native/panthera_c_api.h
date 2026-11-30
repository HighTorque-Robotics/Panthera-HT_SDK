#pragma once
#include <stdint.h>
#ifdef PANTHERA_C_API_EXPORTS
#define PT_API __declspec(dllexport)
#else
#define PT_API __declspec(dllimport)
#endif
#ifdef __cplusplus
extern "C" {
#endif
// ABI v1: cdecl, UTF-8 paths/errors, row-major matrices, doubles in radians/metres.
// Return 0 on success; nonzero means pt_last_error() contains the current thread's error.
// Handles are opaque tokens, not C++ object pointers. All calls are serialized.
PT_API int pt_abi_version(void);
PT_API const char* pt_last_error(void);
// Hardware-free: write config.yaml/motor.yaml into a caller-owned empty directory.
// ports_csv accepts COM5, 5, or COM5,COM6. The original files remain unchanged.
PT_API int pt_config_with_com(const char* source_utf8, const char* ports_csv, const char* directory_utf8);
PT_API int pt_open(const char* config_utf8, uint64_t* handle);
PT_API int pt_close(uint64_t handle);
PT_API int pt_state(uint64_t handle, double* output, int capacity);
// state: seven rows [position, velocity, torque, mode, fault], capacity >= 35.
// control kinds: 0 stop, 1 calibrate zero, 2 pos/vel/maxTorque (18),
// 3 velocity (6), 4 pos/vel/torque/kp/kd (30), 5 pos/maxTorque (12; scalar=duration),
// 6 gripper pos/vel/maxTorque (3), 7 gripper MIT (5). Commands do not wait for arrival.
PT_API int pt_control(uint64_t handle, int kind, const double* input, int length, double scalar);
// math kinds: 0 FK (6 -> 16), 1 IK (transform16 + seed6 -> 6),
// 2 gravity (6 -> 6), 3 friction (vel6 + Fc6 + Fv6 + threshold -> 6), 4 limits (0 -> 12),
// 5 position-only IK (position3 + seed6 -> 6).
PT_API int pt_math(uint64_t handle, int kind, const double* input, int length, double* output, int capacity);
// Hardware-independent interpolation, 6 joints. order=5,7,8 (7th with velocities).
PT_API int pt_interpolate(int order, const double* start, const double* end,
    const double* start_velocity, const double* end_velocity, int count,
    double duration, double time, double* output, int capacity);
// Additional math: row-major Jacobian, frame poses, and JSON trajectory transfer.
PT_API int pt_open_model(const char* config_utf8, uint64_t* handle);
PT_API int pt_plan(uint64_t handle, const double* poses, int pose_count, const double* seed,
    double duration, int smooth, const char** json);
PT_API int pt_motor_open(const char* config_utf8, uint64_t* handle, int* count);
PT_API int pt_motor_close(uint64_t handle);
PT_API int pt_motor_state(uint64_t handle, double* state, int capacity);
PT_API int pt_motor_command(uint64_t handle, int motor_index, int kind, const double* values, int length);
PT_API int pt_motor_system(uint64_t handle, int kind);
PT_API int pt_motor_info(uint64_t handle, const char** json);
PT_API int pt_motor_timeout(uint64_t handle, int milliseconds);
PT_API int pt_studio_open(const char* config, const char* directory, int simulate, int execute, uint64_t* handle);
PT_API int pt_studio_request(uint64_t handle, const char* request, const char** response);
PT_API int pt_studio_close(uint64_t handle);
#ifdef __cplusplus
}
#endif
