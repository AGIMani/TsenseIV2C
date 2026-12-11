#ifndef TSENSEI_RETARGET_H
#define TSENSEI_RETARGET_H

#include <stddef.h>

#if defined(_WIN32)
# if defined(TSR_BUILDING_LIBRARY)
#  define TSR_API __declspec(dllexport)
# else
#  define TSR_API __declspec(dllimport)
# endif
#elif defined(__GNUC__)
# define TSR_API __attribute__((visibility("default")))
#else
# define TSR_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct tsr_handle tsr_handle;
enum tsr_side { TSR_LEFT = 0, TSR_RIGHT = 1 };
enum tsr_frame { TSR_WRIST = 0, TSR_MEDIAPIPE_WORLD = 1 };
enum tsr_status {
    TSR_OK = 0,
    TSR_INVALID_ARGUMENT = 1,
    TSR_SOLVE_FAILED = 2,
    TSR_INTERNAL_ERROR = 3,
    TSR_CALIBRATION_ERROR = 4
};
enum { TSR_POINT_COUNT = 21, TSR_XYZ_COUNT = 63, TSR_JOINT_COUNT = 20 };

/* A handle owns the history for one hand. Serialize operations on each handle. */
/* calibration_path is the UTF-8 path to the YAML for this hand.
 * Each new handle starts with thumb-to-finger attraction enabled. */
TSR_API int tsr_create_urdf(int side, const char *urdf_path, const char *calibration_path, tsr_handle **out);
/* Set thumb attraction to the index, middle, ring and little fingertips for this
 * handle. Use 0 for off (full fingertip position tracking) or 1 for on.
 * Changing the mode starts a fresh tracking sequence. Repeating the current
 * value preserves history. An invalid handle or value returns TSR_INVALID_ARGUMENT. */
TSR_API int tsr_set_pinch_enabled(tsr_handle *hand, int enabled);
/* On success starts a new tracking sequence with the new calibration.
 * On failure the current calibration and sequence are preserved.
 * The pinch setting is preserved in either case. */
TSR_API int tsr_reload_calibration(tsr_handle *hand, const char *calibration_path);
/* Start a fresh sequence with the current calibration and pinch setting. */
TSR_API int tsr_reset(tsr_handle *hand);
TSR_API void tsr_destroy(tsr_handle *hand);

/* Input is xyzxyz... in metres in MediaPipe landmark order.
 * Supply exactly 63 inputs and space for at least 20 joint angles (radians).
 * On failure the previous state and the output buffer are preserved. */
TSR_API int tsr_solve(tsr_handle *hand, int frame, const double *xyz,
                      size_t xyz_count, double *angles, size_t angle_count);

/* Index is 0..19. Name remains valid until reload or destruction.
 * Returns NULL on invalid handle/index. */
TSR_API const char *tsr_joint_name(const tsr_handle *hand, size_t index);

/* Message for the calling thread; read immediately after failure.
 * The pointer remains valid until the next SDK call on this thread. */
TSR_API const char *tsr_last_error(void);

#ifdef __cplusplus
}
#endif
#endif
