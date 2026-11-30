#ifndef GAME_AXES_H
#define GAME_AXES_H
#include <stdbool.h>
#include <stdint.h>
/* Returns 0 on success, 1 for the lift and 2 for the wrist driver. */
int axes_init(void);
bool axes_home_z(void);
bool axes_move_z(float depth_mm);
bool axes_tool_target(int32_t ccw_steps);
void axes_tick(void);
bool axes_service(void);
void axes_stop(void); /* Stop pulses, keep drivers enabled to hold. */
bool axes_z_busy(void);
bool axes_z_homed(void);
bool axes_home_timeout(void);
bool axes_tool_busy(void);
int32_t axes_z_steps(void);
int32_t axes_tool_steps(void);
#endif
