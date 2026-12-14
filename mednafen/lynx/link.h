#ifndef __LYNX_LINK__
#define __LYNX_LINK__

#include <libretro.h>

#include "../state.h"

void lynx_link_init(retro_environment_t env);
/* Attaches the ComLynx port. fps (75, or 60 with lynx_force_60hz) sets the
 * span every retro_run covers while the port is attached; it is chosen here,
 * at load, and holds until the game is unloaded. */
void lynx_link_start(unsigned fps);
void lynx_link_stop(void);
bool lynx_link_attached(void);
/* After retro_reset, which sets gSystemCycleCount back to 0. */
void lynx_link_reset(void);

/* While the port is attached every retro_run covers a fixed span of the
 * port's 16 MHz clock (link interface v1), ended by emulated time rather
 * than when the display finishes: begin, then step the machine while running
 * says so, calling ran after each step, then end. room is how far a sleeping
 * CPU may skip ahead: up to the grant or the span's end, whichever is first. */
void lynx_link_frame_begin(void);
bool lynx_link_frame_running(void);
uint32 lynx_link_room(void);
void lynx_link_frame_end(void);
/* Called after every CSystem::Update(), attached or not. */
void lynx_link_ran(void);

/* The link's side of a savestate, always restored in full. */
int lynx_link_state_action(StateMem *sm, int load, int data_only);

#endif
