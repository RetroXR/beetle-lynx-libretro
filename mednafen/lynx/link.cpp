/* ComLynx, carried over the frontend's link bus (libretro link interface v1,
 * RETRO_ENVIRONMENT_GET_LINK_INTERFACE), as protocol "lynx-comlynx".
 *
 * ComLynx is one open-collector wire shared by every Lynx on the cable, driven
 * by Mikey's UART. There is no master and no shared clock: a unit clocks its
 * own bytes out at the rate Timer 4 sets, and every unit on the wire hears every
 * byte, its own included. So the cable here is a broadcast of bytes, and every
 * unit, the sender too, puts each byte in one inbox and hears the same frames
 * in the same order.
 *
 * Two frames on the wire at once are one frame: the line is low wherever any
 * unit drives it low, so their bits AND. A game counting players or electing a
 * leader reads back what it sent to find out whether it collided.
 *
 * The port's clock is gSystemCycleCount's 16 MHz, kept as a 64-bit `now`.
 * While the port is attached every retro_run covers a fixed span of it.
 *
 * The bus hands a message over only once its landing tick is below the grant,
 * and a message is stamped no earlier than its sender's promise, a grain ahead
 * of where the sender last published itself. So a byte cannot be stamped at
 * the tick its start bit goes out; it is stamped at
 *
 *    stamp = max(start, promise),   lead = stamp - start,
 *
 * and carries its lead and its length. Every unit, the sender included (it
 * puts its own byte in its inbox before sending it), then sees the same
 * (stamp, sender index, lead, length, data) for every byte, and decides the
 * wire from those alone:
 *
 *  - Bytes are taken in the bus's order: stamp, then sender index.
 *  - The first byte not yet heard opens a frame, which the line latches at
 *    latch = max(stamp, start + length), its stop bit (start = stamp - lead).
 *  - Every byte stamped below latch is part of that frame, ANDed into it; a
 *    break in any of them makes the frame a break.
 *  - The frame is handed to Mikey at latch, on this unit's own clock.
 *
 * A grain (2048) is shorter than the fastest byte ComLynx games use (62500
 * baud, 2816 cycles), so latch is the stop bit and a unit hears its own byte
 * when the real wire would echo it. Everything stamped below latch has been
 * received once the grant passes latch, and this core starts no instruction
 * at or past a grant, so the frame is complete when it is latched. Bytes whose
 * starts are closer than a grain may fall into separate frames rather than
 * collide; every unit agrees which.
 *
 * lynx-comlynx payload, 12 bytes, sent to every peer (RETRO_LINK_BROADCAST):
 *   0      1 (a byte on the wire)
 *   1      0
 *   2-3    the 9-bit UART word (data, parity bit 8), or 0x8000 for a break,
 *          little endian
 *   4-7    length on the wire in 16 MHz ticks, little endian
 *   8-11   lead: the stamp less the tick the byte started at, little endian */

#include <string.h>

#include <libretro.h>

#include "system.h"
#include "link.h"

extern retro_log_printf_t log_cb;
extern CSystem *lynxie;

/* gSystemCycleCount's 16 MHz. */
#define LINK_CLOCK_RATE ((uint64_t)16000000)

/* How far ahead of its local tick the port promises, and so how far it asks to
 * run at each advance: 128 us, shorter than a 62500 baud byte. */
#define LINK_GRAIN ((uint64_t)2048)

#define LINK_MSG_SIZE 12
#define LINK_MSG_BYTE 1

#define INBOX_MAX 256

static const struct retro_link_port_info link_port_info =
{
   0, RETRO_LINK_PROTOCOL_LYNX_COMLYNX, "ComLynx", LINK_CLOCK_RATE, 8, 0, 0
};
static const struct retro_link_port_info *const link_ports[] = { &link_port_info, NULL };

static struct retro_link_interface link_if;
static bool link_ok;
static retro_link_port_t *link_port;

/* The port's clock, and gSystemCycleCount when `now` was last brought up to
 * it (not saved: a load sets it from the restored counter). */
static uint64_t now;
static uint32 last_cycle;
/* The span of a retro_run, the tick the current one started at and the tick
 * it ends at. now may stand past edge by the last run's overshoot. */
static uint32 span;
static uint64_t edge;
static uint64_t frame_end;
static uint64_t promise;
static uint64_t grant;
static uint32 peers;
static int32 self;

static uint16 inbox[INBOX_MAX];
static uint64_t inbox_stamp[INBOX_MAX];
static uint32 inbox_len[INBOX_MAX];
static uint32 inbox_lead[INBOX_MAX];
static uint8 inbox_from[INBOX_MAX];
static uint32 inbox_count;

static void say(enum retro_log_level level, const char *msg, unsigned a, int b)
{
   if (log_cb)
      log_cb(level, msg, a, b);
}

/* In the bus's order: stamp, then sender index, then arrival. */
static void inbox_put(uint16 data, uint64_t stamp, unsigned from, uint32 len, uint32 lead)
{
   unsigned i;
   if (inbox_count >= INBOX_MAX)
   {
      say(RETRO_LOG_WARN, "ComLynx: inbox full, byte dropped%u%d\n", 0, 0);
      return;
   }
   i = inbox_count;
   while (i > 0 && (inbox_stamp[i - 1] > stamp
            || (inbox_stamp[i - 1] == stamp && inbox_from[i - 1] > from)))
   {
      inbox[i] = inbox[i - 1];
      inbox_stamp[i] = inbox_stamp[i - 1];
      inbox_len[i] = inbox_len[i - 1];
      inbox_lead[i] = inbox_lead[i - 1];
      inbox_from[i] = inbox_from[i - 1];
      i--;
   }
   inbox[i] = data;
   inbox_stamp[i] = stamp;
   inbox_len[i] = len;
   inbox_lead[i] = lead;
   inbox_from[i] = (uint8)from;
   inbox_count++;
}

static void inbox_drop(unsigned n)
{
   inbox_count -= n;
   memmove(&inbox[0], &inbox[n], inbox_count * sizeof(inbox[0]));
   memmove(&inbox_stamp[0], &inbox_stamp[n], inbox_count * sizeof(inbox_stamp[0]));
   memmove(&inbox_len[0], &inbox_len[n], inbox_count * sizeof(inbox_len[0]));
   memmove(&inbox_lead[0], &inbox_lead[n], inbox_count * sizeof(inbox_lead[0]));
   memmove(&inbox_from[0], &inbox_from[n], inbox_count * sizeof(inbox_from[0]));
}

/* Cycles run since `now` was last brought up to date: the instruction in
 * progress, or the step just finished. Mikey folds the counter back by 2^31
 * every couple of minutes; that is running, not a jump. */
static uint32 pending(void)
{
   uint32 step = gSystemCycleCount - last_cycle;
   if (step >= 0x40000000u)
      step -= 0x80000000u;
   return step;
}

static void put32(uint8 *p, uint32 v)
{
   p[0] = v & 0xFF;
   p[1] = (v >> 8) & 0xFF;
   p[2] = (v >> 16) & 0xFF;
   p[3] = (v >> 24) & 0xFF;
}

static uint32 get32(const uint8 *p)
{
   return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32)p[3] << 24);
}

static void on_tx(int data, uint32 objref)
{
   uint8 msg[LINK_MSG_SIZE];
   uint64_t start, stamp;
   uint32 len;
   (void)objref;

   if (!link_port || peers < 2)
      return;

   start = now + pending();
   stamp = start > promise ? start : promise;
   len = lynxie->mMikie->ComLynxByteCycles();

   msg[0] = LINK_MSG_BYTE;
   msg[1] = 0;
   msg[2] = data & 0xFF;
   msg[3] = (data >> 8) & 0xFF;
   put32(&msg[4], len);
   put32(&msg[8], (uint32)(stamp - start));
   /* This unit hears itself on the same wire, in the same order. */
   inbox_put(data & 0xFFFF, stamp, (unsigned)self, len, (uint32)(stamp - start));
   link_if.send_msg(link_port, stamp, RETRO_LINK_BROADCAST, msg, sizeof(msg));
}

static void set_mikey_cable(void)
{
   if (!lynxie)
      return;
   /* NOEXP: a game can see a lead in the socket. With one, this unit's own
    * bytes come back through the inbox rather than Mikey's instant loopback. */
   lynxie->mMikie->ComLynxCable(peers >= 2);
   lynxie->mMikie->ComLynxExternalLoopback(peers >= 2);
}

void lynx_link_init(retro_environment_t env)
{
   memset(&link_if, 0, sizeof(link_if));
   link_if.interface_version = RETRO_LINK_INTERFACE_VERSION;
   link_if.ports             = link_ports;
   link_if.flags             = 0;
   link_ok = env(RETRO_ENVIRONMENT_GET_LINK_INTERFACE, &link_if)
      && link_if.interface_version >= 1;
}

void lynx_link_start(unsigned fps)
{
   if (!link_ok || link_port || !lynxie)
      return;
   /* 16 MHz / 75 is not a whole number of ticks: the span is 213333 (75.0001
    * Hz), or 266666 at 60 Hz. Mikey's pictures keep their own rate; each
    * retro_run shows the last one finished. */
   span = (uint32)(LINK_CLOCK_RATE / (fps ? fps : 75));
   link_port = link_if.attach(0, RETRO_LINK_PROTOCOL_LYNX_COMLYNX, LINK_CLOCK_RATE);
   peers = 0;
   self = 0;
   inbox_count = 0;
   last_cycle = gSystemCycleCount;
   edge = now;
   frame_end = now;
   promise = now;
   grant = now;
   if (!link_port)
   {
      say(RETRO_LOG_WARN, "ComLynx: the frontend refused port %u%d\n", 0, 0);
      return;
   }
   lynxie->mMikie->ComLynxTxStartCallback(on_tx, 0);
   set_mikey_cable();
}

void lynx_link_stop(void)
{
   if (!link_port)
      return;
   if (lynxie)
      lynxie->mMikie->ComLynxTxStartCallback(NULL, 0);
   link_if.detach(link_port);
   link_port = NULL;
   peers = 0;
   set_mikey_cable();
}

bool lynx_link_attached(void)
{
   return link_port != NULL;
}

void lynx_link_reset(void)
{
   /* The reset button: Mikey's counter starts again from 0, the port's clock
    * carries on, and what is on the wire for this unit still reaches it. */
   last_cycle = gSystemCycleCount;
   set_mikey_cable();
}

static void pump(void)
{
   uint8 buf[LINK_MSG_SIZE];
   uint64_t tick;
   unsigned from;
   size_t len;

   for (;;)
   {
      len = sizeof(buf);
      if (!link_if.recv_msg(link_port, &tick, &from, buf, &len))
      {
         if (len == 0)
            break;
         /* Longer than any lynx-comlynx message: not ours. */
         link_if.recv_msg(link_port, NULL, NULL, NULL, NULL);
         continue;
      }
      if (len == LINK_MSG_SIZE && buf[0] == LINK_MSG_BYTE)
         inbox_put(buf[2] | (buf[3] << 8), tick, from, get32(&buf[4]), get32(&buf[8]));
   }
}

static void refresh_peers(void)
{
   unsigned count = 0;
   int id = link_if.peers(link_port, &count);
   uint32 was = peers;

   peers = (id < 0) ? 0 : count;
   self = id < 0 ? 0 : id;
   if (peers != was)
   {
      set_mikey_cable();
      say(RETRO_LOG_INFO, "ComLynx: %u machine(s) on the wire, this one is %d\n",
          peers, id);
   }
}

/* Publish `local`, promise a grain beyond it, and ask for `request`, never past
 * the promise or this run's end. Then take every message now receivable. */
static void advance(uint64_t local, uint64_t request)
{
   if (promise < local + LINK_GRAIN)
      promise = local + LINK_GRAIN;
   if (request > promise)
      request = promise;
   if (request > frame_end)
      request = frame_end;
   grant = link_if.advance(link_port, local, promise, request, NULL);
   pump();
}

/* Where the port stands: the clock, or the grant if the last instruction
 * ran past it, which counts as having stopped there. */
static uint64_t stand(void)
{
   return (grant != RETRO_LINK_UNBOUNDED && now > grant) ? grant : now;
}

/* Before the next instruction: make sure it starts below the grant. */
static void hold_to_grant(void)
{
   while (now < frame_end && grant != RETRO_LINK_UNBOUNDED && now >= grant)
      advance(stand(), stand() + LINK_GRAIN);
}

static uint64_t latch_tick(unsigned i)
{
   uint64_t start = inbox_stamp[i] - inbox_lead[i];
   uint64_t stop = start + inbox_len[i];
   return stop > inbox_stamp[i] ? stop : inbox_stamp[i];
}

/* Hand Mikey every frame whose stop bit this unit has reached. */
static void latch_frames(void)
{
   while (inbox_count)
   {
      uint64_t at = latch_tick(0);
      uint16 wire = inbox[0];
      bool brk = (inbox[0] & 0x8000) != 0;
      unsigned n = 1;

      if (now < at)
         break;
      /* Past the grant by an instruction: what is stamped between the grant
       * and the stop bit may not be in yet. The next advance brings it. */
      if (grant != RETRO_LINK_UNBOUNDED && grant < at)
         break;
      while (n < inbox_count && inbox_stamp[n] < at)
      {
         wire &= inbox[n];
         brk = brk || (inbox[n] & 0x8000);
         n++;
      }
      if (brk)
         wire = 0x8000;
      lynxie->mMikie->ComLynxRxWire(wire);
      inbox_drop(n);
   }
}

void lynx_link_ran(void)
{
   now += pending();
   last_cycle = gSystemCycleCount;
   if (!link_port)
      return;
   hold_to_grant();
   latch_frames();
}

void lynx_link_frame_begin(void)
{
   if (!link_port)
      return;
   now += pending();
   last_cycle = gSystemCycleCount;
   /* Only a state from another session can leave the clock outside this
    * run's span; start the span where the machine stands. */
   if (now < edge || now - edge >= span)
      edge = now;
   frame_end = edge + span;
   advance(edge, edge);
   refresh_peers();
   hold_to_grant();
   latch_frames();
}

bool lynx_link_frame_running(void)
{
   return now + pending() < frame_end;
}

uint32 lynx_link_room(void)
{
   uint64_t at = now + pending();
   uint64_t stop = frame_end;
   if (grant != RETRO_LINK_UNBOUNDED && grant < stop)
      stop = grant;
   if (stop <= at)
      return 0;
   return stop - at > 0x40000000u ? 0x40000000u : (uint32)(stop - at);
}

void lynx_link_frame_end(void)
{
   if (!link_port)
      return;
   /* An instruction that ran past the grant may have finished the span; the
    * port stands at the grant until the peers let it reach the end. */
   while (grant != RETRO_LINK_UNBOUNDED && grant < frame_end)
      advance(grant, frame_end);
   advance(frame_end, frame_end);
   edge = frame_end;
}

int lynx_link_state_action(StateMem *sm, int load, int data_only)
{
   SFORMAT LinkRegs[] =
   {
      SFVARN(now, "now"),
      SFVARN(span, "span"),
      SFVARN(edge, "edge"),
      SFVARN(frame_end, "frame_end"),
      SFVARN(promise, "promise"),
      SFVARN(grant, "grant"),
      SFVARN(peers, "peers"),
      SFVARN(self, "self"),
      SFVARN(inbox_count, "inbox_count"),
      SFARRAY16N(inbox, INBOX_MAX, "inbox"),
      SFARRAY64N(inbox_stamp, INBOX_MAX, "inbox_stamp"),
      SFARRAY32N(inbox_len, INBOX_MAX, "inbox_len"),
      SFARRAY32N(inbox_lead, INBOX_MAX, "inbox_lead"),
      SFARRAYN(inbox_from, INBOX_MAX, "inbox_from"),
      SFEND
   };
   int ret = MDFNSS_StateAction(sm, load, data_only, LinkRegs, "LINK", true);

   if (load)
   {
      if (inbox_count > INBOX_MAX)
         inbox_count = INBOX_MAX;
      last_cycle = gSystemCycleCount;
      if (link_port)
         set_mikey_cable();
   }
   return ret;
}
