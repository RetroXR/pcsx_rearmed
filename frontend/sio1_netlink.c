/*
 * (C) 2026 PCSX-ReARMed contributors
 *
 * This work is licensed under the terms of the GNU GPL version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include <stdlib.h>
#include <stddef.h>
#include <string.h>

#include "sio1_netlink.h"
#include "../libpcsxcore/psxcommon.h"
#include "../libpcsxcore/r3000a.h"
#include "../libpcsxcore/sio1.h"
#include "../libpcsxcore/psxcounters.h"

/* Peers whose protocol id differs are never joined, which is what keeps this
 * cable out of a socket meant for something else. */
#define NETLINK_PROTOCOL "psx-sio"

/* A link cable has two ends. The bus is protocol-agnostic and would happily
 * join a third console; refusing it here is cheaper than working out what a
 * three-way null modem would even mean. */
#define NETLINK_MAX_PEERS 2

/* Bus message, packed by hand. Both ends are the same build today, but
 * protocol_id exists so that something else could speak this later, and by then
 * a shared struct layout would be an assumption nobody remembers making. */
enum {
	NL_BYTE = 1,   /* one byte off the wire, stamped when it finishes arriving */
	NL_LINES       /* the sender's DTR and RTS, stamped at its commit horizon */
};
#define NL_MSG_SIZE 8

/* Local line bits, as CTRL orders them. The cable crosses both pairs, so a
 * peer's DTR is read as DSR here and its RTS as CTS. */
#define NL_DTR 1
#define NL_RTS 2

/* Events waiting for this console's clock to reach them.
 *
 * Everything the bus hands over is held here rather than applied on arrival.
 * The bus delivers a message as soon as it exists, which is up to a commit
 * horizon before the moment it is stamped for, and WHEN it arrives depends on
 * how two emulation threads happened to interleave. Releasing by tick instead
 * makes the moment a peer's byte lands a function of emulated time alone, which
 * is what rollback and lockstep multiplayer need it to be.
 *
 * How deep is a question about the fastest link a game asks for, not about how
 * many bytes look like a lot. A console announces a horizon and then runs to
 * it, so everything it puts on the wire inside that window arrives here in one
 * drain, and the count is the horizon divided by a byte's time. WipEout runs
 * the port at 176 cycles a byte and starts its first burst out of a lull,
 * whose horizon is PSXCLK/2000: ninety-six bytes into a queue sized by the
 * belief that a byte occupies the wire for far longer than the horizon, which
 * at that baud rate is the wrong way round.
 *
 * The depth is not what makes this safe, though, since a faster game would
 * want a deeper one. What makes it safe is that a full queue stops taking
 * messages off the bus instead of throwing them away -- see nl_drain. */
#define NL_PENDING_MAX 256

struct nl_event {
	uint64_t tick;
	/* Arrival order, which is what settles a tie.
	 *
	 * Two bytes can carry the SAME tick: the rendezvous interval has a floor,
	 * so at a fast enough baud rate more than one byte's time fits inside it,
	 * and everything a console originates in that window is stamped no earlier
	 * than the horizon it has already promised. Ordering by tick alone then
	 * leaves the tie to whatever the queue happens to look like, and a serial
	 * port that hands its bytes over in the wrong order is not a serial port. */
	uint64_t seq;
	u8 type;
	u8 value;
	/* Set on a line announcement by a console that has not heard the other
	 * one's lines yet, and cleared once it has. It is what lets a console ask
	 * a second time: the answer to an announcement is one announcement back,
	 * so without a way to say "I still cannot hear you" a console that lost
	 * the reply has no way to ask for another and no reason to expect one. */
	u8 want;
};

static const struct retro_link_interface *nl_link;
static retro_link_port_t *nl_handle;

static int nl_attached;

static int nl_self_id;
static unsigned nl_peers;

/* A monotonic 64-bit clock accumulated from psxRegs.cycle.
 *
 * psxRegs.cycle is 32 bits and wraps roughly every two minutes of emulated
 * time, which the bus would read as the console jumping four billion cycles
 * backwards. It also restarts at a reset and moves arbitrarily at a state load.
 * Only forward steps are accumulated, so the figure published to the bus can
 * never go back however the counter behind it moves. */
static u32 nl_last_raw;
static int nl_have_raw;
static uint64_t nl_now;

/* The furthest tick published as this console's commit horizon. Nothing may be
 * stamped before it, because peers have already been allowed to run there. */
static uint64_t nl_safe;

/* The last tick a BYTE was stamped for, and how long that byte occupied the
 * wire.
 *
 * Two jobs, and the second one is the one a game notices. A byte originated
 * while the rendezvous interval is coarse waits for the horizon already
 * promised; the next byte, sent once the interval has gone fine, would carry an
 * earlier tick and overtake it, so a stamp never goes backwards.
 *
 * But not going backwards is not enough. A console that starts a long transmit
 * out of an idle port has its whole first burst clamped to that one horizon --
 * eighty bytes landing on a single tick, into a FIFO eight deep, and the
 * receiving game sees one byte and an overrun where a stream should have been.
 * Bytes leave a serial port one byte-time apart and arrive that way, so a stamp
 * is also never closer to the last one than the byte it carries is long. */
static uint64_t nl_last_stamp;
static u32 nl_last_span;

static u8 nl_lines;
static int nl_lines_published;
static u8 nl_peer_lines;
static int nl_peer_lines_seen;

/* The frame being run, in this console's link ticks.
 *
 * Group rollback stops every cabled console at every frame edge, and a frame
 * edge is only one instant on the wire if nothing about a frame reaches past
 * it. So the port never asks the bus for more than the frame (a peer already
 * stopped at the edge could never grant it), a byte stamped past the edge
 * waits for the next frame (the peer has not said what comes after the edge
 * yet, so whether it has arrived is a matter of thread timing), and at the edge
 * this console promises a little way into the next frame, which covers the
 * instructions a CPU runs past the stop before it notices. The frames
 * themselves already line up: every PlayStation frame is the same number of
 * cycles, and a cable joins at an edge. */
#define NL_EDGE_MARGIN 8192

/* How far the bus has let this console run, or ~0 when nothing bounds it.
 *
 * A byte may land only up to here. The CPU overshoots its scheduled
 * rendezvous by an instruction, or by a whole block under a recompiler, and a
 * register read in that overshoot used to land anything due by the current
 * cycle -- but a byte due past the grant may not be on the bus yet, and
 * whether it is depends on how far the other emulation thread has got. Two
 * schedules of the same inputs (a group stopped at every frame edge, and two
 * consoles in plain lockstep) then saw the byte a poll apart. */
static uint64_t nl_granted = ~(uint64_t)0;
static int nl_in_frame;
static int nl_frame_edges = 1;
static uint64_t nl_frame_end;

static struct nl_event nl_pending[NL_PENDING_MAX];
static unsigned nl_pending_count;
static uint64_t nl_next_seq;

static uint64_t nl_clock(void)
{
	u32 raw = psxRegs.cycle;
	s32 delta;

	if (!nl_have_raw) {
		nl_have_raw = 1;
		nl_last_raw = raw;
		return nl_now;
	}

	delta = (s32)(raw - nl_last_raw);
	nl_last_raw = raw;
	if (delta > 0)
		nl_now += (u32)delta;
	return nl_now;
}

static void nl_send(uint64_t tick, u8 type, u8 value, u8 want)
{
	u8 msg[NL_MSG_SIZE];

	if (!nl_attached)
		return;
	if (tick < nl_safe)
		tick = nl_safe;
	if (tick < nl_last_stamp)
		tick = nl_last_stamp;
	nl_last_stamp = tick;

	memset(msg, 0, sizeof(msg));
	msg[0] = type;
	msg[1] = (u8)nl_self_id;
	msg[4] = value;
	msg[5] = want;
	nl_link->send_msg(nl_handle, tick, RETRO_LINK_BROADCAST, msg, sizeof(msg));
}

/* Advance to `request`, and not a tick short of it.
 *
 * The bus may hand back less than was asked for, when a message or a cable
 * change arrives while this console is waiting. What that says is only that
 * something happened on another emulation thread at some moment, and a port
 * that acted on it -- polling again sooner, say -- would take its next event at
 * a cycle chosen by thread timing. Two runs of the same inputs, or a rollback
 * and the lockstep run it has to reproduce, then part ways. So the early return
 * is taken only to drain the queue (which lands nothing: bytes land by their
 * tick) and the port goes straight back to waiting for what it asked. */
static void nl_drain(void);

static uint64_t nl_advance_to(uint64_t now, uint64_t request)
{
	for (;;) {
		uint32_t wake_flags = RETRO_LINK_WAKE_NONE;
		uint64_t grant = nl_link->advance(nl_handle, now, nl_safe, request, &wake_flags);

		if (grant == RETRO_LINK_UNBOUNDED || grant >= request ||
		    (wake_flags & RETRO_LINK_WAKE_DETACHED)) {
			nl_granted = (grant == RETRO_LINK_UNBOUNDED ||
				(wake_flags & RETRO_LINK_WAKE_DETACHED)) ? ~(uint64_t)0 : grant;
			return grant;
		}
		nl_drain();
	}
}

static void nl_publish_lines(void)
{
	nl_lines_published = 1;
	nl_send(nl_clock(), NL_LINES, nl_lines, (u8)!nl_peer_lines_seen);
}

static void nl_forget_peer(void)
{
	nl_pending_count = 0;
	nl_peer_lines = 0;
	nl_peer_lines_seen = 0;
	nl_lines_published = 0;
	sio1SetPeerLines(0, 0);
}

static void nl_refresh_peers(void)
{
	unsigned was = nl_peers;
	unsigned count = 0;
	int id;

	if (!nl_attached) {
		nl_peers = 0;
		nl_self_id = 0;
		if (was >= 2)
			nl_forget_peer();
		return;
	}

	id = nl_link->peers(nl_handle, &count);
	if (id < 0 || count > NETLINK_MAX_PEERS) {
		if (count > NETLINK_MAX_PEERS)
			SysPrintf("sio1: %u consoles on the link; a PlayStation cable joins %d\n",
				count, NETLINK_MAX_PEERS);
		nl_self_id = 0;
		nl_peers = 0;
	}
	else {
		nl_self_id = id;
		nl_peers = count;
	}

	if (nl_peers == was)
		return;

	if (nl_peers < 2) {
		nl_forget_peer();
		return;
	}

	/* A cable has just been seated. Whatever either console heard before is
	 * from a bus that no longer exists, so both ends start listening again. */
	nl_peer_lines_seen = 0;
	nl_peer_lines = 0;
	sio1SetPeerLines(0, 0);
}

static void nl_queue(uint64_t tick, u8 type, u8 value, u8 want)
{
	if (nl_pending_count >= NL_PENDING_MAX) {
		SysPrintf("sio1: link backlog full, dropping\n");
		return;
	}
	nl_pending[nl_pending_count].tick = tick;
	nl_pending[nl_pending_count].seq = nl_next_seq++;
	nl_pending[nl_pending_count].type = type;
	nl_pending[nl_pending_count].value = value;
	nl_pending[nl_pending_count].want = want;
	nl_pending_count++;
}

static void nl_apply(const struct nl_event *ev)
{
	switch (ev->type) {
	case NL_BYTE:
		sio1Receive(ev->value);
		break;
	case NL_LINES: {
		/* Answer if this console has not heard the peer before, or if the peer
		 * says it has not heard this one. Hearing from the peer is proof that
		 * it has a timeline for a message to be placed on, which is exactly
		 * what an earlier announcement of ours may have lacked.
		 *
		 * Both conditions terminate: each console asks only while it is deaf,
		 * and an answer carries the flag clear, so a pair settles after one
		 * exchange instead of greeting each other for the rest of the session.
		 * Answering only the FIRST one does not, and the difference is a
		 * console booted second with the lead already in. */
		int answer = !nl_peer_lines_seen || ev->want;

		nl_peer_lines = ev->value;
		nl_peer_lines_seen = 1;
		/* Crossed: the peer's DTR arrives here as DSR, its RTS as CTS. */
		sio1SetPeerLines(!!(nl_peer_lines & NL_DTR), !!(nl_peer_lines & NL_RTS));

		if (answer)
			nl_publish_lines();
		break;
	}
	}
}

/* Hand over everything whose moment has come, oldest first.
 *
 * Scanned for the earliest rather than taken off the front, because the two
 * kinds of message are not stamped alike: a byte is stamped a whole byte-time
 * out and a line change only a commit horizon out, so a line change published
 * after a byte can be due before it. */
static void nl_release(void)
{
	uint64_t now = nl_clock();

	if (now > nl_granted)
		now = nl_granted;

	for (;;) {
		unsigned i, best = NL_PENDING_MAX;

		for (i = 0; i < nl_pending_count; i++) {
			if (nl_pending[i].tick > now)
				continue;
			if (nl_in_frame && nl_pending[i].tick > nl_frame_end)
				continue;
			if (best == NL_PENDING_MAX ||
			    nl_pending[i].tick < nl_pending[best].tick ||
			    (nl_pending[i].tick == nl_pending[best].tick &&
			     nl_pending[i].seq < nl_pending[best].seq))
				best = i;
		}
		if (best == NL_PENDING_MAX)
			return;

		{
			struct nl_event ev = nl_pending[best];
			nl_pending[best] = nl_pending[--nl_pending_count];
			nl_apply(&ev);
		}
	}
}

static void nl_drain(void)
{
	u8 msg[NL_MSG_SIZE];
	uint64_t tick;
	unsigned from;
	size_t len = sizeof(msg);

	/* Only while there is somewhere to put it.
	 *
	 * A message taken off the bus and then dropped is gone; one left on the bus
	 * is still there at the next drain, and the bus holds it for as long as it
	 * takes. So a full queue becomes back-pressure rather than loss, which is
	 * the difference between a slow link and a broken one: the byte a game is
	 * waiting for is exactly the byte it never gets, and what a player sees is
	 * a handshake that completes and then goes nowhere.
	 *
	 * Nothing is held up by waiting. This console cannot fall more than its own
	 * horizon behind the peer, and every byte released frees a slot, so a queue
	 * that is full now is not full for long. */
	while (nl_pending_count < NL_PENDING_MAX) {
		len = sizeof(msg);
		if (!nl_link->recv_msg(nl_handle, &tick, &from, msg, &len))
			break;
		if (len == NL_MSG_SIZE && (msg[0] == NL_BYTE || msg[0] == NL_LINES))
			nl_queue(tick, msg[0], msg[4], msg[5]);
	}
}

/* ── the driver libpcsxcore sees ──────────────────────────────────────────── */

static void nl_drv_lines(int dtr, int rts)
{
	u8 was = nl_lines;

	nl_lines = (dtr ? NL_DTR : 0) | (rts ? NL_RTS : 0);
	if (nl_lines != was || !nl_lines_published)
		nl_publish_lines();
}

static void nl_drv_tx(unsigned char data, u32 cycles)
{
	/* Stamped when the byte finishes arriving, not when it left. The receiving
	 * console clocks it in over the same number of bit-times the sender clocks
	 * it out, so that is the moment its own RX FIFO fills. */
	uint64_t land = nl_clock() + cycles;

	/* And never less than a byte after the one before it, however far the
	 * horizon pushed that one out. A wire carries one byte at a time. */
	if (nl_last_span && land < nl_last_stamp + nl_last_span)
		land = nl_last_stamp + nl_last_span;
	nl_last_span = cycles;

	nl_send(land, NL_BYTE, data, 0);
}

static u32 nl_drv_poll(u32 grain, u32 horizon)
{
	uint64_t now, grant;

	if (!nl_attached)
		return grain;

	now = nl_clock();
	/* Never back. A horizon is a promise the peers have already run on -- the
	 * one made at a frame edge reaches well past what a poll would promise --
	 * and a byte stamped under a promise taken back lands at a tick the other
	 * console may already have passed, so where it lands depends on which
	 * emulation thread got where first. */
	if (now + horizon > nl_safe)
		nl_safe = now + horizon;

	/* Published before reading, because a peer parked on this console's horizon
	 * cannot move until it has been told the horizon moved, and it may be
	 * holding the very message this console is about to want.
	 *
	 * And before anything is SENT, because this call is what anchors the
	 * timeline the bus places a message on. A cable being seated re-anchors
	 * every console on it, and a message put on the wire between that moment
	 * and this console's next rendezvous carries an offset from an origin that
	 * has been thrown away. */
	{
		uint64_t request = now + grain;

		if (nl_in_frame && request > nl_frame_end)
			request = nl_frame_end > now ? nl_frame_end : now;
		grant = nl_advance_to(now, request);
	}

	nl_refresh_peers();

	/* Keep saying where the lines are until the other console answers.
	 *
	 * One announcement is not enough, and the reason is worth stating: the bus
	 * cannot place a message on a peer that has not published its own position
	 * yet, so it drops it. Both consoles re-anchor the instant a cable is
	 * seated, so whichever of them notices first announces into exactly that
	 * gap and is heard by nobody. It then has no reason to try again -- the
	 * membership it is watching did not change -- and that console's DTR is
	 * never seen, so the game on the other end sits reading DSR low with a
	 * cable plugged in and a peer count of two. */
	if (nl_peers >= 2 && !nl_peer_lines_seen)
		nl_publish_lines();

	nl_drain();
	nl_release();

	if (grant != RETRO_LINK_UNBOUNDED && grant > now && grant - now < (uint64_t)grain)
		return (u32)(grant - now);
	return grain;
}

static void nl_drv_sync(void)
{
	/* No bus call: a register read must not become a rendezvous. This only lets
	 * a byte already taken off the wire land at the cycle it was due rather than
	 * at the next poll, which matters because a game polls STAT far more often
	 * than the port meets the other console. */
	nl_release();
}

static void nl_drv_forget_peer(void)
{
	nl_peer_lines = 0;
	nl_peer_lines_seen = 0;
	nl_lines_published = 0;
}

static void nl_drv_reanchor(void)
{
	nl_have_raw = 0;
	nl_pending_count = 0;
	nl_lines_published = 0;
	nl_peer_lines = 0;
	/* And this console is deaf again, which is the whole point of saying so.
	 *
	 * The reset that follows memsets the port, so the peer's DSR and CTS go
	 * with it. A console hears the other one's lines whenever the other one
	 * happens to announce them, and if that lands before this console's own
	 * port has been reset -- which is most of a boot, and certain for the
	 * console switched on SECOND, whose peer is already up and announcing --
	 * the level is wiped a moment later. Leaving this flag set meant the
	 * console believed it had heard, so it never asked again and the peer had
	 * no reason to repeat: DSR low for the rest of the session, with a lead in
	 * the socket and two peers on the bus. Pulling the plug and putting it
	 * back is what a player finds, because that clears the same flag. */
	nl_peer_lines_seen = 0;
}

static int nl_drv_connected(void)
{
	return nl_peers >= 2;
}

/* This end of the cable, in a savestate.
 *
 * A rollback over a cabled pair rewinds both consoles AND the bus between them
 * to one frame, and the bus's half -- what it has not delivered yet, and where
 * each end stood -- is the frontend's to put back. This is the rest: what this
 * console has already taken off the wire but not yet let land, the clock the
 * stamps are measured on, and the horizon it has promised. Leave any of it out
 * and the replay lands a byte at a different cycle than the first run did.
 *
 * The clock comes back verbatim, which can be BEHIND what the bus last heard
 * from this console: a state loaded by hand on one console of a cabled pair.
 * The bus notices that and re-aligns the wire the way it does when a cable is
 * seated, so it is not this driver's job to hide it.
 *
 * Fixed-width fields in a zeroed struct, so that two saves of the same moment
 * are the same bytes. The handle and the attachment are not saved: they are the
 * frontend's live objects, not state. */
#define NL_STATE_MAGIC   0x4b4e4c4e /* "NLNK" */
#define NL_STATE_VERSION 3

struct nl_saved_event {
	uint64_t tick;
	uint64_t seq;
	u8 type, value, want, pad[5];
};

struct nl_state {
	u32 magic;
	u32 version;
	uint64_t now;
	uint64_t safe;
	uint64_t last_stamp;
	uint64_t next_seq;
	u32 last_raw;
	u32 last_span;
	u32 peers;
	s32 self_id;
	u32 pending_count;
	u8 have_raw;
	u8 lines;
	u8 lines_published;
	u8 peer_lines;
	u8 peer_lines_seen;
	u8 in_frame;
	u8 pad[6];
	struct nl_saved_event pending[NL_PENDING_MAX];
	uint64_t frame_end;   /* version 2 */
	uint64_t granted;     /* version 3 */
};

static u32 nl_drv_state_size(void)
{
	return sizeof(struct nl_state);
}

static void nl_drv_save(void *buf)
{
	struct nl_state *st = buf;
	unsigned i;

	memset(st, 0, sizeof(*st));
	st->magic = NL_STATE_MAGIC;
	st->version = NL_STATE_VERSION;
	st->now = nl_now;
	st->safe = nl_safe;
	st->last_stamp = nl_last_stamp;
	st->next_seq = nl_next_seq;
	st->last_raw = nl_last_raw;
	st->last_span = nl_last_span;
	st->peers = nl_peers;
	st->self_id = nl_self_id;
	st->pending_count = nl_pending_count;
	st->have_raw = (u8)nl_have_raw;
	st->lines = nl_lines;
	st->lines_published = (u8)nl_lines_published;
	st->peer_lines = nl_peer_lines;
	st->peer_lines_seen = (u8)nl_peer_lines_seen;
	st->in_frame = (u8)nl_in_frame;
	st->frame_end = nl_frame_end;
	st->granted = nl_granted;
	for (i = 0; i < nl_pending_count; i++) {
		st->pending[i].tick = nl_pending[i].tick;
		st->pending[i].seq = nl_pending[i].seq;
		st->pending[i].type = nl_pending[i].type;
		st->pending[i].value = nl_pending[i].value;
		st->pending[i].want = nl_pending[i].want;
	}
}

static int nl_drv_load(const void *buf, u32 size)
{
	const struct nl_state *st = buf;
	unsigned i;

	/* Version 1 is the same layout short of frame_end, and was only ever
	 * written between frames. */
	if (size < offsetof(struct nl_state, frame_end) || st->magic != NL_STATE_MAGIC ||
	    st->pending_count > NL_PENDING_MAX)
		return 0;
	if (st->version == 1)
		nl_in_frame = 0, nl_frame_end = 0, nl_granted = ~(uint64_t)0;
	else if (st->version == 2 && size >= offsetof(struct nl_state, granted))
		nl_in_frame = st->in_frame, nl_frame_end = st->frame_end, nl_granted = ~(uint64_t)0;
	else if (st->version == NL_STATE_VERSION && size == sizeof(*st))
		nl_in_frame = st->in_frame, nl_frame_end = st->frame_end, nl_granted = st->granted;
	else
		return 0;

	nl_now = st->now;
	nl_safe = st->safe;
	nl_last_stamp = st->last_stamp;
	nl_next_seq = st->next_seq;
	nl_last_raw = st->last_raw;
	nl_last_span = st->last_span;
	nl_peers = st->peers;
	nl_self_id = st->self_id;
	nl_have_raw = st->have_raw;
	nl_lines = st->lines;
	nl_lines_published = st->lines_published;
	nl_peer_lines = st->peer_lines;
	nl_peer_lines_seen = st->peer_lines_seen;
	nl_pending_count = st->pending_count;
	for (i = 0; i < nl_pending_count; i++) {
		nl_pending[i].tick = st->pending[i].tick;
		nl_pending[i].seq = st->pending[i].seq;
		nl_pending[i].type = st->pending[i].type;
		nl_pending[i].value = st->pending[i].value;
		nl_pending[i].want = st->pending[i].want;
	}
	return 1;
}

static const struct sio1_driver nl_driver = {
	nl_drv_lines,
	nl_drv_tx,
	nl_drv_poll,
	nl_drv_sync,
	nl_drv_reanchor,
	nl_drv_forget_peer,
	nl_drv_connected,
	nl_drv_state_size,
	nl_drv_save,
	nl_drv_load,
};

/* ── attach and detach ────────────────────────────────────────────────────── */

/* A rendezvous at the edge itself. Everything any peer has stamped up to here
 * is on the bus once this returns, so it is all drained before the frame runs:
 * what is already in hand at the start of a frame is a function of the frame,
 * not of how far the other emulation thread had got. */
static void nl_edge(uint64_t promise)
{
	uint64_t now = nl_clock();

	if (promise > nl_safe)
		nl_safe = promise;
	nl_advance_to(now, now);
	nl_refresh_peers();
	if (nl_peers >= 2 && !nl_peer_lines_seen)
		nl_publish_lines();
	nl_drain();
}

void sio1NetlinkSetFrameEdges(int on)
{
	nl_frame_edges = on ? 1 : 0;
	if (!nl_frame_edges)
		nl_in_frame = 0;
}

void sio1NetlinkFrameBegin(void)
{
	uint64_t now;

	if (!nl_attached || !nl_frame_edges)
		return;
	now = nl_clock();
	nl_edge(now);
	nl_frame_end = now + (u32)(psxRcntFrameEndCycle() - psxRegs.cycle);
	nl_in_frame = 1;
	nl_release();
}

void sio1NetlinkFrameEnd(void)
{
	if (!nl_attached || !nl_frame_edges)
		return;
	nl_in_frame = 0;
	nl_edge(nl_frame_end + NL_EDGE_MARGIN);
}

void sio1NetlinkAttach(const struct retro_link_interface *link, unsigned port)
{
	if (nl_attached || !link)
		return;

	nl_link = link;

	nl_handle = link->attach(port, NETLINK_PROTOCOL, PSXCLK);
	if (!nl_handle) {
		SysPrintf("sio1: the frontend refused a link on port %u\n", port);
		nl_link = NULL;
		return;
	}

	nl_attached = 1;
	nl_have_raw = 0;
	nl_now = 0;
	nl_safe = 0;
	nl_pending_count = 0;
	nl_next_seq = 0;
	nl_last_stamp = 0;
	nl_last_span = 0;
	nl_granted = ~(uint64_t)0;
	nl_lines = 0;
	nl_lines_published = 0;
	nl_peer_lines = 0;
	nl_peers = 0;
	nl_self_id = 0;

	sio1SetDriver(&nl_driver);
	SysPrintf("sio1: link cable attached to port %u\n", port);
}

void sio1NetlinkDetach(void)
{
	sio1SetDriver(NULL);

	if (nl_attached) {
		nl_link->detach(nl_handle);
		nl_attached = 0;
		nl_handle = NULL;
	}
	nl_link = NULL;
	nl_pending_count = 0;
	nl_peers = 0;
}
