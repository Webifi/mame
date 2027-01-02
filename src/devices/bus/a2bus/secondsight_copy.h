// license:BSD-3-Clause
#ifndef MAME_BUS_A2BUS_SECONDSIGHT_COPY_H
#define MAME_BUS_A2BUS_SECONDSIGHT_COPY_H
#pragma once

// U17 copy controller, an 18CV8 whose logic nobody has read out.
// CATCH clocks the external latches independently of this controller.
// Never queue bytes here.
struct secondsight_copy_controller
{
	// Guess: it requests the bus at the first PHI edge after CATCH, and /WR
	// starts at the first PHI edge after BUSACK and lasts two PHI. Two PHI are
	// the shortest pulse that gives the SRAM its 60ns, and a copy must end
	// before the next one comes, so the chip can't be much slower
	// (07-glue-logic, "Copy timing budget"). Each PHI more takes one PHI from
	// the Z180 for each byte that the Apple writes to its screen.
	static constexpr unsigned sync_stages = 1;
	static constexpr unsigned write_start_stages = 1;
	static constexpr unsigned write_phi = 2;
	// Guess: while it is busy, it remembers one CATCH, and more than one gives
	// one copy. This matters only if an access of the Z180 waits so long that
	// the next byte comes before the copy of the last one. A chip that forgets
	// the CATCH then leaves an old byte on the card's screen.
	static constexpr bool catch_while_busy = true;
	// U15 Z180 memory decoder has no read/write input, so reads and writes get
	// the same count.
	// Guess: three waits. Nobody has read this chip's logic out either. Three
	// is the smallest count that is enough for the Oak's slowest write at
	// 18MHz: with two, 6ns are missing (05-z180, "Wait states"). Four also
	// work. Then each write, and each read from the Oak's read cache, needs one
	// PHI more, and drawing the Apple's screen takes about 2% longer.
	static constexpr unsigned forced_memory_waits = 3;
	// Guess: after a CATCH during /WR, the byte written at /WR's falling edge
	// stays, and the new one gets its own pulse. On a real card the address
	// then changes under /WR, so it can also write a wrong byte.
	static constexpr bool retain_write_at_start = true;
	enum class phase : u8 { idle, synchronize, busack, write_start, write_end };
	enum class action { request, write, release };
	phase state = phase::idle;
	bool pending = false;
	attotime deadline = attotime::never;

	bool active() const { return state != phase::idle; }
	void capture(attotime next_phi, attotime phi)
	{
		if (state != phase::idle && !catch_while_busy)
			return;
		pending = true; // one edge latch; later CATCH overwrites the external latches
		if (state == phase::idle)
		{
			state = phase::synchronize;
			deadline = next_phi + phi * (sync_stages - 1);
		}
	}
	void grant(attotime next_phi, attotime phi)
	{
		if (state == phase::busack)
		{
			state = phase::write_start;
			deadline = next_phi + phi * (write_start_stages - 1);
		}
	}
	action tick(attotime next_phi, attotime phi)
	{
		switch (state)
		{
		case phase::synchronize:
			state = phase::busack;
			deadline = attotime::never;
			return action::request;
		case phase::write_start:
			state = phase::write_end;
			pending = false;
			deadline += phi * write_phi;
			return action::write;
		case phase::write_end:
			state = phase::idle;
			deadline = attotime::never;
			if (pending)
				capture(next_phi, phi);
			return action::release;
		default:
			throw emu_fatalerror("U17 copy controller clock without a pending edge");
		}
	}
};
ALLOW_SAVE_TYPE(secondsight_copy_controller::phase);
#endif
