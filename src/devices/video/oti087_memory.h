// license:BSD-3-Clause
#ifndef MAME_VIDEO_OTI087_MEMORY_H
#define MAME_VIDEO_OTI087_MEMORY_H
#pragma once

// Shared DRAM service, evaluated only on a CPU/DMA request. OTI-087 p56:
// 40MHz MCLK, random cycle 7, RAS 4, precharge 3, page cycle 2, CBR
// setup 1. Oak does not describe how the chip shares the DRAM, but other
// facts show it:
// - The display FIFO has 16 words of 32 bits: its level in ext20 goes from
//   0 to 15 (p41), and the DRAM has 32 data lines.
// - While the FIFO has space, the DRAM reads the next display word. A CPU
//   access waits only for the word in progress, unless the FIFO has fewer
//   words than the minimum in ext20: then the DRAM first reads up to that
//   minimum. IBM and VLSI describe this for their chips with such a minimum
//   (US patents 5617118, Fig. 4, and 5319388).
// - A CPU access waits for no more than one refresh cycle. If it waited for
//   all of a line, the card would lose screen copies (07-glue-logic, "Copy
//   timing budget").
// Comments that start with "Guess:" mark what no source tells, and say how
// much depends on it.
struct oti087_memory_timing
{
	static constexpr unsigned mclk_hz = 40'000'000;
	static constexpr s64 clock_as = ATTOSECONDS_PER_SECOND / mclk_hz;
	static constexpr unsigned random_cycle = 7, ras_data = 4, precharge = 3, page_cycle = 2;
	static constexpr unsigned refresh_setup = 1;
	// From the DRAM's data to the CPU's bus.
	// Guess: one clock, for a register at the chip's output. Without it, an
	// average read needs 0.4 wait states less.
	static constexpr unsigned read_pipeline = 1;
	// Guess: a command waits for the second DRAM clock. A signal from another
	// clock usually goes through two flip-flops, so that it is stable. With a
	// third one, an average read needs 0.4 wait states more.
	static constexpr unsigned accept_edges = 2;
	// Guess: read cache and write cache have one word of 32 bits each, as
	// wide as the DRAM, and each write empties the read cache. Oak does not
	// give their size (p5). A larger read cache saves waits when a program
	// reads one address after the other, but the firmware draws the Apple's
	// screen with this cache off. A cached write goes to the DRAM as soon as
	// the DRAM is free. A larger write cache saves almost nothing, because the
	// DRAM is faster than the Z180's writes.
	static constexpr unsigned cache_bytes = 4;
	// Guess: the chip starts to fill the FIFO together with the horizontal
	// blanking, as Intel's 82786 does (US patent 4855813), and does the
	// refresh cycles last. An early fill leaves the CPU the most time. If the
	// chip starts later, the waits stay almost the same, but the next line can
	// still show a byte, a start address or a pitch that the CPU writes early
	// in the blanking. Here such a change shows one line later.
	static constexpr unsigned fifo_words = 16;
	// The two crystals have another distance after each power-on. A fixed one
	// makes each run the same.
	static constexpr unsigned reset_phase_ns = 7;
	// Delays of a command to the Oak (Z180 and U29 gate), of IOCHRDY's rise,
	// and of the U15 Z180 memory decoder; UM0050 tWS = 15ns.
	// Guess: 14ns for the rise. Resistor R32 pulls IOCHRDY high. It is 2K on
	// some cards, as here, and 10K on others, where an average read needs one
	// wait state more. The board's tracks add time that is not counted.
	static constexpr unsigned command_delay_ns = 35, rise_ns = 14, decoder_ns = 10, setup_ns = 15;

	// All service timestamps are edges of the independently running MCLK.
	s64 busy = 0, line = 0, active_as = 0, word_as = clock_as * 8;
	s64 write_start = 0, write_end = 0, read_end = 0;
	u32 words = 0, served = 0, read_tag = ~u32(0), write_tag = ~u32(0);
	u32 refresh_pending = 0;
	u8 write_mask = 0;
	bool display_open = false, refresh_open = false;
	// The display words of a line come from an open page. If false, each one
	// needs a whole random cycle.
	bool display_paged = true;

	// Clocks of a display word, and how many more if it opens a page
	s64 word_cycle() const { return display_paged ? page_cycle : random_cycle; }
	s64 open_cycle() const { return display_paged && !display_open ? ras_data - page_cycle : 0; }

	static s64 ceil_clock(s64 atto) { return atto / clock_as + (atto % clock_as > 0); }
	static s64 edge(attotime t) { return s64(t.seconds()) * mclk_hz + t.attoseconds() / clock_as; }
	static attotime time(s64 t) { return t < 0 ? attotime::zero - attotime::from_ticks(-t, mclk_hz) : attotime::from_ticks(t, mclk_hz); }
	static s64 accept(attotime command) { return edge(command) + accept_edges; }
	static unsigned refreshes(u8 crtc11, u8 ext21) { return BIT(ext21, 7) ? 1 : BIT(crtc11, 6) ? 5 : 3; }
	static unsigned waits(attotime first_sample, attotime phi, attotime ready)
	{
		if (ready <= first_sample) return 0;
		s64 const remaining = (ready - first_sample).as_attoseconds();
		return (remaining + phi.as_attoseconds() - 1) / phi.as_attoseconds();
	}
	static attotime sampled_ready(attotime release)
	{
		return release + attotime::from_nsec(rise_ns + decoder_ns + setup_ns);
	}

	// Called at a new raster line, lazily: no call comes for a line without an
	// access. So a line can't depend on the display or refresh cycles of the
	// line before. Only a CPU cycle can still run, and its page is closed.
	void begin_line(s64 start, s64 active_delay_as, s64 word_period_as, u32 visible_words, unsigned refresh, bool paged)
	{
		display_paged = paged;
		line = start;
		active_as = active_delay_as;
		word_as = std::max(clock_as * word_cycle(), word_period_as);
		words = visible_words;
		served = 0;
		busy = std::max({ start, write_end, read_end + random_cycle - ras_data - read_pipeline });
		refresh_pending = refresh;
		display_open = refresh_open = false;
	}
	u32 drained(s64 t) const
	{
		s64 const elapsed = (t - line) * clock_as - active_as;
		return elapsed <= 0 ? 0 : std::min<s64>(words, elapsed / word_as);
	}
	u32 demand(s64 t) const { return words ? fifo_words + drained(t) : 0; }
	s64 due(u32 i) const
	{
		return i < fifo_words ? line : line + ceil_clock(active_as + (i - fifo_words + 1) * word_as);
	}

	// Arithmetic equivalent of issuing one replacement read per drained
	// word. If a word takes no longer than its period, the last completion is
	// the maximum of the backlog's finish and the last arrival + one word.
	// It also retains a read already in flight when the CPU arrives.
	void advance(s64 now)
	{
		if (refresh_pending && words && served < fifo_words)
		{
			advance_display(now, fifo_words);
			if (served < fifo_words || busy >= now) return;
		}
		if (refresh_pending && busy < now)
		{
			// Issue only cycles that started BEFORE the request. At a tie
			// the CPU wins. CAS can stay low across consecutive CBR cycles;
			// restarting after another owner pays the setup clock again.
			s64 const start = busy + (display_open ? precharge : 0);
			if (start < now)
			{
				unsigned const setup = refresh_open ? 0 : refresh_setup;
				u32 const issued = std::min<s64>(refresh_pending,
					std::max<s64>(1, (now - start - setup + random_cycle - 1) / random_cycle));
				busy = start + setup + random_cycle * issued;
				refresh_pending -= issued;
				refresh_open = true;
				display_open = false;
			}
		}
		if (!refresh_pending) advance_display(now, words + fifo_words);
	}
	void advance_display(s64 now, u32 limit)
	{
		if (!words || busy >= now) return;
		u32 const pending = std::min(demand(now), limit) - served;
		if (!pending) return;
		u32 const before = served;
		s64 const cycle = word_cycle();
		s64 const first = std::max(busy, due(served)) + cycle + open_cycle();
		if (first <= now)
		{
			u32 const completed = std::min<s64>((now - first) / cycle + 1,
				std::max<s64>(0, s64(std::min(demand(now - cycle), limit)) - served));
			if (completed)
			{
				busy = std::max(first + cycle * (completed - 1), due(served + completed - 1) + cycle);
				served += completed;
				display_open = display_paged;
			}
		}
		if (served < std::min(demand(now), limit) && std::max(busy, due(served)) < now)
		{
			busy = std::max(busy, due(served)) + cycle + open_cycle();
			++served;
			display_open = display_paged;
		}
		if (served != before) refresh_open = false;
	}

	// Return the CPU's RAS start. A display word already started finishes;
	// refill to ext20, then change owner with the specified precharge.
	s64 arbitrate(s64 arrival, unsigned minimum)
	{
		advance(arrival);
		s64 start = std::max(arrival, busy);
		if (words && s64(served) - drained(start + (display_open ? precharge : 0)) < minimum)
		{
			// Solve n + served - floor((a + cycle * n) / word_period) >= minimum.
			// Clipping at active end also handles the full 80MB/s page rate.
			s64 const extra = open_cycle(), cycle = word_cycle();
			s64 const a = (start + extra + (display_paged ? precharge : 0) - line) * clock_as - active_as;
			s64 const rhs = a - (s64(served) - minimum + 1) * word_as;
			s64 const gap = word_as - cycle * clock_as;
			s64 n = std::max<s64>(1, s64(minimum) + drained(start) - served);
			if (rhs >= 0) n = std::max(n, gap ? rhs / gap + 1 : s64(words) + minimum - served);
			n = std::min(n, s64(words) + minimum - served);
			start += extra + cycle * n;
			served += n;
			display_open = display_paged;
		}
		if (display_open) start += precharge;
		display_open = false;
		refresh_open = false;
		return start;
	}

	// Cache tags denote DRAM words, not CPU aperture addresses. Cache state
	// affects timing only; the normal VGA path still loads its latches and
	// performs every ROP/write. Any write invalidates the read-cache line.
	s64 access(s64 arrival, u32 tag, unsigned lane, bool write, bool read_cache, bool write_cache,
		bool flush_write, unsigned minimum, unsigned transfer_words = 1, u8 lanes = 0)
	{
		if (transfer_words > 1) read_cache = false;
		if (!read_cache) read_tag = ~u32(0);
		if (write)
		{
			u8 const mask = lanes ? lanes : 1 << lane;
			read_tag = ~u32(0);
			if (write_cache && transfer_words == 1 && !flush_write && arrival < write_start && tag == write_tag && !(write_mask & mask))
			{
				write_mask |= mask;
				return arrival; // still-buffered same-page bytes combine
			}
			s64 const accepted = std::max(arrival, write_end);
			write_start = arbitrate(accepted, minimum);
			busy = write_end = write_start + random_cycle + (transfer_words - 1) * page_cycle;
			write_tag = tag;
			write_mask = mask;
			// Bit4 flush starts draining immediately; it does not disable
			// bit3's posted CPU completion. Ordinary entries also drain at
			// the first free DRAM slot.
			return !write_cache ? write_end : transfer_words == 1 ? accepted : write_end - page_cycle;
		}
		if (read_cache && tag == read_tag && arrival >= read_end)
			return arrival;
		s64 const start = arbitrate(std::max(arrival, write_end), minimum);
		busy = start + random_cycle + (transfer_words - 1) * page_cycle;
		read_end = start + ras_data + read_pipeline + (transfer_words - 1) * page_cycle;
		read_tag = read_cache ? tag : ~u32(0);
		return read_end;
	}
};
#endif
