// license:BSD-3-Clause
// copyright-holders:R. Belmont
/*
 * Ensoniq ES5503 Digital Oscillator Chip
 *
 * References: Ensoniq 5503 specification pp. 9-16, 19, 22; ICS1261
 * specification pp. 2-5, 11-12; Apple DOC ERS (25 June 1986) pp. 2, 4,
 * 6-9; Apple IIgs Technical Note 11; Cortland Sound ERS pp. 5-6.
 * IIgs levels and swap timing are from recordings of a ROM 01 machine,
 * https://github.com/virtualwebber/Cortland-Emulator (SoundAccuracy.md),
 * and of a second machine through an Audio Animator stereo card.
 * Fetch, halt, swap, scan end and interrupt rules that the sheets leave open
 * follow Ian Brumby's DOCGRADE test disk, with results from real machines in
 * https://github.com/jawaidbazyar2/gssquared (Docs/DOCGRADE.md).
 *
 * One oscillator occupies eight input clocks. E-high is the host phase;
 * E-low presents a waveform address, with data sampled at E rising.
 * CA changes halfway through E-low. Two refresh cycles follow the last
 * enabled oscillator. Register accesses and audio share this clock line.
 *
 * The register API represents a host access during E-high; writes and
 * read side effects are latched at the following E falling edge. It does
 * not expose CS/WE pins or insert wait states into the calling processor.
 * A caller making an E-low access must supply its own bus synchronization.
 *
 * Only the scan refreshes the registers, so a voice outside it loses them bit
 * by bit after a second or more. That time differs between chips and with their
 * temperature. Here every bit has a fixed time that fits DOCGRADE on a ROM 01 and
 * on a ROM 03 machine. How the wave position fades is not known, so it stays.
 */

#include "emu.h"
#include "es5503.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>
#include <utility>

#define LOG_CONTROL (1U << 1)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(ES5503, es5503_device, "es5503", "Ensoniq ES5503")

namespace {

// Volume that a linear DAC needs for the level an IIgs gives volume register d.
// Its volume op-amp (5 V * d / 256) drives WVREF through a 1N914 with 1 kOhm to
// ground. WVREF loses the diode drop, so quiet voices lose most of their level.
// Is and n fit both recorded machines within 0.4 dB RMS above volume 30.
double iigs_volume(int d)
{
	constexpr double IS = 5.2e-9, N = 1.9, VT = 0.025852, R = 1000.0, VFULL = 5.0;
	// I * R + N * VT * ln(1 + I / IS) = V rises with I, so bisect for the current.
	const double v = VFULL * d / 256;
	double low = 0.0, high = v / R;
	for (int step = 0; step < 64; ++step)
	{
		const double mid = (low + high) / 2;
		if (mid * R + N * VT * std::log1p(mid / IS) > v)
			high = mid;
		else
			low = mid;
	}
	return 256 * low * R / VFULL;
}

// Straight line between the points (x, y), x rising; the end values hold outside.
double interpolate(const std::pair<double, double> *point, int count, double x)
{
	if (x <= point[0].first)
		return point[0].second;
	for (int i = 1; i < count; ++i)
		if (x <= point[i].first)
			return std::lerp(point[i - 1].second, point[i].second, (x - point[i - 1].first) / (point[i].first - point[i - 1].first));
	return point[count - 1].second;
}

// Part of full scale that a playing voice adds to the level of the voice in the
// next slot: a quiet note is up to 13 dB louder after a loud one. The effect
// was measured with voice 1 at three volumes and voice 2 at volumes 23 to 79.
double iigs_volume_carry(int d)
{
	static constexpr std::pair<double, double> CARRY[] = { { 0, 0 }, { 63, 0.0085 }, { 127, 0.0195 }, { 255, 0.0202 } };
	return interpolate(CARRY, std::size(CARRY), d);
}

// Waveform DAC levels of an IIgs at volume register d, 1.0 per step for a wave
// of full size. The steps between two bytes are uneven: each one loses a part
// that depends on the bits that change ($7f to $80 is the worst) and that grows
// as WVREF falls. A small wave is therefore quieter than its size, mostly at low
// volume. Both lists are the fit to the ROM 01 recordings.
void iigs_waveform_levels(int d, double (&level)[256])
{
	static constexpr double BIT_LOSS[8] = { 0.03, 0.045, 0.13, 0.254, 0.507, 0.611, 0.8, 1.0 };
	static constexpr std::pair<double, double> VOLUME_LOSS[] = {
			{ 1.0 / 255, 0.8 }, { 1.0 / 192, 0.9 }, { 1.0 / 128, 1.2 }, { 1.0 / 96, 1.5 },
			{ 1.0 / 64, 2.2 }, { 1.0 / 48, 3.2 }, { 1.0 / 32, 5.65 }, { 1.0 / 24, 6.85 } };
	const double loss = interpolate(VOLUME_LOSS, std::size(VOLUME_LOSS), 1.0 / std::max(d, 1));

	level[0] = 0;
	for (int data = 1; data < 256; ++data)
		level[data] = level[data - 1] + 1 - loss * BIT_LOSS[std::countr_zero(unsigned(data))];

	const double center = level[128];
	double sine = 0;
	for (int i = 0; i < 1024; ++i)
	{
		const double s = std::sin(i * std::numbers::pi / 512);
		sine += (level[128 + std::lround(127 * s)] - center) * s / (512 * 127);
	}
	for (double &l : level)
		l = (l - center) / sine;
}

} // anonymous namespace

es5503_device::es5503_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	device_t(mconfig, ES5503, tag, owner, clock),
	device_sound_interface(mconfig, *this),
	device_rom_interface(mconfig, *this),
	m_irq_func(*this),
	m_adc_func(*this, 0)
{
}

void es5503_device::device_start()
{
	assert(m_output_channels > 0 && m_output_channels <= 16 && !(m_output_channels & (m_output_channels - 1)));
	configure_clock();
	// Audio reconstruction is independent of the oscillator-enable register.
	m_stream = stream_alloc(0, m_output_channels, AUDIO_RATE);
	m_audio_buffer.resize(AUDIO_RATE * m_output_channels);
	if (m_filter_mode_count)
		m_output_filter.configure(m_input_clock, AUDIO_RATE, m_filter_poles, m_filter_gains, m_filter_mode_count);
	m_timer = timer_alloc(FUNC(es5503_device::wakeup), this);
	// Before the first request $E0 names voice 26 on many ROM 01 machines and
	// voice 7 on the ROM 03 machine that was read.
	m_irq_status = ((m_late_chip ? 7 : 26) << 1) | 0x41;
	m_dac_level.resize(256 * 256);
	for (int volume = 0; volume < 256; ++volume)
	{
		double level[256];
		for (int data = 0; data < 256; ++data)
			level[data] = data - 128;
		if (m_iigs_dac)
		{
			iigs_waveform_levels(volume, level);
			m_volume_carry[volume] = std::lround(iigs_volume_carry(volume) * iigs_volume(255) * VOLUME_UNIT);
		}
		const double scale = m_iigs_dac ? iigs_volume(volume) : volume;
		for (int data = 0; data < 256; ++data)
			m_dac_level[volume * 256 + data] = std::lround(level[data] * scale * VOLUME_UNIT);
	}

	save_pointer(STRUCT_MEMBER(m_oscillators, freq), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, control), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, vol), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, data), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, wavetblpointer), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, wavetblsize), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, resolution), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, accumulator), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, start), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, irqpend), 32);
	save_pointer(STRUCT_MEMBER(m_oscillators, refreshed), 32);
	save_item(NAME(m_input_clock));
	save_item(NAME(m_clock_epoch));
	save_item(NAME(m_oscsenabled));
	save_item(NAME(m_scan_jump));
	save_item(NAME(m_slot));
	save_item(NAME(m_phase));
	save_item(NAME(m_tick));
	save_item(NAME(m_next_tick));
	save_item(NAME(m_fetch_address));
	save_item(NAME(m_fetch_accumulator));
	save_item(NAME(m_fetch_control));
	save_item(NAME(m_fetch_volume));
	save_item(NAME(m_fetch_carry));
	save_item(NAME(m_channel_strobe));
	save_item(NAME(m_wave_bus));
	save_item(NAME(m_host_operation));
	save_item(NAME(m_host_address));
	save_item(NAME(m_host_data));
	save_item(NAME(m_held_register));
	save_item(NAME(m_held_until));
	save_item(NAME(m_irq_status));
	save_item(NAME(m_irq_level));
	save_item(NAME(m_irq_new));
	save_item(NAME(m_adc_result));
	save_item(NAME(m_adc_tick));
	save_item(NAME(m_dac_sample));
	save_item(NAME(m_dac_carry));
	save_item(NAME(m_dac_channel));
	save_item(NAME(m_audio_sum));
	save_item(NAME(m_audio_clocks));
	save_item(NAME(m_audio_buffer));
	save_item(NAME(m_audio_index));
	save_item(NAME(m_audio_end));
	save_item(NAME(m_filter_enabled));
	save_item(NAME(m_filter_state));
	save_item(NAME(m_filter_sum));
	save_item(NAME(m_filter_tick));
	save_item(NAME(m_filter_sample));
}

void es5503_device::device_reset()
{
	// Dynamic-register decay on a held reset is documented, but its time
	// constant is not. This API reset uses a deterministic quiet initial
	// state; it is not an emulation of a timed assertion of the RES pin.
	configure_clock();
	m_tick = machine().time().as_ticks(m_input_clock);
	for (auto &o : m_oscillators)
	{
		o = oscillator{};
		o.refreshed = m_tick;
	}
	m_clock_epoch = ((m_tick + m_clock_divider - 1) / m_clock_divider) * m_clock_divider + m_clock_offset;
	m_next_tick = m_clock_epoch + 4 * uint64_t(m_clock_divider) + m_e_fall_delay;
	m_slot = 0;
	m_phase = ADDRESS;
	m_oscsenabled = 1;
	m_scan_jump = false;
	m_fetch_carry = false;
	m_fetch_address = m_fetch_accumulator = 0;
	m_fetch_control = 1;
	m_fetch_volume = 0;
	m_channel_strobe = 15;
	m_wave_bus = 0;
	m_host_operation = HOST_NONE;
	m_host_address = m_host_data = 0;
	m_held_until = 0;
	m_irq_level = m_irq_new = false;
	m_irq_func(0);
	m_adc_tick = 0;
	m_adc_result = 0;
	m_dac_sample = 0;
	m_dac_channel = 0;
	std::fill_n(m_audio_sum, 16, 0);
	m_audio_clocks = 0;
	m_audio_index = m_stream->start_index();
	m_audio_end = m_stream->sample_to_time(m_audio_index).as_ticks(m_input_clock);
	std::fill(std::begin(m_filter_state), std::end(m_filter_state), 0);
	m_filter_sum = 0;
	m_filter_tick = m_tick;
	m_filter_sample = 0;

	schedule_wakeup();
}

void es5503_device::device_clock_changed()
{
	if (!m_stream || m_clock_numerator)
		return;
	synchronize();
	if (m_filter_enabled)
		filter_to(m_tick);
	const uint64_t left = m_next_tick - m_tick;
	const uint64_t adc_left = m_adc_tick ? m_adc_tick - m_tick : 0;
	configure_clock();
	m_tick = machine().time().as_ticks(m_input_clock);
	for (auto &o : m_oscillators)
		o.refreshed = m_tick;
	m_clock_epoch = m_tick;
	m_next_tick = m_tick + left;
	m_adc_tick = adc_left ? m_tick + adc_left : 0;
	m_audio_end = m_stream->sample_to_time(m_audio_index).as_ticks(m_input_clock);
	m_filter_tick = m_tick;
	if (m_filter_mode_count)
		m_output_filter.configure(m_input_clock, AUDIO_RATE, m_filter_poles, m_filter_gains, m_filter_mode_count);
	schedule_wakeup();
}

void es5503_device::configure_clock()
{
	m_input_clock = m_clock_numerator ? m_clock_numerator : clock();
	// attotime::as_ticks multiplies the fractional second using saturating
	// attotime arithmetic. A finer timebase above 1 GHz can saturate there.
	assert(m_input_clock && m_input_clock <= 1'000'000'000 && m_clock_divider);
	// Ensoniq p.21 typical CLK-to-pin delays. Keep nanoseconds fixed;
	// the divider changes clock periods, not silicon propagation.
	auto delay = [this](unsigned ns) { return uint32_t((uint64_t(m_input_clock) * ns + 500'000'000) / 1'000'000'000); };
	m_e_rise_delay = m_clock_numerator ? delay(50) : 0;
	m_e_fall_delay = m_clock_numerator ? delay(63) : 0;
	m_q_rise_delay = m_clock_numerator ? delay(60) : 0;
}

attotime es5503_device::clock_time(uint64_t tick) const
{
	// from_ticks multiplies by a truncated attosecond period. At a fine
	// timebase that can put an event several ticks before its intended edge.
	// Divide the complete fraction, rounding up by at most one attosecond.
	const uint64_t rem = tick % m_input_clock;
	const uint64_t second = 1'000'000'000'000'000'000ULL;
	const uint64_t fraction = rem * (second / m_input_clock) +
		(rem * (second % m_input_clock) + m_input_clock - 1) / m_input_clock;
	return attotime(tick / m_input_clock, fraction);
}

es5503_device::host_window es5503_device::host_cycle(attotime earliest_rise) const
{
	uint64_t tick = earliest_rise.as_ticks(m_input_clock);
	if (clock_time(tick) < earliest_rise)
		++tick;
	const uint64_t origin = m_clock_epoch + m_e_rise_delay;
	const uint64_t period = 8 * uint64_t(m_clock_divider);
	const uint64_t rise = origin + (tick > origin ? ((tick - origin + period - 1) / period) * period : 0);
	return { rise, rise + 4 * uint64_t(m_clock_divider) + m_e_fall_delay - m_e_rise_delay };
}

void es5503_device::write_latched(offs_t offset, u8 data, uint64_t fall)
{
	assert(fall >= m_tick);
	advance_ticks(fall, true);
	assert(m_phase == ADDRESS && m_next_tick == fall);
	// An access in the slot after a register write still selects that register.
	// Probably chip select stays low and the chip latches no new address.
	if (held(fall))
		offset = m_held_register;
	m_held_register = offset;
	m_held_until = fall + 8 * uint64_t(m_clock_divider);
	m_host_operation = HOST_WRITE;
	m_host_address = offset;
	m_host_data = data;
	advance_ticks(fall);
	schedule_wakeup();
}

u8 es5503_device::read_latched(offs_t offset, uint64_t fall)
{
	assert(fall >= m_tick);
	advance_ticks(fall, true);
	assert(m_phase == ADDRESS && m_next_tick == fall);
	const bool same = held(fall);
	if (same)
		offset = m_held_register;
	if ((offset & 0xff) < 0xe0)
		refresh(offset & 31);
	uint8_t value = register_read(offset);
	if (same)
		value &= m_wave_bus; // both drive the bus, and a zero wins
	if ((offset & 0xff) == 0xe0 && m_irq_level && !m_irq_new)
		m_host_operation = HOST_ACK;
	else if ((offset & 0xff) == 0xe2)
		m_host_operation = HOST_ADC;
	advance_ticks(fall);
	schedule_wakeup();
	return value;
}

void es5503_device::synchronize()
{
	m_stream->update();
	advance_to(machine().time());
}

void es5503_device::synchronize_to(attotime time)
{
	// Keep the normal stream flush when it cannot pass the host event.
	// A late event is drained by advance_to before the stream catches up.
	if (machine().time() <= time)
		m_stream->update();
	assert(time.as_ticks(m_input_clock) >= m_tick);
	advance_to(time);
}

void es5503_device::rom_bank_pre_change()
{
	synchronize();
	schedule_wakeup();
}

TIMER_CALLBACK_MEMBER(es5503_device::wakeup)
{
	synchronize();
	schedule_wakeup();
}

void es5503_device::filter_to(uint64_t tick)
{
	if (tick > m_filter_tick)
	{
		m_filter_sum += m_output_filter.step(m_filter_state, m_filter_sample, tick - m_filter_tick);
		m_filter_tick = tick;
	}
}

void es5503_device::integrate_to(uint64_t tick)
{
	// The external circuit sees the single multiplexed DAC. Accumulate an
	// unchanged hold lazily; only a new value or output boundary needs work.
	if (m_filter_enabled && m_filter_sample != m_dac_sample)
	{
		filter_to(m_tick);
		m_filter_sample = m_dac_sample;
	}
	// Split the DAC hold at output boundaries even when a future bus event
	// advances the chip before the stream consumes these samples. Averaging
	// only in sound_stream_update would merge them and then emit zeroes.
	while (m_audio_end <= tick)
	{
		assert(m_audio_index < m_stream->start_index() + AUDIO_RATE);
		// A reset may discard the fraction of a sample before the reset edge.
		const uint64_t clocks = m_audio_end > m_tick ? m_audio_end - m_tick : 0;
		if (m_filter_enabled)
			filter_to(m_audio_end);
		else
			m_audio_sum[m_dac_channel] += int64_t(m_dac_sample) * int64_t(clocks);
		m_audio_clocks += clocks;
		float *const output = &m_audio_buffer[(m_audio_index % AUDIO_RATE) * m_output_channels];
		for (int channel = 0; channel < m_output_channels; ++channel)
		{
			// Preserve the established 32-oscillator calibration (34 / 8).
			// VOLUME_UNIT is the scale of the DAC levels.
			const double sum = m_filter_enabled ? (channel ? 0 : m_filter_sum) : double(m_audio_sum[channel]);
			output[channel] = m_audio_clocks ? sum * 17.0 / (4.0 * 32768.0 * VOLUME_UNIT * m_audio_clocks) : 0;
			m_audio_sum[channel] = 0;
		}
		m_audio_clocks = 0;
		m_filter_sum = 0;
		m_tick = std::max(m_tick, m_audio_end);
		++m_audio_index;
		// This is sample_to_time(index).as_ticks(clock), without attotime
		// arithmetic. The stream rounds sample times up to an attosecond.
		m_audio_end = (m_audio_index / AUDIO_RATE) * m_input_clock +
			((m_audio_index % AUDIO_RATE) * m_input_clock) / AUDIO_RATE;
	}
	const uint64_t clocks = tick - m_tick;
	if (!m_filter_enabled)
		m_audio_sum[m_dac_channel] += int64_t(m_dac_sample) * int64_t(clocks);
	m_audio_clocks += clocks;
	m_tick = tick;
}

void es5503_device::advance_to(attotime time)
{
	// A timer can be dispatched after a CPU instruction has crossed its
	// deadline. Drain the host interface first, using the original event
	// times, so audio and slot timers cannot overtake those transfers.
	if (m_host_sync)
		m_host_sync(time);
	advance_ticks(time.as_ticks(m_input_clock));
}

void es5503_device::advance_ticks(uint64_t target, bool before_host)
{
	if (target < m_tick)
		return;
	while (m_next_tick <= target || (m_adc_tick && m_adc_tick <= target))
	{
		if (m_adc_tick && m_adc_tick <= m_next_tick)
		{
			integrate_to(m_adc_tick);
			m_adc_tick = 0;
			m_adc_result = m_adc_func();
			continue;
		}
		if (before_host && m_phase == ADDRESS && m_next_tick == target)
			break;
		// Complete an uninterrupted oscillator slot in one iteration. Nothing
		// can observe the channel midpoint before target, and the DAC holds
		// the same integer value across both halves of E-low.
		if (m_phase == ADDRESS && m_next_tick + address_to_sample() <= target &&
			(!m_adc_tick || m_adc_tick > m_next_tick + address_to_sample()))
		{
			if (m_host_operation != HOST_NONE)
			{
				integrate_to(m_next_tick);
				commit_host();
			}
			address_phase();
			integrate_to(m_next_tick + address_to_sample());
			m_channel_strobe = (m_slot < REFRESH) ? m_fetch_control >> 4 : 15;
			sample_phase();
			next_slot();
			m_next_tick += 8 * uint64_t(m_clock_divider);
			continue;
		}
		integrate_to(m_next_tick);
		switch (m_phase)
		{
		case ADDRESS:
			commit_host();
			address_phase();
			m_phase = CHANNEL;
			m_next_tick += 2 * uint64_t(m_clock_divider) + m_q_rise_delay - m_e_fall_delay;
			break;
		case CHANNEL:
			m_channel_strobe = (m_slot < REFRESH) ? m_fetch_control >> 4 : 15;
			m_phase = SAMPLE;
			m_next_tick += 2 * uint64_t(m_clock_divider) + m_e_rise_delay - m_q_rise_delay;
			break;
		case SAMPLE:
			sample_phase();
			next_slot();
			m_phase = ADDRESS;
			m_next_tick += 4 * uint64_t(m_clock_divider) + m_e_fall_delay - m_e_rise_delay;
			break;
		}
	}
	integrate_to(target);
}

void es5503_device::next_slot()
{
	// Scan end is a test for equality. When the count falls below the present
	// voice, the test misses it and that scan goes on to voice 31.
	if (m_scan_jump)
	{
		m_scan_jump = false;
		m_slot = (m_slot | 0x15) + (m_late_chip ? 0 : 1); // 32 is the first refresh slot
	}
	else if (m_slot == m_oscsenabled - 1 || m_slot == REFRESH - 1)
		m_slot = REFRESH;
	else if (m_slot == REFRESH + 1)
		m_slot = 0;
	else
		++m_slot;
}

int es5503_device::slots_until(uint8_t osc) const
{
	if (m_slot >= REFRESH)
		return osc < m_oscsenabled ? REFRESH + 2 - m_slot + osc : -1;
	const int end = m_slot < m_oscsenabled ? m_oscsenabled : REFRESH;
	if (osc >= m_slot && osc < end)
		return osc - m_slot;
	return osc < m_oscsenabled ? end + 2 - m_slot + osc : -1;
}

void es5503_device::refresh(uint8_t osc)
{
	oscillator &o = m_oscillators[osc];
	const uint64_t age = m_tick - o.refreshed;
	o.refreshed = m_tick;
	if (age < m_input_clock)
		return;

	// Both a ROM 01 and a ROM 03 machine request an interrupt after two seconds.
	if (o.control & 8)
		o.irqpend = true;

	// Bits fade to one at different times. Ian Brumby's DOCGRADE disk reads eight control
	// registers after two seconds: all have changed on a ROM 01 machine, and one, from $F1
	// to $F3, on a ROM 03 machine. So bit 1 fades first. Until 2.5 seconds it is the only
	// control bit that fades here: in swap mode, voices would start each other, and the
	// disk's next test would get its interrupts in another order.
	const uint64_t spread = m_late_chip ? uint64_t(m_input_clock) * 16 : m_input_clock / 2;
	unsigned cell = osc * 48;
	auto fade = [this, &cell, age, spread](unsigned value, unsigned bits)
	{
		for (unsigned bit = 0; bit < bits; ++bit, ++cell)
			if (age >= m_input_clock + spread * (cell * 205 % 256) / 256)
				value |= 1U << bit;
		return value;
	};
	const uint8_t control = fade(o.control, 8);
	o.control = (age >= uint64_t(m_input_clock) * 5 / 2) ? control : (o.control | (control & 2));
	o.freq = fade(o.freq, 16);
	o.vol = fade(o.vol, 8);
	o.data = fade(o.data, 8);
	o.wavetblpointer = fade(o.wavetblpointer >> 8, 9) << 8;
	o.wavetblsize = fade(o.wavetblsize, 3);
	o.resolution = fade(o.resolution, 3);
}

uint32_t es5503_device::wave_address(const oscillator &o) const
{
	const uint32_t index_mask = (1U << (8 + o.wavetblsize)) - 1;
	return (o.wavetblpointer & ~index_mask) | ((o.accumulator >> (9 + o.resolution - o.wavetblsize)) & index_mask);
}

void es5503_device::address_phase()
{
	m_irq_new = false;
	if (m_slot >= REFRESH)
		return;
	refresh(m_slot);
	const oscillator &o = m_oscillators[m_slot];
	m_fetch_control = o.control;
	m_fetch_volume = o.vol;
	// Apple's ERS forms the address from the new sum, but the chip reads the
	// byte first and adds after: DATA of a voice halted while it runs still
	// moves on by one byte, and a one-shot halted by a zero reads past it.
	m_fetch_address = wave_address(o);
	if (o.control & 1)
	{
		m_fetch_carry = false;
		m_fetch_accumulator = (o.control & 2) ? 0 : o.accumulator;
		return;
	}
	// A carry out of the address bits ends the wave. Unselected upper bits
	// stay in the accumulator.
	const uint32_t cycle = 1U << (17 + o.resolution);
	m_fetch_carry = (o.accumulator & (cycle - 1)) + o.freq >= cycle;
	m_fetch_accumulator = (o.accumulator + o.freq) & 0xffffff;
}

void es5503_device::sample_phase()
{
	if (m_slot >= REFRESH)
	{
		// The last DAC value is sustained through both refresh slots.
		// CA and CSTRB are inactive, independently of that analog hold,
		// so a demultiplexer that CSTRB gates gives silence here.
		if (m_output_channels > 1 && !m_filter_enabled)
			m_dac_sample = 0;
		else if (m_iigs_dac && m_slot == REFRESH)
			m_dac_sample = std::lround(m_dac_sample * IIGS_HOLD);
		return;
	}
	m_dac_channel = (m_fetch_control >> 4) & (m_output_channels - 1);
	m_dac_sample = 0;
	const int32_t carry = m_dac_carry;
	m_dac_carry = 0;

	oscillator &o = m_oscillators[m_slot];
	oscillator &partner = m_oscillators[m_slot ^ 1];
	const uint8_t mode = (m_fetch_control >> 1) & 3;
	const bool halted = m_fetch_control & 1;
	const bool odd = m_slot & 1;
	const uint8_t data = read_byte(m_fetch_address); // halted voices read too
	m_wave_bus = data;
	const bool ended = !data || m_fetch_carry;

	o.accumulator = m_fetch_accumulator;
	if (data)
	{
		o.data = data;
		// A started voice is silent in this slot and plays from its next one.
		// For an even voice that is a gap of one scan (Technical Note 11). On
		// a ROM 01 machine two waves of 32 samples repeat every 65 scans.
		if (halted && o.start)
			o.control &= ~1;
	}
	else
		o.control |= 1; // a zero never reaches DATA
	o.start = false;
	if (m_fetch_carry)
	{
		if (mode == ONESHOT || mode == SWAP)
		{
			o.control |= 1;
			o.accumulator = 0;
		}
		else if (mode == SYNCAM && !odd)
			o.accumulator = partner.accumulator = 0;
	}
	// An odd voice that stays halted in swap mode starts its partner again and
	// again, so an even one-shot voice repeats.
	if (mode == SWAP && (m_slot ^ 1) < m_oscsenabled && (ended || (odd && (o.control & 1))))
		partner.start = true;

	// Only one request shows in $E0 at a time. After a read of $E0, the scan
	// shows the next one it finds.
	if (ended && (o.control & 8))
		o.irqpend = true;
	if (o.irqpend && !m_irq_level)
	{
		m_irq_status = (m_slot << 1) | 0x41;
		m_irq_level = m_irq_new = true;
		m_irq_func(1);
	}

	if (halted || !data || (mode == SYNCAM && odd))
		return;
	uint8_t volume = m_fetch_volume;
	if (m_slot && !odd && ((m_oscillators[m_slot - 1].control >> 1) & 3) == SYNCAM)
		volume = m_oscillators[m_slot - 1].data;
	m_dac_sample = m_dac_level[volume * 256 + data] + (int(data) - 128) * carry;
	m_dac_carry = m_volume_carry[volume];
}

u8 es5503_device::register_read(uint8_t address) const
{
	if (address < 0xe0)
	{
		const oscillator &o = m_oscillators[address & 31];
		switch (address & 0xe0)
		{
		case 0x00: return o.freq & 0xff;
		case 0x20: return o.freq >> 8;
		case 0x40: return o.vol;
		case 0x60: return o.data;
		case 0x80: return (o.wavetblpointer >> 8) & 0xff;
		case 0xa0: return o.control;
		case 0xc0: return 0x80 | ((o.wavetblpointer >> 10) & 0x40) | (o.wavetblsize << 3) | o.resolution;
		}
	}
	switch (address)
	{
	case 0xe0: return m_irq_status | (m_irq_level ? 0 : 0x80);
	case 0xe1: return ((m_oscsenabled - 1) << 1) | 0xc1;
	case 0xe2: return m_adc_result;
	default: return 0xff;
	}
}

void es5503_device::register_write(uint8_t address, uint8_t data)
{
	if (address < 0xe0)
	{
		const uint8_t osc = address & 31;
		refresh(osc);
		oscillator &o = m_oscillators[osc];
		switch (address & 0xe0)
		{
		case 0x00: o.freq = (o.freq & 0xff00) | data; break;
		case 0x20: o.freq = (o.freq & 0x00ff) | (data << 8); break;
		case 0x40: o.vol = data; break;
		case 0x60: break; // current sample is read-only
		case 0x80: o.wavetblpointer = (o.wavetblpointer & 0x10000) | (data << 8); break;
		case 0xa0:
			// Passive experiment trace: a requested reset can remain unseen if
			// halt and run both arrive between this oscillator's service slots.
			LOGMASKED(LOG_CONTROL, "DOCCTL tick=%llu osc=%u old=%02x data=%02x acc=%06x freq=%04x ptr=%05x size=%u res=%u vol=%u\n",
					(unsigned long long)m_tick, osc, o.control, data, o.accumulator,
					o.freq, o.wavetblpointer, o.wavetblsize, o.resolution, o.vol);
			// A write drops a request that waits for its turn, but not one that $E0
			// already shows. A CPU halt is not the end of a wave and requests nothing.
			o.control = data;
			o.irqpend = false;
			break;
		case 0xc0:
			o.wavetblpointer = (o.wavetblpointer & 0xffff) | ((data & 0x40) << 10);
			o.wavetblsize = (data >> 3) & 7;
			o.resolution = data & 7;
			break;
		}
	}
	else if (address == 0xe1)
	{
		// A new count that arrives as the last voice starts disturbs the voice counter.
		// From voice 1, the scan goes on at voice 22 in a ROM 01 machine and at 21 in a ROM 03 machine.
		const uint8_t count = ((data >> 1) & 31) + 1;
		m_scan_jump = count != m_oscsenabled && m_slot == m_oscsenabled - 1;
		m_oscsenabled = count;
	}
}

void es5503_device::commit_host()
{
	switch (m_host_operation)
	{
	case HOST_WRITE:
		register_write(m_host_address, m_host_data);
		break;
	case HOST_ACK:
		m_oscillators[(m_irq_status >> 1) & 31].irqpend = false;
		m_irq_level = false;
		m_irq_func(0);
		break;
	case HOST_ADC:
		m_adc_tick = m_tick + 26 * 8 * uint64_t(m_clock_divider);
		break;
	}
	m_host_operation = HOST_NONE;
}

u8 es5503_device::read(offs_t offset)
{
	if (machine().side_effects_disabled())
		return register_read(offset);
	synchronize();
	return read_at(offset, machine().time());
}

u8 es5503_device::read_at(offs_t offset, attotime time)
{
	synchronize_to(time);
	if ((offset & 0xff) < 0xe0)
		refresh(offset & 31);
	const uint8_t value = register_read(offset);
	if ((offset & 0xff) == 0xe0 && m_irq_level && !m_irq_new)
		m_host_operation = HOST_ACK;
	else if ((offset & 0xff) == 0xe2)
		m_host_operation = HOST_ADC;
	schedule_wakeup();
	return value;
}

void es5503_device::write(offs_t offset, u8 data)
{
	synchronize();
	write_at(offset, data, machine().time());
}

void es5503_device::write_at(offs_t offset, u8 data, attotime time)
{
	synchronize_to(time);
	m_host_operation = HOST_WRITE;
	m_host_address = offset;
	m_host_data = data;
	schedule_wakeup();
}

void es5503_device::schedule_wakeup()
{
	if (!m_input_clock)
	{
		m_timer->adjust(attotime::never);
		return;
	}
	uint64_t due = m_adc_tick ? m_adc_tick : ~uint64_t(0);
	if (m_host_operation != HOST_NONE)
	{
		const uint64_t host = m_next_tick + to_host();
		due = std::min(due, host);
	}
	// Only a new request changes the IRQ line without a host access, and none
	// is shown while the last one waits. A halted voice needs its slot only if
	// its partner can start it or its next bytes can be zero.
	const uint64_t sample = m_next_tick + to_sample();
	if (m_scan_jump)
		due = std::min(due, sample); // the order of the voices is known after this slot
	for (int osc = 0; osc < 32 && !m_irq_level; ++osc)
	{
		const oscillator &o = m_oscillators[osc];
		const int slots = ((o.control & 8) || faded(o)) ? slots_until(osc) : -1;
		if (slots < 0)
			continue;
		const bool idle = (o.control & 1) && !o.irqpend && !faded(o) && !o.start && ((m_oscillators[osc ^ 1].control >> 1) & 3) != SWAP &&
			(!(o.control & 2) || !o.accumulator) && read_byte(wave_address(o));
		if (!idle)
			due = std::min(due, sample + slots * 8 * uint64_t(m_clock_divider));
	}
	if (due == ~uint64_t(0))
		m_timer->adjust(attotime::never);
	else
	{
		// Avoid rounding a clock edge backwards when converting to attotime.
		const attotime when = clock_time(due);
		m_timer->adjust(std::max(attotime::zero, when - machine().time()));
	}
}

void es5503_device::sound_stream_update(sound_stream &stream)
{
	for (int sample = 0; sample < stream.samples(); ++sample)
	{
		const uint64_t index = stream.start_index() + sample;
		advance_to(stream.sample_to_time(index));
		integrate_to(m_tick); // also materialize the initial, zero-length sample
		assert(index < m_audio_index && m_audio_index - index <= AUDIO_RATE);
		const float *const output = &m_audio_buffer[(index % AUDIO_RATE) * m_output_channels];
		for (int channel = 0; channel < m_output_channels; ++channel)
			stream.put(channel, sample, output[channel]);
	}
}
