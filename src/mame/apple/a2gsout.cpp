// license:BSD-3-Clause
/***************************************************************************

    a2gsout.cpp - Apple IIgs mono sound output

    DOC filter  -> SR53 10k -+- SC2 -> MC3340 -> SC44 -> LM380 -> SC6 -> sockets
    speaker bit -> SR1 470k -+

    Part names are those of sheet 8 of the Apple schematics. Levels fit the
    headphone socket of a ROM 01 machine: the 16 steps of $C03C, and a speaker
    square wave whose tone is 2.5 dB below one full DOC voice with 30 voices
    enabled.

***************************************************************************/

#include "emu.h"
#include "a2gsout.h"

#include <algorithm>
#include <cmath>

DEFINE_DEVICE_TYPE(APPLE2GS_OUTPUT, apple2gs_output_device, "a2gsout", "Apple IIgs mono sound output")

namespace {

constexpr u32 SAMPLE_RATE = 48000;
constexpr u32 SPEAKER_CLOCK = 14'318'182;

// Voltages are those at the MC3340 input, where SR53 and SR45 (10k each) and the
// 18k input of the chip make 3.9k. Through SR1 a ROM 01 board adds 5 V to it. A
// ROM 03 board adds 9.1 V through SR34 and SR1 while the speaker bit is low.
constexpr double SPEAKER_ROM01 = 0.0413;
constexpr double SPEAKER_ROM03 = 0.0377;
constexpr double DOC_VOLTS = 0.308; // for a DOC output of 1.0

// MC3340 data sheet, figure 2: the input transistor has 1.3k in its emitter. On the
// 9.1 V supply only 0.17 mA flows, so a loud negative peak cuts it off.
constexpr double THERMAL_VOLTS = 0.0278; // at 50 C
constexpr double EMITTER_OHMS = 1300;
constexpr double BIAS_AMPS = 0.17e-3;
constexpr double CURVE_VOLTS = 2.0;
constexpr int CURVE_STEPS = 4096;

// An LM380 on a 12 V supply swings about 5 V. One full voice at step 15 asks for 1.2
// times that much: this ratio fits the measured steps best.
constexpr double LIMIT_VOLTS = 0.0293;

// Gain of each $C03C step in dB: the measured steps with that limit taken out.
constexpr double STEP_DB[16] = {
		-52.1, -44.0, -36.1, -29.5, -23.0, -18.1, -13.6, -10.3,
		-7.5, -5.6, -3.9, -2.9, -2.0, -1.4, -0.7, 0.0 };

// GLU outputs VOL0 to VOL3 connect these resistors in parallel to SR72 (27k), between
// the control pin and ground. Inside the chip 4.65k pulls the pin up.
double control_ohms(int step)
{
	constexpr double VOL_OHMS[4] = { 75e3, 36e3, 18e3, 9.1e3 };
	double siemens = 1 / 27e3;
	for (int bit = 0; bit < 4; ++bit)
		if (BIT(step, bit))
			siemens += 1 / VOL_OHMS[bit];
	return 1 / siemens;
}

double control_level(int step)
{
	const double ohms = control_ohms(step);
	return ohms / (ohms + 4650);
}

// share of the way to a new value in one sample
double rate(double seconds)
{
	return 1 - std::exp(-1 / (seconds * SAMPLE_RATE));
}

} // anonymous namespace

apple2gs_output_device::apple2gs_output_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, APPLE2GS_OUTPUT, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
{
}

void apple2gs_output_device::device_start()
{
	m_stream = stream_alloc(1, 1, SAMPLE_RATE);

	// SC43 (1.8nF) and 6.2k inside the MC3340. For the DOC, its own filter includes this pole.
	m_speaker_filter.configure(SPEAKER_CLOCK, SAMPLE_RATE, {{{ -1 / (6200 * 1.8e-9), 0 }}}, {{{ 1, 0 }}}, 1);

	m_sc2_rate = rate(22e-6 * (5e3 + 18e3));
	m_sc44_rate = rate(0.1e-6 * 150e3);     // LM380 input
	m_sc6_rate = rate(22e-6 * 265);         // headphone socket (320 ohms) and video connector (1560 ohms)

	const double slope = EMITTER_OHMS + THERMAL_VOLTS / BIAS_AMPS;
	m_input_curve.resize(CURVE_STEPS + 1);
	for (int i = 0; i <= CURVE_STEPS; ++i)
	{
		const double volts = CURVE_VOLTS * (2.0 * i / CURVE_STEPS - 1);
		double low = 1e-9, high = 1e3; // collector current as a multiple of the bias
		while (high > low * 1.000001)
		{
			const double middle = std::sqrt(low * high);
			if (THERMAL_VOLTS * std::log(middle) + EMITTER_OHMS * BIAS_AMPS * (middle - 1) > volts)
				high = middle;
			else
				low = middle;
		}
		m_input_curve[i] = (low - 1) * BIAS_AMPS * slope;
	}

	m_speaker_volts = m_rom3 ? SPEAKER_ROM03 : 0;
	m_control = control_level(m_step);

	save_item(NAME(m_speaker_state));
	save_item(NAME(m_speaker_volts));
	save_item(NAME(m_speaker_last));
	save_item(NAME(m_speaker_tick));
	save_item(NAME(m_step));
	save_item(NAME(m_control));
	save_item(NAME(m_gain));
	save_item(NAME(m_sc2));
	save_item(NAME(m_sc44));
	save_item(NAME(m_sc6));
}

void apple2gs_output_device::device_pre_save()
{
	m_stream->update();
	if (!m_speaker_edges.empty())
		speaker_sample(m_speaker_edges.back().first); // the list is not saved
}

void apple2gs_output_device::device_post_load()
{
	m_speaker_edges.clear();
}

void apple2gs_output_device::volume_w(u8 step)
{
	if (step != m_step)
	{
		m_stream->update();
		m_step = step;
	}
}

void apple2gs_output_device::speaker_w(bool state, attotime when)
{
	m_speaker_edges.emplace_back(when.as_ticks(SPEAKER_CLOCK), state);
}

// Speaker voltage behind SC43, averaged over the time since the last sample.
double apple2gs_output_device::speaker_sample(u64 end)
{
	// If the stream skipped samples, only the last one counts.
	const u64 begin = std::max(m_speaker_tick, end - std::min<u64>(end, SPEAKER_CLOCK / SAMPLE_RATE + 1));
	m_speaker_tick = begin;
	double sum = 0;
	size_t edge = 0;
	for (; edge < m_speaker_edges.size() && m_speaker_edges[edge].first <= end; ++edge)
	{
		const u64 tick = std::max(m_speaker_edges[edge].first, m_speaker_tick);
		sum += m_speaker_filter.step(m_speaker_state, m_speaker_volts, tick - m_speaker_tick);
		m_speaker_tick = tick;
		const bool state = m_speaker_edges[edge].second;
		m_speaker_volts = m_rom3 ? (state ? 0 : SPEAKER_ROM03) : (state ? SPEAKER_ROM01 : 0);
	}
	m_speaker_edges.erase(m_speaker_edges.begin(), m_speaker_edges.begin() + edge);
	if (end > m_speaker_tick)
	{
		sum += m_speaker_filter.step(m_speaker_state, m_speaker_volts, end - m_speaker_tick);
		m_speaker_tick = end;
	}
	if (end > begin)
		m_speaker_last = sum / (end - begin);
	return m_speaker_last;
}

double apple2gs_output_device::input_stage(double volts) const
{
	const double place = std::clamp((volts / CURVE_VOLTS + 1) * (CURVE_STEPS / 2), 0.0, CURVE_STEPS - 1.0);
	const int index = int(place);
	return m_input_curve[index] + (m_input_curve[index + 1] - m_input_curve[index]) * (place - index);
}

// SC41 (22uF) holds the control voltage, so a new step glides in over 50 to 90 ms.
void apple2gs_output_device::set_gain()
{
	const double target = control_level(m_step);
	if (m_control == target)
		return;
	m_control += (target - m_control) * rate(22.1e-6 * 4650 * target);
	if (std::abs(target - m_control) < 1e-6)
		m_control = target;

	int step = 0;
	while (step < 14 && m_control < control_level(step + 1))
		++step;
	const double part = (control_level(step) - m_control) / (control_level(step) - control_level(step + 1));
	m_gain = std::pow(10.0, (STEP_DB[step] + (STEP_DB[step + 1] - STEP_DB[step]) * part) / 20);
}

void apple2gs_output_device::sound_stream_update(sound_stream &stream)
{
	for (int sample = 0; sample < stream.samples(); ++sample)
	{
		const u64 end = stream.sample_to_time(stream.start_index() + sample).as_ticks(SPEAKER_CLOCK);
		const double in = stream.get(0, sample) * DOC_VOLTS + speaker_sample(end);
		m_sc2 += (in - m_sc2) * m_sc2_rate;
		set_gain();
		const double volume = input_stage(in - m_sc2) * m_gain;
		m_sc44 += (volume - m_sc44) * m_sc44_rate;
		const double amplifier = std::clamp((volume - m_sc44) / LIMIT_VOLTS, -1.0, 1.0);
		m_sc6 += (amplifier - m_sc6) * m_sc6_rate;
		stream.put(0, sample, amplifier - m_sc6);
	}
}
