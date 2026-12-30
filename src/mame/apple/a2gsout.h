// license:BSD-3-Clause
// Apple IIgs mono sound output: one-bit speaker, MC3340 volume control and LM380 amplifier
#ifndef MAME_APPLE_A2GSOUT_H
#define MAME_APPLE_A2GSOUT_H

#pragma once

#include "sound/dac_filter.h"

#include <utility>
#include <vector>

class apple2gs_output_device : public device_t, public device_sound_interface
{
public:
	apple2gs_output_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// ROM 03 boards drive the speaker signal through a transistor.
	void set_rom3(bool rom3) { m_rom3 = rom3; }

	void volume_w(u8 step);
	void speaker_w(bool state, attotime when);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_pre_save() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	double speaker_sample(u64 end);
	double input_stage(double volts) const;
	void set_gain();

	sound_stream *m_stream = nullptr;
	bool m_rom3 = false;

	dac_filter m_speaker_filter;
	std::vector<std::pair<u64, bool>> m_speaker_edges;
	double m_speaker_state[2]{};
	double m_speaker_volts = 0, m_speaker_last = 0;
	u64 m_speaker_tick = 0;

	std::vector<double> m_input_curve;
	u8 m_step = 15;
	double m_control = 0, m_gain = 1;
	double m_sc2 = 0, m_sc44 = 0, m_sc6 = 0;
	double m_sc2_rate = 0, m_sc44_rate = 0, m_sc6_rate = 0;
};

DECLARE_DEVICE_TYPE(APPLE2GS_OUTPUT, apple2gs_output_device)

#endif // MAME_APPLE_A2GSOUT_H
