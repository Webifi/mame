// license:BSD-3-Clause
// copyright-holders:R. Belmont
#ifndef MAME_SOUND_ES5503_H
#define MAME_SOUND_ES5503_H

#pragma once

#include "dirom.h"
#include "dac_filter.h"

class es5503_device : public device_t,
		public device_sound_interface,
		public device_rom_interface<17>
{
public:
	es5503_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock = 0);
	void set_channels(int channels) { m_output_channels = channels; }
	// An exact common timebase prevents a divided motherboard clock from
	// drifting against an independently rounded device clock. The finer
	// resolution also retains the specified pin propagation delays. An offset
	// moves the clock edge, for a board that inverts the clock.
	void set_clock_fraction(uint32_t numerator, uint32_t divider, uint32_t offset = 0) { m_clock_numerator = numerator; m_clock_divider = divider; m_clock_offset = offset; }
	// Optional external mono reconstruction network, before output sampling.
	void set_output_filter(const dac_filter::modes &poles, const dac_filter::modes &gains, unsigned count)
	{
		m_filter_poles = poles;
		m_filter_gains = gains;
		m_filter_mode_count = count;
		m_filter_enabled = true;
	}
	void set_output_filter_enabled(bool enabled) { m_filter_enabled = enabled && m_filter_mode_count; }
	// DAC levels measured on Apple IIgs boards, whose volume op-amp drives WVREF
	// through a diode. Without this the volume is the linear law of the data sheet.
	void set_iigs_dac(bool iigs) { m_iigs_dac = iigs; }
	// DOC that was read in a ROM 03 Apple IIgs. Its registers fade later than in the chip of a
	// ROM 01 machine, and a scan jump ends one voice earlier. Both boards carry the same part,
	// so this is most probably a difference between two chips.
	void set_late_chip(bool late) { m_late_chip = late; }
	auto irq_func() { return m_irq_func.bind(); }
	auto adc_func() { return m_adc_func.bind(); }
	// Complete externally scheduled host transfers before advancing the chip.
	void set_host_sync(std::function<void (attotime)> sync) { m_host_sync = std::move(sync); }
	void synchronize_to(attotime time);
	u8 read_at(offs_t offset, attotime time);
	void write_at(offs_t offset, u8 data, attotime time);
	// Completed host transfers, at a host E-fall returned by host_cycle().
	// Unlike write_at/read_at, these do not queue another E-high transaction.
	struct host_window { uint64_t rise, fall; };
	host_window host_cycle(attotime earliest_rise) const;
	attotime clock_time(uint64_t tick) const;
	u8 read_latched(offs_t offset, uint64_t fall);
	void write_latched(offs_t offset, u8 data, uint64_t fall);
	u8 read(offs_t offset);
	void write(offs_t offset, u8 data);
	// Call after a zero is written to wave memory: a halted voice can request
	// an interrupt when it reads one.
	void schedule_wakeup();
	uint8_t get_channel_strobe() { return m_channel_strobe; }
	// Byte that the last voice fetched. It stays on the bus in the host half of the slot.
	uint8_t wave_bus() const { return m_wave_bus; }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_clock_changed() override;
	virtual void sound_stream_update(sound_stream &stream) override;
	virtual void rom_bank_pre_change() override;

private:
	enum : uint8_t { FREE, ONESHOT, SYNCAM, SWAP };
	enum : uint8_t { ADDRESS, CHANNEL, SAMPLE };
	enum : uint8_t { HOST_NONE, HOST_WRITE, HOST_ACK, HOST_ADC };
	static constexpr uint8_t REFRESH = 32; // first of the two refresh slots
	struct oscillator
	{
		uint16_t freq = 0;
		uint8_t control = 1;
		uint8_t vol = 0;
		uint8_t data = 0x80;
		uint32_t wavetblpointer = 0;
		uint8_t wavetblsize = 0;
		uint8_t resolution = 0;
		uint32_t accumulator = 0;
		bool start = false; // the swap partner asks this voice to run
		bool irqpend = false;
		uint64_t refreshed = 0; // tick of the last visit or register access
	};
	oscillator m_oscillators[32];

	std::function<void (attotime)> m_host_sync;
	sound_stream *m_stream = nullptr;
	emu_timer *m_timer = nullptr;
	devcb_write_line m_irq_func;
	devcb_read8 m_adc_func;
	int m_output_channels = 1;
	uint32_t m_input_clock = 0;
	uint32_t m_clock_numerator = 0;
	uint32_t m_clock_divider = 1;
	uint32_t m_clock_offset = 0;
	bool m_late_chip = false;
	uint32_t m_e_rise_delay = 0, m_e_fall_delay = 0, m_q_rise_delay = 0;
	uint64_t m_clock_epoch = 0;
	uint8_t m_oscsenabled = 1;
	bool m_scan_jump = false;
	uint8_t m_slot = 0;
	uint8_t m_phase = ADDRESS;
	uint64_t m_tick = 0;
	uint64_t m_next_tick = 4;

	// The address and oscillator controls are latched for the E-low phase.
	uint32_t m_fetch_address = 0;
	uint32_t m_fetch_accumulator = 0;
	uint8_t m_fetch_control = 1;
	uint8_t m_fetch_volume = 0;
	bool m_fetch_carry = false;
	uint8_t m_channel_strobe = 15;
	uint8_t m_wave_bus = 0;

	uint8_t m_host_operation = HOST_NONE;
	uint8_t m_host_address = 0;
	uint8_t m_host_data = 0;
	uint8_t m_held_register = 0;
	uint64_t m_held_until = 0;
	uint8_t m_irq_status = 0; // last request shown in register $E0
	bool m_irq_level = false;
	bool m_irq_new = false; // shown in this slot, so a read does not answer it yet
	uint8_t m_adc_result = 0;
	uint64_t m_adc_tick = 0;

	int32_t m_dac_sample = 0;
	int32_t m_dac_carry = 0; // what the volume of the last slot adds to this one
	uint8_t m_dac_channel = 0;
	int64_t m_audio_sum[16]{};
	uint64_t m_audio_clocks = 0;
	// Like the sound core's output buffers, retain one second of samples.
	// A host bus transfer can advance the chip ahead of the stream's time.
	static constexpr unsigned AUDIO_RATE = 48000;
	std::vector<float> m_audio_buffer;
	uint64_t m_audio_index = 0;
	uint64_t m_audio_end = 0;
	dac_filter m_output_filter;
	dac_filter::modes m_filter_poles{}, m_filter_gains{};
	unsigned m_filter_mode_count = 0;
	bool m_filter_enabled = false;
	double m_filter_state[2 * dac_filter::MODES]{};
	double m_filter_sum = 0;
	uint64_t m_filter_tick = 0;
	int32_t m_filter_sample = 0;

	// DAC output for each volume and data byte, [volume * 256 + data], where a
	// linear DAC gives (data - 128) * volume. VOLUME_UNIT keeps the fraction.
	static constexpr double VOLUME_UNIT = 1 << 14;
	std::vector<int32_t> m_dac_level;
	int32_t m_volume_carry[256]{};
	bool m_iigs_dac = false;
	// On an IIgs the last enabled voice plays 10.1 dB above the others: 3.2 of
	// their slots, where its own slot and both refresh slots are 3. A new level
	// probably loses a tenth of its slot while it settles; a held one does not.
	static constexpr double IIGS_HOLD = 1.1;

	TIMER_CALLBACK_MEMBER(wakeup);
	void synchronize();
	void advance_to(attotime time);
	void advance_ticks(uint64_t target, bool before_host = false);
	void configure_clock();
	uint64_t address_to_sample() const { return 4 * uint64_t(m_clock_divider) + m_e_rise_delay - m_e_fall_delay; }
	uint64_t to_host() const { return m_phase == CHANNEL ? 6 * uint64_t(m_clock_divider) + m_e_fall_delay - m_q_rise_delay : m_phase == SAMPLE ? 4 * uint64_t(m_clock_divider) + m_e_fall_delay - m_e_rise_delay : 0; }
	uint64_t to_sample() const { return m_phase == ADDRESS ? address_to_sample() : m_phase == CHANNEL ? 2 * uint64_t(m_clock_divider) + m_e_rise_delay - m_q_rise_delay : 0; }
	void integrate_to(uint64_t tick);
	void filter_to(uint64_t tick);
	void address_phase();
	void sample_phase();
	void next_slot();
	int slots_until(uint8_t osc) const;
	bool faded(const oscillator &o) const { return m_tick >= o.refreshed + m_input_clock; }
	void refresh(uint8_t osc);
	bool held(uint64_t fall) const { return fall <= m_held_until; }
	uint32_t wave_address(const oscillator &o) const;
	u8 register_read(uint8_t address) const;
	void register_write(uint8_t address, uint8_t data);
	void commit_host();
};

DECLARE_DEVICE_TYPE(ES5503, es5503_device)

#endif // MAME_SOUND_ES5503_H
