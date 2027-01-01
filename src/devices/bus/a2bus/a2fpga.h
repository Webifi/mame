// license:BSD-3-Clause
// A2FPGA Verilator Co-Simulation Slot Card for Apple II / IIgs (MAME a2bus)
//
// Features:
//   - Connects MAME's Apple II / IIgs slot bus to a Verilated A2FPGA board model
//     (a2fpga_cosim_server) over TCP RPC.
//   - Exposes the A2FPGA's 720x480 HDMI output as a native second MAME screen
//     (run MAME with -numscreens 2 to view IIgs + A2FPGA HDMI side by side;
//     the standalone Windows viewer can also attach to the same server).
//
// Works on both:
//   - Webifi/mame branch 'apple2gs-accelerators' (slot I/O + ROM + reset + IRQ)
//   - Local 'second-sight-card' branch with a2bus_mega_cycle (define A2FPGA_MAME_MEGA_CYCLES=1)
//
// Environment variables:
//   A2FPGA_BRIDGE_HOST  (default: 127.0.0.1)
//   A2FPGA_BRIDGE_PORT  (default: 19860)
//   A2FPGA_TIMING_MODE  ("lockstep" or "bounded_skew", default: "bounded_skew")
//   A2FPGA_MAX_SKEW     (14M ticks, default: 280)

#ifndef MAME_BUS_A2BUS_A2FPGA_H
#define MAME_BUS_A2BUS_A2FPGA_H

#pragma once

#include "a2bus.h"
#include "screen.h"
#include "a2fpga_bridge.h"

#include <vector>

class a2bus_a2fpga_device : public device_t, public device_a2bus_card_interface
{
public:
	a2bus_a2fpga_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock = 0);
	virtual ~a2bus_a2fpga_device();

#if 1 // second-sight-card has a2bus_mega_cycle
	virtual bool observes_mega_cycles() const override { return true; }
	virtual bool observe_mega_cycle(a2bus_mega_cycle const &cycle, uint8_t &data) override;
	virtual bool synchronize_mega(attotime when) override;
	virtual bool synchronize_mega_irq(attotime when) override;
	virtual void mega_dma_w(bool active) override;
#endif
	virtual void reset_from_bus() override;

	virtual uint8_t read_c0nx(uint8_t offset) override;
	virtual void write_c0nx(uint8_t offset, uint8_t data) override;
	virtual uint8_t read_cnxx(uint8_t offset) override;
	virtual void write_cnxx(uint8_t offset, uint8_t data) override;
	virtual uint8_t read_c800(uint16_t offset) override;
	virtual void write_c800(uint16_t offset, uint8_t data) override;
	virtual bool take_c800() const override { return true; }

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_stop() override ATTR_COLD;

private:
	uint32_t screen_update_a2fpga(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);
	void apply_bus_result(const a2fpga_bus_result_t &res);
	uint64_t attotime_to_14m(attotime t) const;

	required_device<screen_device> m_screen;
	a2fpga_client_t *m_client = nullptr;
	bool m_dma_active = false;
	bool m_irq_asserted = false;
	uint64_t m_last_14m_tick = 0;
	uint64_t m_cycle_count = 0;
	uint64_t m_shr_writes = 0;
	uint64_t m_via_writes = 0;
	uint32_t m_last_frame_seq = 0xFFFFFFFFu;
	std::vector<uint8_t> m_hdmi_rgb;
};

DECLARE_DEVICE_TYPE(A2BUS_A2FPGA, a2bus_a2fpga_device)

#endif // MAME_BUS_A2BUS_A2FPGA_H
