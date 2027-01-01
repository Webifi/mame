// license:BSD-3-Clause
// A2FPGA Verilator Co-Simulation Slot Card for Apple II / IIgs (MAME a2bus)

#include "emu.h"
#include "a2fpga.h"

#include <cstdlib>
#include <cstdio>
#include <cstring>

DEFINE_DEVICE_TYPE(A2BUS_A2FPGA, a2bus_a2fpga_device, "a2fpga", "A2FPGA Verilator Co-Sim Card (HDMI)")

a2bus_a2fpga_device::a2bus_a2fpga_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, A2BUS_A2FPGA, tag, owner, clock)
	, device_a2bus_card_interface(mconfig, *this)
	, m_screen(*this, "a2fpga_hdmi")
{
}

a2bus_a2fpga_device::~a2bus_a2fpga_device()
{
	if (m_client) {
		a2fpga_client_close(m_client);
		m_client = nullptr;
	}
}

void a2bus_a2fpga_device::device_add_mconfig(machine_config &config)
{
	SCREEN(config, m_screen, SCREEN_TYPE_RASTER);
	m_screen->set_raw(27'000'000, 858, 0, 720, 525, 0, 480);
	m_screen->set_screen_update(FUNC(a2bus_a2fpga_device::screen_update_a2fpga));
}

uint32_t a2bus_a2fpga_device::screen_update_a2fpga(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	if (m_client) {
		// The Mega II observer only advances co-sim time for slot-visible
		// cycles. A bank-00 spin loop is not observed, so without this the
		// FPGA clock stops and the HDMI frame freezes mid-draw.
		a2fpga_bus_result_t sync_res{};
		a2fpga_client_sync(m_client, attotime_to_14m(machine().time()), &sync_res);
		a2fpga_frame_header_t hdr{};
		int rc = a2fpga_client_get_frame(m_client, m_last_frame_seq, &hdr, m_hdmi_rgb.data(), m_hdmi_rgb.size());
		if (rc == 1) {
			m_last_frame_seq = hdr.frame_seq;
		}
	}
	for (int y = cliprect.min_y; y <= cliprect.max_y && y < 480; y++) {
		uint32_t *dst = &bitmap.pix(y);
		const uint8_t *src = &m_hdmi_rgb[(size_t)y * 720 * 3];
		for (int x = cliprect.min_x; x <= cliprect.max_x && x < 720; x++) {
			dst[x] = rgb_t(src[x * 3 + 0], src[x * 3 + 1], src[x * 3 + 2]);
		}
	}
	return 0;
}

uint64_t a2bus_a2fpga_device::attotime_to_14m(attotime t) const
{
	static constexpr double MASTER_14M_HZ = 14318181.818181818;
	return static_cast<uint64_t>(t.as_double() * MASTER_14M_HZ + 0.5);
}

void a2bus_a2fpga_device::apply_bus_result(const a2fpga_bus_result_t &res)
{
	bool want_irq = (res.irq_n == 0);
	if (want_irq != m_irq_asserted) {
		m_irq_asserted = want_irq;
		if (want_irq) raise_slot_irq();
		else lower_slot_irq();
	}
}

void a2bus_a2fpga_device::device_start()
{
	m_hdmi_rgb.assign(720 * 480 * 3, 0);
	m_last_frame_seq = 0xFFFFFFFFu;

	const char *host = std::getenv("A2FPGA_BRIDGE_HOST");
	const char *port_str = std::getenv("A2FPGA_BRIDGE_PORT");
	const char *mode_str = std::getenv("A2FPGA_TIMING_MODE");
	const char *skew_str = std::getenv("A2FPGA_MAX_SKEW");

	uint16_t port = port_str ? static_cast<uint16_t>(std::atoi(port_str)) : A2FPGA_DEFAULT_PORT;
	m_client = a2fpga_client_connect(host ? host : "127.0.0.1", port);
	if (!m_client) {
		logerror("a2fpga: could not connect to a2fpga_cosim_server at %s:%u (running disconnected)\n",
		         host ? host : "127.0.0.1", port);
		return;
	}

	a2fpga_timing_mode_t mode = (mode_str && std::strcmp(mode_str, "lockstep") == 0)
		? A2FPGA_TIMING_LOCKSTEP : A2FPGA_TIMING_BOUNDED_SKEW;
	uint32_t skew = skew_str ? static_cast<uint32_t>(std::atoi(skew_str)) : 280;
	a2fpga_client_set_mode(m_client, mode, skew);
	a2fpga_client_reset(m_client, 50);
	logerror("a2fpga: connected to co-sim server %s:%u (mode=%s, max_skew=%u)\n",
	         host ? host : "127.0.0.1", port,
	         mode == A2FPGA_TIMING_LOCKSTEP ? "lockstep" : "bounded_skew", skew);
}

void a2bus_a2fpga_device::device_reset()
{
	reset_from_bus();
}

void a2bus_a2fpga_device::device_stop()
{
	fprintf(stderr, "A2FPGA bus cycles forwarded=%llu shr_writes=%llu via_writes=%llu\n", (unsigned long long)m_cycle_count, (unsigned long long)m_shr_writes, (unsigned long long)m_via_writes);
	if (m_client) {
		a2fpga_client_close(m_client);
		m_client = nullptr;
	}
}

void a2bus_a2fpga_device::reset_from_bus()
{
	m_dma_active = false;
	if (m_irq_asserted) {
		m_irq_asserted = false;
		lower_slot_irq();
	}
	if (m_client) {
		a2fpga_client_reset(m_client, 40);
	}
}

#if 1 // second-sight-card has a2bus_mega_cycle
void a2bus_a2fpga_device::mega_dma_w(bool active)
{
	m_dma_active = active;
}

bool a2bus_a2fpga_device::observe_mega_cycle(a2bus_mega_cycle const &cycle, uint8_t &data)
{
	if (!m_client) return false;
	// observer_deliver reports both the PH0-high and PH0-low edges with
	// phased=false. Data is valid at the falling edge, so forward once.
	if (cycle.ph0) return false;

	a2fpga_bus_cycle_t c{};
	c.ticks_14m = attotime_to_14m(cycle.time);
	c.addr      = cycle.address;
	c.data      = cycle.data;
	c.rw_n      = cycle.read ? 1 : 0;
	c.m2sel_n   = cycle.m2sel_n ? 1 : 0;
	c.m2b0      = cycle.m2b0 ? 1 : 0; // bank bit, even if pin 35 is not bonded on this slot
	c.dma_n     = m_dma_active ? 0 : 1;
	c.rdy_n     = 1;
	c.reset_n   = 1;
	c.slot_num  = static_cast<uint8_t>(slotno());
	m_last_14m_tick = c.ticks_14m;
	m_cycle_count++;

	if (!c.rw_n && c.addr >= 0x2000 && c.addr < 0x3900 && c.m2b0)
		m_shr_writes++;
	if (!c.rw_n && (c.addr & 0xff00) == 0xc400)
		m_via_writes++;


	a2fpga_bus_result_t res{};
	if (a2fpga_client_bus_cycle(m_client, &c, &res) != 0) return false;

	apply_bus_result(res);
	set_slot_rdy(res.rdy_n != 0);
	if (cycle.read && res.driven) {
		data = res.data;
		return true;
	}
	return false;
}

bool a2bus_a2fpga_device::synchronize_mega(attotime when)
{
	if (!m_client) return true;
	a2fpga_bus_result_t res{};
	uint64_t target = attotime_to_14m(when);
	if (a2fpga_client_sync(m_client, target, &res) == 0) {
		apply_bus_result(res);
		// A sync only advances simulated time. Its result used to be
		// zero-initialized, so rdy_n==0 pulled /RDY low and, because the
		// observer queue was non-empty, mega_ready() did not release the
		// CPU when a later cycle reported ready. Do not drive /RDY here.
	}
	return true;
}

bool a2bus_a2fpga_device::synchronize_mega_irq(attotime when)
{
	return synchronize_mega(when);
}
#endif

uint8_t a2bus_a2fpga_device::read_c0nx(uint8_t offset)
{
	if (!m_client) return 0xff;
	a2fpga_bus_cycle_t c{};
	c.ticks_14m = attotime_to_14m(machine().time());
	c.addr = static_cast<uint16_t>(0xc080 + (slotno() << 4) + (offset & 0x0f));
	c.rw_n = 1; c.m2sel_n = 0; c.dma_n = 1; c.rdy_n = 1; c.reset_n = 1; c.slot_num = static_cast<uint8_t>(slotno());
	a2fpga_bus_result_t res{};
	if (a2fpga_client_bus_cycle(m_client, &c, &res) == 0) {
		apply_bus_result(res);
		if (res.driven) return res.data;
	}
	return 0xff;
}

void a2bus_a2fpga_device::write_c0nx(uint8_t offset, uint8_t data)
{
	if (!m_client) return;
	a2fpga_bus_cycle_t c{};
	c.ticks_14m = attotime_to_14m(machine().time());
	c.addr = static_cast<uint16_t>(0xc080 + (slotno() << 4) + (offset & 0x0f));
	c.data = data; c.rw_n = 0; c.m2sel_n = 0; c.dma_n = 1; c.rdy_n = 1; c.reset_n = 1; c.slot_num = static_cast<uint8_t>(slotno());
	a2fpga_bus_result_t res{};
	if (a2fpga_client_bus_cycle(m_client, &c, &res) == 0) apply_bus_result(res);
}

uint8_t a2bus_a2fpga_device::read_cnxx(uint8_t offset)
{
	if (!m_client) return 0xff;
	a2fpga_bus_cycle_t c{};
	c.ticks_14m = attotime_to_14m(machine().time());
	c.addr = static_cast<uint16_t>(0xc000 + (slotno() << 8) + offset);
	c.rw_n = 1; c.m2sel_n = 0; c.dma_n = 1; c.rdy_n = 1; c.reset_n = 1; c.slot_num = static_cast<uint8_t>(slotno());
	a2fpga_bus_result_t res{};
	if (a2fpga_client_bus_cycle(m_client, &c, &res) == 0) {
		apply_bus_result(res);
		if (res.driven) return res.data;
	}
	return 0xff;
}

void a2bus_a2fpga_device::write_cnxx(uint8_t offset, uint8_t data)
{
	if (!m_client) return;
	a2fpga_bus_cycle_t c{};
	c.ticks_14m = attotime_to_14m(machine().time());
	c.addr = static_cast<uint16_t>(0xc000 + (slotno() << 8) + offset);
	c.data = data; c.rw_n = 0; c.m2sel_n = 0; c.dma_n = 1; c.rdy_n = 1; c.reset_n = 1; c.slot_num = static_cast<uint8_t>(slotno());
	a2fpga_bus_result_t res{};
	if (a2fpga_client_bus_cycle(m_client, &c, &res) == 0) apply_bus_result(res);
}

uint8_t a2bus_a2fpga_device::read_c800(uint16_t offset)
{
	if (!m_client) return 0xff;
	a2fpga_bus_cycle_t c{};
	c.ticks_14m = attotime_to_14m(machine().time());
	c.addr = static_cast<uint16_t>(0xc800 + (offset & 0x07ff));
	c.rw_n = 1; c.m2sel_n = 0; c.dma_n = 1; c.rdy_n = 1; c.reset_n = 1; c.slot_num = static_cast<uint8_t>(slotno());
	a2fpga_bus_result_t res{};
	if (a2fpga_client_bus_cycle(m_client, &c, &res) == 0) {
		apply_bus_result(res);
		if (res.driven) return res.data;
	}
	return 0xff;
}

void a2bus_a2fpga_device::write_c800(uint16_t offset, uint8_t data)
{
	if (!m_client) return;
	a2fpga_bus_cycle_t c{};
	c.ticks_14m = attotime_to_14m(machine().time());
	c.addr = static_cast<uint16_t>(0xc800 + (offset & 0x07ff));
	c.data = data; c.rw_n = 0; c.m2sel_n = 0; c.dma_n = 1; c.rdy_n = 1; c.reset_n = 1; c.slot_num = static_cast<uint8_t>(slotno());
	a2fpga_bus_result_t res{};
	if (a2fpga_client_bus_cycle(m_client, &c, &res) == 0) apply_bus_result(res);
}
