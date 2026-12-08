// license:BSD-3-Clause
// copyright-holders:CFFA3000 contributors

// Apple firmware executes on the host CPU; the AVR is currently an HLE.
// Protocol references below are byte offsets in CFFA.bin V3.1.1.  Board
// configuration and virtual-drive behavior are described in the CFFA3000
// Reference Manual v1.3 and the V3.1 firmware release notes.
// TODO: AVR/CPLD instruction execution, CF/USB transport and FAT volumes,
//       directory, import and new-image menus.  Mounted images are assigned
//       directly; the host interfaces, CDA and virtual Disk II use firmware
//       behavior with measured/inferred asynchronous service timing.

#include "emu.h"
#include "a2cffa3000.h"

#include "imagedev/harddriv.h"


// Standard 6-and-2 translation, also used by the firmware's $50e6 predicate.
static constexpr uint8_t cffa_gcr[64] = {
	0x96,0x97,0x9a,0x9b,0x9d,0x9e,0x9f,0xa6,0xa7,0xab,0xac,0xad,0xae,0xaf,0xb2,0xb3,
	0xb4,0xb5,0xb6,0xb7,0xb9,0xba,0xbb,0xbc,0xbd,0xbe,0xbf,0xcb,0xcd,0xce,0xcf,0xd3,
	0xd6,0xd7,0xd9,0xda,0xdb,0xdc,0xdd,0xde,0xdf,0xe5,0xe6,0xe7,0xe9,0xea,0xeb,0xec,
	0xed,0xee,0xef,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf9,0xfa,0xfb,0xfc,0xfd,0xfe,0xff
};


class cffa_floppy_image_device : public device_t, public device_image_interface
{
public:
	cffa_floppy_image_device(const machine_config &, const char *, device_t *, uint32_t);
	virtual bool is_readable() const noexcept override { return true; }
	virtual bool is_writeable() const noexcept override { return true; }
	virtual bool is_creatable() const noexcept override { return false; }
	virtual bool is_reset_on_load() const noexcept override { return false; }
	virtual const char *image_interface() const noexcept override { return "apple2_flop"; }
	virtual const char *file_extensions() const noexcept override { return "dsk,do,po,nib,2mg"; }
	virtual const char *image_type_name() const noexcept override { return "floppydisk"; }
	virtual const char *image_brief_type_name() const noexcept override { return "flop"; }
	virtual std::pair<std::error_condition, std::string> call_load() override;
	virtual void call_unload() override { flush(); m_track = -1; }
	void seek(unsigned track);
	void flush();
	bool sector(unsigned track, unsigned sector, uint8_t *data);
	uint8_t read();
	void write(uint8_t data);
	bool write_sector(unsigned track, unsigned sector, const uint8_t *data);
	bool format();
	bool sector_image() const { return m_format != 2; }
	uint8_t volume() const { return m_volume; }
	bool readonly() const { return is_readonly() || m_protected; }
protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_stop() override { flush(); }
private:
	unsigned sector_index(unsigned physical) const;
	bool decode(unsigned sector, uint8_t *data) const;
	uint8_t m_data[6656]{};
	int m_track = -1;
	uint16_t m_position = 0;
	uint32_t m_offset = 0;
	uint8_t m_format = 0;
	uint8_t m_volume = 254;
	bool m_dirty = false;
	bool m_ready = false;
	bool m_protected = false;
};


DECLARE_DEVICE_TYPE(CFFA_FLOPPY, cffa_floppy_image_device)
DEFINE_DEVICE_TYPE(CFFA_FLOPPY, cffa_floppy_image_device, "cffa_floppy", "CFFA3000 floppy image")


class a2bus_cffa3000_device;
class cffa_slot_device : public device_t, public device_a2bus_card_interface
{
public:
	cffa_slot_device(const machine_config &, const char *, device_t *, uint32_t);
	virtual uint8_t read_c0nx(uint8_t offset) override;
	virtual void write_c0nx(uint8_t offset, uint8_t data) override;
	virtual uint8_t read_cnxx(uint8_t offset) override;
	virtual void write_cnxx(uint8_t offset, uint8_t data) override;
	virtual uint8_t read_c800(uint16_t offset) override;
	virtual void write_c800(uint16_t offset, uint8_t data) override;
	virtual bool take_c800() const override { return true; }
protected:
	virtual void device_start() override { }
	// A decode window on its parent card, not a second physical bus card.
	virtual void interface_pre_start() override { }
};

DECLARE_DEVICE_TYPE(CFFA_SLOT, cffa_slot_device)
DEFINE_DEVICE_TYPE(CFFA_SLOT, cffa_slot_device, "cffa_slot", "CFFA3000 virtual slot")


class a2bus_cffa3000_device : public device_t, public device_a2bus_card_interface, public device_nvram_interface
{
public:
	friend class cffa_slot_device;
	virtual device_a2bus_card_interface *virtual_slot(unsigned slot) override;
	a2bus_cffa3000_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void nvram_default() override;
	virtual bool nvram_read(util::read_stream &file) override;
	virtual bool nvram_write(util::write_stream &file) override;
	virtual void device_reset() override ATTR_COLD;
	virtual void reset_from_bus() override;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual uint8_t read_cnxx(uint8_t offset) override;
	virtual void write_cnxx(uint8_t offset, uint8_t data) override;
	virtual uint8_t read_c800(uint16_t offset) override;
	virtual void write_c800(uint16_t offset, uint8_t data) override;
	virtual uint8_t read_c0nx(uint8_t offset) override;
	virtual void write_c0nx(uint8_t offset, uint8_t data) override;
	virtual bool take_c800() const override { return true; }

private:
	enum : uint8_t { IDLE, COMMAND, READ, WRITE, COMPLETE };
	TIMER_CALLBACK_MEMBER(service);
	TIMER_CALLBACK_MEMBER(prefetch);
	void schedule(uint8_t state, attotime delay);
	attotime media_time() const;
	void cache_store(unsigned unit, uint32_t block, const uint8_t *data);
	void read_ahead(unsigned unit, uint32_t block);
	std::error_condition media_load(device_image_interface &image);
	void media_unload(device_image_interface &image);
	void command(uint8_t data);
	void cda_next();
	void menu_next();
	void menu_draw();
	void host_code(std::initializer_list<uint8_t> bytes);
	void boot_host();
	cffa_floppy_image_device &floppy(unsigned drive) { return *m_floppy[m_settings[32 + drive] & 1]; }
	bool floppy_present(unsigned drive) { return m_settings[32 + drive] != 0xff && floppy(drive).exists(); }
	harddisk_image_device &disk(unsigned unit) { return *m_disk[m_settings[16 + unit] & 15]; }
	void install_rom();
	uint8_t floppy_io(uint8_t offset, uint8_t data, bool writing);
	void floppy_next();
	void rwts_next();
	void toolbox(uint16_t tool, unsigned parameters, unsigned results);
	void finish(uint8_t error);
	void transfer(uint32_t source, uint32_t destination, uint16_t length);
	void transfer_next();
	uint32_t blocks(unsigned unit);
	uint32_t get(unsigned offset, unsigned length) const;
	void put(unsigned offset, uint32_t data, unsigned length);

	required_region_ptr<uint8_t> m_flash;
	required_device_array<harddisk_image_device, 16> m_disk;
	required_ioport m_dips;
	required_ioport m_timing;
	required_ioport m_units;
	required_ioport m_floppy_slot;
	required_device<cffa_slot_device> m_virtual;
	required_device_array<cffa_floppy_image_device, 2> m_floppy;
	uint8_t m_floppy_rom[256]{};
	uint8_t m_floppy_stage = 0;
	uint8_t m_rwts_stage = 0;
	uint16_t m_rwts_iob = 0;
	uint16_t m_rwts_address = 0;
	uint8_t m_rwts_patch[4]{};
	bool m_rwts_unpatched = false;
	uint8_t m_floppy_drive = 0;
	uint8_t m_floppy_phase = 0;
	uint8_t m_half_track[2]{};
	uint8_t m_floppy_mode = 0;
	uint8_t m_floppy_slot_number = 0;
	bool m_motor = false;
	attotime m_track_ready;
	attotime m_media_available;
	attotime m_avr_release;
	bool m_changed[16]{};
	emu_timer *m_service_timer = nullptr;
	emu_timer *m_prefetch_timer = nullptr;
	uint8_t m_service = IDLE;
	bool m_waiting = false;
	uint32_t m_buffer = 0;
	uint8_t m_cache_data[8][512]{};
	uint32_t m_cache_block[8]{};
	uint8_t m_cache_unit[8]{};
	bool m_cache_valid[8]{};
	uint8_t m_cache_next = 0;
	uint8_t m_prefetch_unit = 0;
	uint32_t m_prefetch_block = 0;
	uint8_t m_ram[0x1000]{};
	uint8_t m_semaphore[8]{};
	uint8_t m_phase = 0;
	uint8_t m_command = 0;
	uint8_t m_unit = 0;
	uint32_t m_block = 0;
	uint32_t m_source = 0;
	uint32_t m_destination = 0;
	uint16_t m_remaining = 0;
	bool m_native = true;
	bool m_smart = false;
	bool m_raw = false;
	uint8_t m_settings[34]{};
	uint8_t m_menu_stage = 0;
	uint8_t m_menu_page = 0;
	uint8_t m_menu_item = 0;
	uint8_t m_menu_command = 0;
	bool m_menu_boot = false;
	uint8_t m_menu_vectors[4]{};
	uint8_t m_menu_screen[1024]{};
	uint8_t m_cda_stage = 0;
	uint8_t m_resume = 0;
	uint8_t m_saved_regs[4]{};
	uint8_t m_saved_zp[8]{};
	uint32_t m_cda_handle = 0;
	uint32_t m_cda_pointer = 0;
	attotime m_cda_check;
};

ROM_START(cffa3000)
	ROM_REGION(0x20000, "flash", ROMREGION_ERASEFF)
	ROM_LOAD_OPTIONAL("cffa3000.bin", 0, 0x1c566, CRC(ecb0e959) SHA1(2414ed9abac224d04bcf8d1d2567c3841237dac8))
ROM_END

static INPUT_PORTS_START(cffa3000)
	PORT_START("dips")
	PORT_DIPNAME(0x08, 0x00, "Apple III (DIP 4)")
	PORT_DIPSETTING(0x00, DEF_STR(Off))
	PORT_DIPSETTING(0x08, DEF_STR(On))
	PORT_DIPNAME(0x40, 0x40, "Apple IIgs (DIP 7)")
	PORT_DIPSETTING(0x00, DEF_STR(Off))
	PORT_DIPSETTING(0x40, DEF_STR(On))

	// CF default: Kennaway, KansasFest 2021, slides 9-10 (600+ us prefetch).
	// https://www.kansasfest.org/wp-content/uploads/2022/08/KFest2021-Kennaway-video-cffa3000.pdf
	PORT_START("timing")
	PORT_CONFNAME(0x03, 0x00, "Media access time (approximate)")
	PORT_CONFSETTING(0x00, "CompactFlash (600 us)")
	PORT_CONFSETTING(0x01, "1 ms")
	PORT_CONFSETTING(0x02, "10 ms")
	PORT_CONFSETTING(0x03, "100 ms")
	PORT_CONFNAME(0x04, 0x04, "Read ahead (CPLD v6)")
	PORT_CONFSETTING(0x00, DEF_STR(Off))
	PORT_CONFSETTING(0x04, DEF_STR(On))

	// V3.1.1 setting 12 defaults to six ($40cc); unused assignments stay offline.
	PORT_START("units")
	PORT_CONFNAME(0x1f, 6, "SmartPort devices")
	PORT_CONFSETTING(1, "1")
	PORT_CONFSETTING(2, "2")
	PORT_CONFSETTING(3, "3")
	PORT_CONFSETTING(4, "4")
	PORT_CONFSETTING(5, "5")
	PORT_CONFSETTING(6, "6")
	PORT_CONFSETTING(7, "7")
	PORT_CONFSETTING(8, "8")
	PORT_CONFSETTING(9, "9")
	PORT_CONFSETTING(10, "10")
	PORT_CONFSETTING(11, "11")
	PORT_CONFSETTING(12, "12")
	PORT_CONFSETTING(13, "13")
	PORT_CONFSETTING(14, "14")
	PORT_CONFSETTING(15, "15")
	PORT_CONFSETTING(16, "16")
	PORT_START("floppy_slot")
	PORT_CONFNAME(0x07, 0, "Disk II slot")
	PORT_CONFSETTING(0, "None")
	PORT_CONFSETTING(4, "4")
	PORT_CONFSETTING(5, "5")
	PORT_CONFSETTING(6, "6")
	PORT_CONFSETTING(7, "7")
INPUT_PORTS_END

a2bus_cffa3000_device::a2bus_cffa3000_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	device_t(mconfig, A2BUS_CFFA3000, tag, owner, clock),
	device_a2bus_card_interface(mconfig, *this),
	device_nvram_interface(mconfig, *this),
	m_flash(*this, "flash"),
	m_disk(*this, "disk%u", 0U),
	m_dips(*this, "dips"),
	m_timing(*this, "timing"),
	m_units(*this, "units"),
	m_floppy_slot(*this, "floppy_slot"),
	m_virtual(*this, "virtual"),
	m_floppy(*this, "floppy%u", 0U)
{
}

void a2bus_cffa3000_device::device_add_mconfig(machine_config &config)
{
	CFFA_SLOT(config, m_virtual, 0);
	for (auto &floppy : m_floppy)
		CFFA_FLOPPY(config, floppy, 0);
	for (auto &disk : m_disk)
	{
		HARDDISK(config, disk, 0);
		disk->set_device_load(FUNC(a2bus_cffa3000_device::media_load));
		disk->set_device_unload(FUNC(a2bus_cffa3000_device::media_unload));
	}
}

std::error_condition a2bus_cffa3000_device::media_load(device_image_interface &image)
{
	media_unload(image);
	return std::error_condition();
}

void a2bus_cffa3000_device::media_unload(device_image_interface &image)
{
	for (unsigned unit = 0; unit < m_disk.size(); unit++)
		if (m_settings[16 + unit] < 16 && &image == m_disk[m_settings[16 + unit]].target())
			m_changed[unit] = true;
	std::fill(std::begin(m_cache_valid), std::end(m_cache_valid), false);
	if (m_prefetch_timer)
		m_prefetch_timer->adjust(attotime::never);
}

const tiny_rom_entry *a2bus_cffa3000_device::device_rom_region() const
{
	return ROM_NAME(cffa3000);
}

ioport_constructor a2bus_cffa3000_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(cffa3000);
}

void a2bus_cffa3000_device::device_start()
{
	m_service_timer = timer_alloc(FUNC(a2bus_cffa3000_device::service), this);
	m_prefetch_timer = timer_alloc(FUNC(a2bus_cffa3000_device::prefetch), this);
	save_item(NAME(m_changed));
	save_item(NAME(m_service));
	save_item(NAME(m_waiting));
	save_item(NAME(m_buffer));
	save_item(NAME(m_cache_data));
	save_item(NAME(m_cache_block));
	save_item(NAME(m_cache_unit));
	save_item(NAME(m_cache_valid));
	save_item(NAME(m_cache_next));
	save_item(NAME(m_prefetch_unit));
	save_item(NAME(m_prefetch_block));
	save_item(NAME(m_ram));
	save_item(NAME(m_semaphore));
	save_item(NAME(m_phase));
	save_item(NAME(m_command));
	save_item(NAME(m_unit));
	save_item(NAME(m_block));
	save_item(NAME(m_source));
	save_item(NAME(m_destination));
	save_item(NAME(m_remaining));
	save_item(NAME(m_native));
	save_item(NAME(m_smart));
	save_item(NAME(m_raw));
	save_item(NAME(m_cda_stage));
	save_item(NAME(m_resume));
	save_item(NAME(m_saved_regs));
	save_item(NAME(m_saved_zp));
	save_item(NAME(m_cda_handle));
	save_item(NAME(m_cda_pointer));
	save_item(NAME(m_cda_check));
	save_item(NAME(m_settings));
	save_item(NAME(m_menu_stage));
	save_item(NAME(m_menu_page));
	save_item(NAME(m_menu_item));
	save_item(NAME(m_menu_command));
	save_item(NAME(m_menu_boot));
	save_item(NAME(m_menu_vectors));
	save_item(NAME(m_menu_screen));
	save_item(NAME(m_floppy_rom));
	save_item(NAME(m_floppy_stage));
	save_item(NAME(m_rwts_stage));
	save_item(NAME(m_rwts_iob));
	save_item(NAME(m_rwts_address));
	save_item(NAME(m_rwts_patch));
	save_item(NAME(m_rwts_unpatched));
	save_item(NAME(m_floppy_drive));
	save_item(NAME(m_floppy_phase));
	save_item(NAME(m_half_track));
	save_item(NAME(m_floppy_mode));
	save_item(NAME(m_floppy_slot_number));
	save_item(NAME(m_motor));
	save_item(NAME(m_track_ready));
	save_item(NAME(m_media_available));
	save_item(NAME(m_avr_release));
}

void a2bus_cffa3000_device::device_reset()
{
	if (std::all_of(&m_flash[0], &m_flash[0] + 0x20000, [](uint8_t data) { return data == 0xff; }))
	{
		std::fill(std::begin(m_ram), std::end(m_ram), 0xff);
		reset_from_bus();
		osd_printf_warning("CFFA3000 (partial) requires cffa3000.bin; card firmware unavailable\n");
		return;
	}
	// V3.1 release notes: Apple III uses 6502 code even with DIP 7 on.
	m_native = BIT(m_dips->read(), 6) && !BIT(m_dips->read(), 3);
	std::fill(std::begin(m_ram), std::end(m_ram), 0xc8);
	unsigned const base = m_native ? 0x204e : 0x1a4e;
	std::copy_n(&m_flash[base + 0x200], 0x400, &m_ram[0xc00]);
	// The AVR installs the slot page using the relocation list at $CnE0.
	std::copy_n(&m_flash[base + 0x100], 0x100, &m_ram[slotno() << 8]);
	unsigned const page = slotno() << 8;
	if (m_ram[page + 0xe0] == 0x42)
		for (unsigned i = 0xe1; i < 0xff && m_ram[page + i]; i++)
			m_ram[page + m_ram[page + i]] = 0xc0 + slotno();
	m_floppy_slot_number = m_settings[8];
	install_rom();
	// Retain the firmware defaults at $CFC0..CFC2, including the boot-key delay.
	// Menu settings override the factory boot-key delay after NVRAM load.
	m_ram[0xfc0] = m_settings[1];
	m_ram[0xfc1] = m_settings[2];
	m_ram[0xfc2] = m_settings[3];
	reset_from_bus();
}

void a2bus_cffa3000_device::reset_from_bus()
{
	std::fill(std::begin(m_semaphore), std::end(m_semaphore), 0);
	m_ram[0xfc4] = 0;
	m_ram[0xfd3] = 0;
	m_ram[0xfeb] = 0;
	m_service_timer->adjust(attotime::never);
	m_prefetch_timer->adjust(attotime::never);
	m_service = IDLE;
	m_waiting = false;
	std::fill(std::begin(m_cache_valid), std::end(m_cache_valid), false);
	m_cache_next = 0;
	std::fill(std::begin(m_changed), std::end(m_changed), true);
	m_phase = 0;
	m_command = 0;
	m_remaining = 0;
	m_cda_stage = 0;
	m_floppy_stage = 0;
	m_rwts_stage = 0;
	m_rwts_unpatched = false;
	m_menu_stage = 0;
	m_floppy_mode = 0;
	m_motor = false;
	m_track_ready = attotime::zero;
	m_media_available = machine().time();
	m_avr_release = machine().time();
	m_cda_check = attotime::zero;
}

uint8_t a2bus_cffa3000_device::read_cnxx(uint8_t offset)
{
	return m_floppy_slot_number == slotno() ? m_floppy_rom[offset] : m_ram[(slotno() << 8) | offset];
}

void a2bus_cffa3000_device::write_cnxx(uint8_t offset, uint8_t data)
{
	if (m_floppy_slot_number == slotno())
		m_floppy_rom[offset] = data;
	else
		m_ram[(slotno() << 8) | offset] = data;
}

uint8_t a2bus_cffa3000_device::read_c800(uint16_t offset)
{
	if (offset >= 0x7f0 && offset < 0x7f8)
		return offset == 0x7f0 && machine().time() < m_avr_release ? 0x80 : 0;
	return m_ram[0x800 + offset];
}

void a2bus_cffa3000_device::write_c800(uint16_t offset, uint8_t data)
{
	if (offset >= 0x7f0 && offset < 0x7f8)
	{
		m_semaphore[offset & 7] = !BIT(data, 0);
		if (offset == 0x7f0 && BIT(data, 0) && m_waiting)
		{
			m_waiting = false;
			m_service_timer->adjust(attotime::zero);
		}
		else if (offset == 0x7f0 && BIT(data, 0) && m_service == IDLE)
		{
			if (m_ram[0xfd3])
				// Measured cached-block mapping takes about 300 Apple II cycles.
				// Keep this independent of the host accelerator clock.
				schedule(COMMAND, attotime::from_usec(300));
			else if (m_phase && !m_ram[0xfc4])
				schedule(COMPLETE, attotime::from_usec(4));
		}
		return;
	}
	m_ram[0x800 + offset] = data;
}

attotime a2bus_cffa3000_device::media_time() const
{
	static constexpr unsigned usec[] = { 600, 1000, 10000, 100000 };
	return attotime::from_usec(usec[m_timing->read() & 3]);
}

void a2bus_cffa3000_device::schedule(uint8_t state, attotime delay)
{
	m_service = state;
	m_service_timer->adjust(delay);
}

void a2bus_cffa3000_device::cache_store(unsigned unit, uint32_t block, const uint8_t *data)
{
	unsigned const entry = m_cache_next;
	std::copy_n(data, 512, m_cache_data[entry]);
	m_cache_unit[entry] = unit;
	m_cache_block[entry] = block;
	m_cache_valid[entry] = true;
	m_cache_next = (entry + 1) & 7;
}

void a2bus_cffa3000_device::read_ahead(unsigned unit, uint32_t block)
{
	if (!BIT(m_timing->read(), 2) || block >= blocks(unit))
		return;
	if (!m_prefetch_timer->expire().is_never() && m_prefetch_unit == unit && m_prefetch_block == block)
		return;
	for (unsigned i = 0; i < std::size(m_cache_valid); i++)
		if (m_cache_valid[i] && m_cache_unit[i] == unit && m_cache_block[i] == block)
			return;
	m_prefetch_unit = unit;
	m_prefetch_block = block;
	m_media_available = std::max(machine().time(), m_media_available) + media_time();
	m_prefetch_timer->adjust(m_media_available - machine().time());
}

TIMER_CALLBACK_MEMBER(a2bus_cffa3000_device::prefetch)
{
	// AVR $edfc queues one block ahead while $f084 waits for the host copy.
	// Its eight cache descriptors start at AVR SRAM $0501.
	uint8_t data[512];
	if (disk(m_prefetch_unit).exists() && disk(m_prefetch_unit).read(m_prefetch_block, data))
		cache_store(m_prefetch_unit, m_prefetch_block, data);
}

TIMER_CALLBACK_MEMBER(a2bus_cffa3000_device::service)
{
	// Never process a request as a side effect of a host/debugger read.  The
	// original host code spins in $CC23 and remains interruptible throughout.
	// Four microseconds is the AVR timer tick ($42ac/$4b2e), used here as an
	// HLE polling quantum, not a cycle-exact AVR dispatch time.
	// Resume a blocked AVR transaction on release, avoiding scheduler phase
	// locking against the host's acquire/release polling loop.
	if (m_semaphore[0])
	{
		m_waiting = true;
		return;
	}
	if (!m_ram[0xfeb])
	{
		m_service_timer->adjust(attotime::from_usec(4));
		return;
	}
	// $ebfa..$ec16 and $f098..$f0a0 bound a mailbox critical section.
	// At the inferred 16 MHz AVR clock, allow 32 cycles including XMEM waits.
	m_avr_release = machine().time() + attotime::from_ticks(32, 16'000'000);
	uint8_t const state = m_service;
	m_service = IDLE;
	switch (state)
	{
	case COMMAND:
		m_command = m_ram[0xfd3];
		m_ram[0xfd3] = 0;
		command(m_command);
		m_command = 0;
		break;

	case READ:
		if (!disk(m_unit).exists() || !disk(m_unit).read(m_block, &m_ram[0x800]))
		{
			finish(0x27);
			break;
		}
		if (BIT(m_timing->read(), 2))
			cache_store(m_unit, m_block, &m_ram[0x800]);
		if (m_raw)
			finish(0);
		else
			transfer(0xc800, m_buffer, 512);
		read_ahead(m_unit, m_block + 1);
		break;

	case COMPLETE:
		if (m_remaining)
			transfer_next();
		else if (m_menu_stage)
			menu_next();
		else if (m_rwts_stage)
			rwts_next();
		else if (m_floppy_stage)
			floppy_next();
		else if (m_cda_stage)
			cda_next();
		else if (m_phase == 2)
		{
			m_media_available = std::max(machine().time(), m_media_available) + media_time();
			schedule(WRITE, m_media_available - machine().time());
		}
		else
		{
			m_phase = 0;
			finish(0);
		}
		break;

	case WRITE:
		{
			uint8_t error = 0;
			if (disk(m_unit).is_readonly())
				error = 0x2b;
			else if (!disk(m_unit).write(m_block, &m_ram[0x800]))
				error = 0x27;
			m_phase = 0;
			finish(error);
		}
		break;
	}
}

uint8_t a2bus_cffa3000_device::read_c0nx(uint8_t offset)
{
	return m_floppy_slot_number == slotno() ? floppy_io(offset, 0, false) : 0xff;
}

void a2bus_cffa3000_device::write_c0nx(uint8_t offset, uint8_t data)
{
	if (m_floppy_slot_number == slotno())
		floppy_io(offset, data, true);
}

uint32_t a2bus_cffa3000_device::get(unsigned offset, unsigned length) const
{
	uint32_t result = 0;
	for (unsigned i = 0; i < length; i++)
		result |= uint32_t(m_ram[offset + i]) << (8 * i);
	return result;
}

void a2bus_cffa3000_device::put(unsigned offset, uint32_t data, unsigned length)
{
	for (unsigned i = 0; i < length; i++)
		m_ram[offset + i] = data >> (8 * i);
}

uint32_t a2bus_cffa3000_device::blocks(unsigned unit)
{
	if (unit >= m_disk.size() || m_settings[16 + unit] == 0xff || !disk(unit).exists())
		return 0;
	auto const &info = disk(unit).get_info();
	return info.cylinders * info.heads * info.sectors;
}

void a2bus_cffa3000_device::finish(uint8_t error)
{
	// V3.1.1 $7374 returns $0200 even for status and error responses.
	if (m_smart)
		put(0xfc6, 512, 2);
	m_ram[0xfc5] = error;
	m_ram[0xfc8] = (m_ram[0xfc8] & 0xfe) | (error ? 1 : 0);
	m_ram[0xfc4] = 2;
}

void a2bus_cffa3000_device::transfer(uint32_t source, uint32_t destination, uint16_t length)
{
	m_source = source;
	m_destination = destination;
	m_remaining = length;
	m_phase = 1;
	transfer_next();
}

void a2bus_cffa3000_device::transfer_next()
{
	uint32_t const source = m_source;
	uint32_t const destination = m_destination;
	unsigned const length = m_native ? std::min({unsigned(m_remaining), 0x10000U - (source & 0xffff), 0x10000U - (destination & 0xffff)}) : m_remaining;
	m_remaining -= length;
	m_source += length;
	m_destination += length;
	// Reproduce the AVR's parameterization of its host-side copy templates.
	if (m_native)
	{
		std::copy_n(&m_flash[0x2868], 0x22, &m_ram[0xa40]);
		m_ram[0xa43] = source >> 16;
		m_ram[0xa47] = destination >> 16;
		put(0xa50, length - 1, 2);
		put(0xa53, source, 2);
		put(0xa56, destination, 2);
	}
	else if (length == 512)
	{
		std::copy_n(&m_flash[0x2837], 0x12, &m_ram[0xa40]);
		put(0xa43, source, 2);
		put(0xa46, destination, 2);
		put(0xa49, source + 256, 2);
		put(0xa4c, destination + 256, 2);
	}
	else
	{
		std::copy_n(&m_flash[0x2849], 0xf, &m_ram[0xa40]);
		m_ram[0xa41] = length;
		put(0xa46, source, 2);
		put(0xa49, destination, 2);
	}
	put(0xfc9, 0xca40, 2);
	m_ram[0xfc4] = 0x0a;
}

// Persistent card settings use the V3.1.1 defaults at flash $40c0.
void a2bus_cffa3000_device::nvram_default()
{
	std::copy_n(&m_flash[0x40c0], 16, m_settings);
	m_settings[8] = m_floppy_slot->read();
	m_settings[12] = m_units->read();
	for (unsigned i = 0; i < 16; i++)
		m_settings[16 + i] = i;
	m_settings[32] = 0;
	m_settings[33] = 1;
}

bool a2bus_cffa3000_device::nvram_read(util::read_stream &file)
{
	auto const [error, actual] = read(file, m_settings, sizeof(m_settings));
	if (error || actual != sizeof(m_settings) || m_settings[8] > 7 || m_settings[12] < 1 || m_settings[12] > 16)
		return false;
	for (unsigned i = 16; i < 32; i++)
		if (m_settings[i] != 0xff && m_settings[i] >= 16)
			return false;
	for (unsigned i = 32; i < 34; i++)
		if (m_settings[i] != 0xff && m_settings[i] >= 2)
			return false;
	return true;
}

bool a2bus_cffa3000_device::nvram_write(util::write_stream &file)
{
	auto const [error, actual] = write(file, m_settings, sizeof(m_settings));
	return !error && actual == sizeof(m_settings);
}

void a2bus_cffa3000_device::host_code(std::initializer_list<uint8_t> bytes)
{
	std::copy(bytes.begin(), bytes.end(), &m_ram[0xa40]);
	put(0xfc9, 0xca40, 2);
	m_phase = 1;
	m_ram[0xfc4] = 0x0a;
}

void a2bus_cffa3000_device::menu_draw()
{
	std::fill(std::begin(m_menu_screen), std::end(m_menu_screen), 0xa0);
	auto line = [this](unsigned row, std::string_view text, bool inverse = false)
	{
		unsigned const base = ((row & 7) << 7) + (row >> 3) * 40;
		for (unsigned col = 0; col < std::min(size_t(40), text.size()); col++)
			m_menu_screen[base + col] = inverse ? ((text[col] >= 'a' && text[col] <= 'z' ? text[col] - 32 : text[col]) & 0x3f) : (text[col] | 0x80);
	};
	auto label = [this](unsigned offset) { return std::string(reinterpret_cast<const char *>(&m_flash[offset])); };
	line(0, label(0x15b));
	if (!m_menu_page)
	{
		line(2, "Main Menu");
		line(4, label(0x18c8) + ": " + (m_settings[8] ? std::to_string(m_settings[8]) : "None"), m_menu_item == 0);
		line(5, label(0x18d5), m_menu_item == 1);
		line(6, label(0x18e9) + ": " + std::to_string(m_settings[12]), m_menu_item == 2);
		line(7, label(0x18fb), m_menu_item == 3);
		line(8, label(0x193b), m_menu_item == 4);
		line(9, label(0x194a), m_menu_item == 5);
		line(11, "Boot (Reboot)", m_menu_item == 6);
		line(12, "Exit", m_menu_item == 7);
	}
	else if (m_menu_page == 1)
	{
		line(2, label(0x18d5));
		for (unsigned i = 0; i < 2; i++)
			line(4 + i, util::string_format("%u: %s", i + 1, floppy_present(i) ? floppy(i).basename() : "No disk"), m_menu_item == i);
		line(21, "Left/Right: image  Delete: unassign");
	}
	else if (m_menu_page == 2)
	{
		line(2, label(0x18fb));
		for (unsigned i = 0; i < m_settings[12]; i++)
			line(4 + i, util::string_format("%2u: %s", i + 1, blocks(i) ? disk(i).basename() : "No disk"), m_menu_item == i);
		line(21, "Left/Right: image  Delete: unassign");
	}
	else if (m_menu_page == 3)
	{
		line(2, label(0xdc3));
		line(4, "Install IIgs CDA: " + std::string(m_settings[5] ? "Yes" : "No"), m_menu_item == 0);
		line(5, label(0x19a2) + ": " + std::to_string(m_settings[3]), m_menu_item == 1);
		line(6, label(0x1989) + ": " + std::string(m_settings[10] ? "Yes" : "No"), m_menu_item == 2);
		line(7, label(0x19e0), m_menu_item == 3);
	}
	else
	{
		line(2, label(0x194a));
		line(4, "CPLD version 6");
		line(6, label(0xc1c));
		line(7, label(0xbfd));
		line(10, label(0xbda));
		line(11, label(0xbc2));
		line(12, label(0xba3));
		line(14, util::string_format("DIP switches: $%02X", m_dips->read()));
	}
	line(23, "A/Z: move  Return: select  Esc: back");
	std::copy_n(m_menu_screen, 512, &m_ram[0x800]);
	m_menu_stage = 3;
	transfer(0xc800, 0x400, 512);
}

void a2bus_cffa3000_device::menu_next()
{
	switch (m_menu_stage)
	{
	case 1:
		std::copy_n(&m_ram[0x840], 4, m_menu_vectors);
		// $fb16 calls the monitor's text, input, output and normal setup.
		m_menu_stage = 2;
		host_code({ 0x20,0x2f,0xfb, 0x20,0x84,0xfe, 0x20,0x89,0xfe, 0x20,0x93,0xfe, 0x8d,0x0c,0xc0, 0x2c,0x10,0xc0, 0x60 });
		return;
	case 2:
		menu_draw();
		return;
	case 3:
		std::copy_n(m_menu_screen + 512, 512, &m_ram[0x800]);
		m_menu_stage = 4;
		transfer(0xc800, 0x600, 512);
		return;
	case 4:
		m_menu_stage = 5;
		host_code({ 0xad,0x00,0xc0, 0x8d,0xc5,0xcf, 0x2c,0x10,0xc0, 0x60 });
		return;
	case 5:
		{
			uint8_t const key = m_ram[0xfc5];
			m_menu_stage = 4;
			if (!(key & 0x80))
			{
				menu_next();
				return;
			}
			unsigned const ch = key & 0x7f;
			unsigned const count = !m_menu_page ? 8 : m_menu_page == 1 ? 2 : m_menu_page == 2 ? m_settings[12] : m_menu_page == 3 ? 4 : 1;
			if (ch == 2 || ch == 0x1b || (!m_menu_page && ch == 13 && m_menu_item >= 6))
			{
				if (m_menu_page && ch != 2)
				{
					m_menu_page = m_menu_item = 0;
					menu_draw();
					return;
				}
				m_menu_boot = ch == 2 || (!m_menu_page && ch == 13 && m_menu_item == 6) || m_menu_command == 0xa9 || m_menu_command == 0xaa;
				m_menu_stage = 6;
				std::copy_n(m_menu_vectors, 4, &m_ram[0x840]);
				transfer(0xc840, 0x36, 4);
				return;
			}
			if (ch == 11 || ch == 'A' || ch == 'a')
				m_menu_item = (m_menu_item + count - 1) % count;
			else if (ch == 10 || ch == 'Z' || ch == 'z')
				m_menu_item = (m_menu_item + 1) % count;
			else if (ch >= '1' && ch <= '9' && ch - '1' < count)
				m_menu_item = ch - '1';
			else if (!m_menu_page && (ch == 8 || ch == 21 || ch == 13))
			{
				if (m_menu_item == 0)
				{
					int slot = m_settings[8];
					slot += ch == 8 ? -1 : 1;
					if (slot < 0) slot = 7;
					else if (slot > 7) slot = 0;
					else if (slot > 0 && slot < 4 && m_native) slot = ch == 8 ? 0 : 4;
					m_floppy_slot_number = m_settings[8] = slot;
					install_rom();
				}
				else if (m_menu_item == 2)
					m_settings[12] = (m_settings[12] + (ch == 8 ? 14 : 0)) % 16 + 1;
				else
				{
					m_menu_page = m_menu_item == 1 ? 1 : m_menu_item == 3 ? 2 : m_menu_item == 4 ? 3 : 4;
					m_menu_item = 0;
				}
			}
			else if (m_menu_page == 1)
			{
				uint8_t &assignment = m_settings[32 + m_menu_item];
				floppy(m_menu_item).flush();
				if (ch == 127 || ch == 4 || ch == '-')
					assignment = 0xff;
				else if (ch == 8 || ch == 21 || ch == 13)
				{
					assignment = (assignment + 1) & 1;
					// An image cannot be assigned to both virtual drives.
					if (m_settings[32 + (m_menu_item ^ 1)] == assignment)
						m_settings[32 + (m_menu_item ^ 1)] = 0xff;
				}
			}
			else if (m_menu_page == 2)
			{
				uint8_t &assignment = m_settings[16 + m_menu_item];
				if (ch == 127 || ch == 4 || ch == '-') assignment = 0xff;
				else if (ch == 8 || ch == 21 || ch == 13)
				{
					assignment = (assignment + (ch == 8 ? 15 : 1)) & 15;
					for (unsigned i = 0; i < 16; i++)
						if (i != m_menu_item && m_settings[16 + i] == assignment)
						{
							m_settings[16 + i] = 0xff;
							m_changed[i] = true;
						}
				}
				m_changed[m_menu_item] = true;
				std::fill(std::begin(m_cache_valid), std::end(m_cache_valid), false);
				m_prefetch_timer->adjust(attotime::never);
			}
			else if (m_menu_page == 3 && (ch == 8 || ch == 21 || ch == 13))
			{
				if (!m_menu_item) m_settings[5] ^= 1;
				else if (m_menu_item == 1) m_settings[3] = (m_settings[3] + (ch == 8 ? 9 : 1)) % 10;
				else if (m_menu_item == 2) m_settings[10] ^= 1;
				else
				{
					nvram_default();
					m_floppy_slot_number = m_settings[8];
					install_rom();
				}
				m_ram[0xfc2] = m_settings[3];
			}
			menu_draw();
			return;
		}
	case 6:
		m_menu_stage = 0;
		m_phase = 0;
		std::copy_n(m_saved_regs, 4, &m_ram[0xfc5]);
		if (m_menu_boot)
			boot_host();
		else
			finish(0);
		return;
	case 7:
		m_menu_stage = 8;
		transfer(0xfffc, 0xc840, 2);
		return;
	case 8:
		m_menu_stage = 0;
		m_phase = 0;
		put(0xfc9, get(0x840, 2), 2);
		m_ram[0xfc4] = 0x0c;
		return;
	}
}

// $fa10/$fa60 read the host RESET vector and jump to it.
// Keep the jump and all resulting soft-switch writes on the Apple CPU.
void a2bus_cffa3000_device::boot_host()
{
	for (auto &image : m_floppy)
		image->flush();
	// $f21c invalidates the warm-start vector before requesting RESET.
	m_menu_stage = 7;
	host_code({ 0xa9,0x00, 0x8d,0xf3,0x03, 0x8d,0xf4,0x03, 0x2c,0x10,0xc0, 0x20,0x58,0xfc, 0x60 });
}

// Toolbox arguments and results use the unmodified $CC80 host callback.
// $932c..$948a installs the 82-byte CDA record at flash $0098; $fe8a
// preserves $003c..$0043 around InstallCDA.  No host memory is DMA-written.
void a2bus_cffa3000_device::toolbox(uint16_t tool, unsigned parameters, unsigned results)
{
	put(0x800, tool, 2);
	put(0x802, results, 2);
	put(0x804, parameters, 2);
	m_phase = 1;
	m_ram[0xfc4] = 0x1a;
}

void a2bus_cffa3000_device::cda_next()
{
	switch (m_cda_stage++)
	{
	case 1:
		// $924a validates the record with FindHandle and GetHandleSize.
		put(0x810, m_cda_pointer, 4);
		toolbox(0x1a02, 2, 2);
		return;
	case 2:
		if (!get(0x806, 2) && get(0x808, 4))
		{
			m_cda_handle = get(0x808, 4);
			put(0x810, m_cda_handle, 4);
			m_cda_stage = 12;
			toolbox(0x1802, 2, 2);
			return;
		}
		[[fallthrough]];
	case 3:
		m_cda_stage = 4;
		put(0x810, 0x5c00, 2);
		toolbox(0x2003, 1, 1);
		return;
	case 4:
		if (get(0x806, 2))
			break;
		put(0x816, get(0x808, 2), 2);
		put(0x818, 0x52, 4);
		put(0x814, 0x8018, 2);
		put(0x810, 0, 4);
		toolbox(0x0902, 6, 2);
		return;
	case 5:
		if (get(0x806, 2) || !get(0x808, 4))
			break;
		m_cda_handle = get(0x808, 4);
		transfer(m_cda_handle, 0xc800, 4);
		return;
	case 6:
		m_cda_pointer = get(0x800, 4);
		if (!m_cda_pointer)
			break;
		std::copy_n(&m_flash[0x98], 0x52, &m_ram[0x800]);
		put(0x812, m_cda_pointer + 0x21, 4);
		put(0x816, m_cda_pointer + 0x20, 4);
		m_ram[0x810] = '0' + slotno();
		m_ram[0x83c] = 0xc0 + slotno();
		transfer(0xc800, m_cda_pointer, 0x52);
		return;
	case 7:
		transfer(0x3c, 0xc840, 8);
		return;
	case 8:
		std::copy_n(&m_ram[0x840], 8, m_saved_zp);
		put(0x810, m_cda_handle, 4);
		toolbox(0x0f05, 2, 0);
		return;
	case 9:
		std::copy_n(m_saved_zp, 8, &m_ram[0x840]);
		transfer(0xc840, 0x3c, 8);
		return;
	case 12:
		if (!get(0x806, 2) && get(0x808, 4) == 0x52)
		{
			m_cda_stage = 11;
			transfer(m_cda_pointer, 0xc800, 17);
			return;
		}
		m_cda_stage = 3;
		cda_next();
		return;
	case 11:
		if (!std::equal(&m_flash[0x98], &m_flash[0xa8], &m_ram[0x800]) || m_ram[0x810] != '0' + slotno())
		{
			m_cda_stage = 3;
			cda_next();
			return;
		}
		break;
	}
	m_cda_stage = 0;
	m_phase = 0;
	std::copy_n(m_saved_regs, 4, &m_ram[0xfc5]);
	command(m_resume);
}

void a2bus_cffa3000_device::command(uint8_t data)
{
	m_smart = data == 0xa8;
	m_raw = data < 0x80;
	logerror("command %02x ProDOS %02x unit %02x block %04x SmartPort %02x\n", data, m_ram[0xfd4], m_ram[0xfd5], get(0xfd8, 2), m_ram[0xfda]);
	// $973a retries installation every 750,000 four-microsecond ticks.
	if (m_native && m_settings[5] && (data == 0xa0 || data == 0xa2 || data == 0xa6 || data == 0xa8) && machine().time() >= m_cda_check)
	{
		m_cda_check = machine().time() + attotime::from_seconds(3);
		m_resume = data;
		std::copy_n(&m_ram[0xfc5], 4, m_saved_regs);
		m_cda_stage = m_cda_handle ? 1 : 3;
		cda_next();
		return;
	}
	if (data == 0xa4 || data == 0xa5 || data == 0xa9 || data == 0xaa)
	{
		m_menu_command = data;
		m_menu_boot = false;
		m_menu_stage = 1;
		m_menu_page = 0;
		m_menu_item = 0;
		std::copy_n(&m_ram[0xfc5], 4, m_saved_regs);
		transfer(0x36, 0xc840, 4);
		return;
	}
	if (data == 0xa1)
	{
		// $5c58 reports the error passed in X, using the host output routine.
		uint8_t const error = m_ram[0xfc6];
		unsigned const offset = error == 0xff ? 0x600 : error == 0xfe ? 0x5df :
			(error == 0x2f || error == 0x28) ? 0x5d7 : error == 0x27 ? 0x5cd : 0x5c5;
		std::string message = "\rCFFA3000: ";
		message += reinterpret_cast<const char *>(&m_flash[offset]);
		if (offset == 0x5c5)
			message += util::string_format("%02X", error);
		message += util::string_format(" (Slot %u)\r", slotno());
		std::copy(message.begin(), message.end(), &m_ram[0x800]);
		m_ram[0x800 + message.size()] = 0;
		put(0xfc9, 0xc800, 2);
		m_phase = 1;
		m_ram[0xfc4] = 0x16;
		return;
	}
	if (data == 0xa0)
	{
		finish(0);
		return;
	}
	if (data == 0xd3)
	{
		m_rwts_iob = get(0xfc9, 2);
		m_rwts_stage = 1;
		transfer(m_rwts_iob, 0xc900, 17);
		return;
	}
	if (data == 0xd4)
	{
		m_rwts_address = get(0xfcd, 2);
		m_rwts_stage = 4;
		transfer(m_rwts_address, 0xc820, 4);
		return;
	}
	if (data == 0xd5)
	{
		if (m_rwts_unpatched)
		{
			m_rwts_unpatched = false;
			std::copy_n(m_rwts_patch, 4, &m_ram[0x820]);
			transfer(0xc820, m_rwts_address, 4);
		}
		else
			finish(0);
		return;
	}
	if (data == 0xa2)
	{
		// $6972 constructs the Disk II boot GCR decode table at $0356.
		std::fill_n(&m_ram[0x800], 128, 0x77);
		for (unsigned i = 0; i < 64; i++)
			m_ram[0x800 + (cffa_gcr[i] & 0x7f)] = i;
		m_floppy_drive = 0;
		transfer(0xc800, 0x356, 128);
		return;
	}
	if (data == 0xa3)
	{
		m_floppy_stage = 1;
		transfer(0x26, 0xc800, 0x1c);
		return;
	}
	// Low-level block API, AVR $6a30..$6c5c.  This leaves the sector in
	// dual-port RAM and is used by software that executes data at $C800.
	if (m_raw)
	{
		if (!data)
		{
			std::fill_n(&m_ram[0x800], 512, 0);
			m_ram[0x800] = 1;
			finish(1);
			return;
		}
		if (data == 1)
		{
			finish(0);
			return;
		}
		if (data == 0x10 && !m_ram[0xfdf])
		{
			m_ram[0xfdf] = m_settings[12];
			finish(0);
			return;
		}
		if (data < 0x10 || data > 0x12)
		{
			finish(1);
			return;
		}
		unsigned const unit = unsigned(m_ram[0xfdf]) - 1;
		if (unit >= m_settings[12])
		{
			finish(0x11);
			return;
		}
		uint32_t const count = blocks(unit);
		if (data == 0x10)
		{
			m_ram[0xfe0] = count && disk(unit).is_readonly() ? 2 : 0;
			put(0xfe1, count, 4);
			finish(count ? 0 : 0x2f);
			return;
		}
		if (!count)
		{
			finish(0x2f);
			return;
		}
		if (m_native && m_changed[unit])
		{
			m_changed[unit] = false;
			finish(0x2e);
			return;
		}
		m_unit = unit;
		m_block = get(0xfe1, 4);
		if (m_block >= count)
		{
			finish(0x2d);
			return;
		}
		if (data == 0x11 && BIT(m_timing->read(), 2))
			for (unsigned i = 0; i < std::size(m_cache_valid); i++)
				if (m_cache_valid[i] && m_cache_unit[i] == unit && m_cache_block[i] == m_block)
				{
					std::copy_n(m_cache_data[i], 512, &m_ram[0x800]);
					finish(0);
					read_ahead(unit, m_block + 1);
					return;
				}
		bool const pending = data == 0x11 && !m_prefetch_timer->expire().is_never() && m_prefetch_unit == unit && m_prefetch_block == m_block;
		if (!pending)
			m_media_available = std::max(machine().time(), m_media_available) + media_time();
		attotime const delay = pending ? m_prefetch_timer->remaining() : m_media_available - machine().time();
		m_prefetch_timer->adjust(attotime::never);
		if (data == 0x12)
			std::fill(std::begin(m_cache_valid), std::end(m_cache_valid), false);
		schedule(data == 0x11 ? READ : WRITE, delay);
		return;
	}
	if (data != 0xa6 && data != 0xa8)
	{
		logerror("unimplemented command %02x\n", data);
		finish(1);
		return;
	}

	bool const smart = data == 0xa8;
	bool const extended = smart && BIT(m_ram[0xfda], 6);
	unsigned const cmd = smart ? m_ram[0xfda] & 0xbf : m_ram[0xfd4];
	// $6c86..6cb4 maps a different ProDOS slot number to assignments 3/4.
	unsigned const unit = smart ? unsigned(m_ram[0xfe0]) - 1
		: BIT(m_ram[0xfd5], 7) + (((m_ram[0xfd5] >> 4) & 7) == slotno() ? 0 : 2);
	uint32_t const buffer = smart ? get(0xfe1, extended ? 4 : 2) : get(0xfd6, 2);
	// The non-extended parser at $50aa..50c6 ORs byte 2 into byte 0.
	uint32_t const block = smart ? (extended ? get(0xfe5, 4) : (get(0xfe3, 2) | m_ram[0xfe5])) : get(0xfd8, 2);
	uint32_t const size = blocks(unit);

	if (smart && cmd <= 9 && m_ram[0xfdf] != m_flash[0x7fa + cmd])
	{
		finish(4);
		return;
	}

	// The dispatch order and error precedence follow $7128..7394.
	if (smart && cmd > 9)
	{
		finish(1);
		return;
	}
	if (smart && cmd == 5)
	{
		finish(m_ram[0xfe0] == 0 ? 0 : 0x11);
		return;
	}
	if (smart && (cmd == 6 || cmd == 7 || cmd == 8 || cmd == 9))
	{
		finish(cmd < 8 ? 1 : 0x27);
		return;
	}
	if (cmd == 0 && smart && m_ram[0xfe0] == 0)
	{
		if (m_ram[extended ? 0xfe5 : 0xfe3] != 0)
		{
			finish(0x21);
			return;
		}
		std::fill_n(&m_ram[0x800], 8, 0);
		m_ram[0x800] = m_settings[12];
		m_ram[0x801] = 0x40;
		m_ram[0x803] = 0xcc;
		m_ram[0x805] = 0x30;
		transfer(0xc800, buffer, 8);
		return;
	}
	if (smart && unit >= m_settings[12])
	{
		finish(0x11);
		return;
	}
	if (cmd == 3)
	{
		// Format is a no-op, including for offline/write-protected media.
		// Extended format acknowledges the changed-media latch ($72ea).
		bool const changed = smart && extended && m_changed[unit];
		if (smart && extended)
			m_changed[unit] = false;
		finish(changed ? 0x2e : 0);
		return;
	}
	if (smart && cmd == 4)
	{
		unsigned const code = m_ram[extended ? 0xfe5 : 0xfe3];
		// $734a falls through: both codes 2 and 3 return $1f.
		finish(code < 2 || code == 4 ? 0 : code < 4 ? 0x1f : 0x21);
		return;
	}
	if (cmd == 0)
	{
		if (!smart)
		{
			put(0xfc6, std::min(size, uint32_t(0xffff)), 2);
			finish(!size ? 0x2f : disk(unit).is_readonly() ? 0x2b : 0);
		}
		else
		{
			unsigned const code = m_ram[extended ? 0xfe5 : 0xfe3];
			if (code != 0 && code != 1 && code != 3)
			{
				finish(0x21);
				return;
			}
			if (code == 1)
			{
				// $70a2: two-byte device control block.
				put(0x800, 1, 2);
				transfer(0xc800, buffer, 2);
				return;
			}
			std::fill_n(&m_ram[0x800], 32, 0);
			// Preserve the V3.1.1 flag polarity at $6f60..6f9c.
			m_ram[0x800] = !size ? 0xe8 : disk(unit).is_readonly() ? 0xfc : 0xf8;
			if (extended && m_changed[unit])
				m_ram[0x800] |= 1;
			uint32_t reported = size;
			if (!extended)
			{
				reported = std::min(reported, uint32_t(0xffffff));
				if (reported && !(reported & 0xffff))
					reported--;
			}
			put(0x801, reported, extended ? 4 : 3);
			unsigned length = extended ? 5 : 4;
			if (code == 3)
			{
				m_ram[0x800 + length] = 16;
				std::copy_n("CFFA3000        ", 16, &m_ram[0x801 + length]);
				m_ram[0x811 + length] = 2;
				m_ram[0x812 + length] = m_native ? 0xc0 : 0;
				m_ram[0x814 + length] = 0x30;
				length += 21;
			}
			put(0xfc6, length, 2);
			transfer(0xc800, buffer, length);
		}
		return;
	}
	if (cmd != 1 && cmd != 2)
	{
		finish(1);
		return;
	}
	if (!size)
	{
		finish(0x2f);
		return;
	}
	if (smart && extended && m_changed[unit])
	{
		m_changed[unit] = false;
		finish(0x2e);
		return;
	}
	if (block >= size)
	{
		finish(0x2d);
		return;
	}
	m_unit = unit;
	m_block = block;
	if (cmd == 1)
	{
		m_buffer = buffer;
		if (BIT(m_timing->read(), 2))
			for (unsigned i = 0; i < std::size(m_cache_valid); i++)
				if (m_cache_valid[i] && m_cache_unit[i] == unit && m_cache_block[i] == block)
				{
					std::copy_n(m_cache_data[i], 512, &m_ram[0x800]);
					transfer(0xc800, buffer, 512);
					read_ahead(unit, block + 1);
					return;
				}
		// A read already in flight need only wait for its remaining media time.
		bool const prefetched = !m_prefetch_timer->expire().is_never() && m_prefetch_unit == unit && m_prefetch_block == block;
		if (!prefetched)
			m_media_available = std::max(machine().time(), m_media_available) + media_time();
		attotime const delay = prefetched ? m_prefetch_timer->remaining() : m_media_available - machine().time();
		m_prefetch_timer->adjust(attotime::never);
		schedule(READ, delay);
	}
	else
	{
		m_prefetch_timer->adjust(attotime::never);
		std::fill(std::begin(m_cache_valid), std::end(m_cache_valid), false);
		transfer(buffer, 0xc800, 512);
		m_phase = 2;
	}
}

// The virtual slot is another CPLD decode window on the same dual-port RAM.
device_a2bus_card_interface *a2bus_cffa3000_device::virtual_slot(unsigned slot)
{
	return slot && slot == m_floppy_slot_number ? m_virtual.target() : nullptr;
}

void a2bus_cffa3000_device::install_rom()
{
	m_ram[0xfea] = m_floppy_slot_number << 4;
	unsigned const base = m_native ? 0x204e : 0x1a4e;
	std::copy_n(&m_flash[base], 256, m_floppy_rom);
	for (unsigned i = 0xe1; i < 0xff && m_floppy_rom[i]; i++)
		m_floppy_rom[m_floppy_rom[i]] = 0xc0 + m_floppy_slot_number;
}

cffa_slot_device::cffa_slot_device(const machine_config &config, const char *tag, device_t *owner, uint32_t clock) :
	device_t(config, CFFA_SLOT, tag, owner, clock), device_a2bus_card_interface(config, *this)
{
}
uint8_t cffa_slot_device::read_c0nx(uint8_t offset) { return downcast<a2bus_cffa3000_device *>(owner())->floppy_io(offset, 0, false); }
void cffa_slot_device::write_c0nx(uint8_t offset, uint8_t data) { downcast<a2bus_cffa3000_device *>(owner())->floppy_io(offset, data, true); }
uint8_t cffa_slot_device::read_cnxx(uint8_t offset) { return downcast<a2bus_cffa3000_device *>(owner())->m_floppy_rom[offset]; }
void cffa_slot_device::write_cnxx(uint8_t offset, uint8_t data) { downcast<a2bus_cffa3000_device *>(owner())->m_floppy_rom[offset] = data; }
uint8_t cffa_slot_device::read_c800(uint16_t offset) { return downcast<a2bus_cffa3000_device *>(owner())->read_c800(offset); }
void cffa_slot_device::write_c800(uint16_t offset, uint8_t data) { downcast<a2bus_cffa3000_device *>(owner())->write_c800(offset, data); }

uint8_t a2bus_cffa3000_device::floppy_io(uint8_t offset, uint8_t data, bool writing)
{
	if (machine().side_effects_disabled())
		return 0;
	if (offset < 8)
	{
		unsigned const phase = offset >> 1;
		if (BIT(offset, 0))
		{
			int const current = m_half_track[m_floppy_drive];
			int const delta = (phase - (current & 3)) & 3;
			int const next = std::clamp(current + (delta == 1 ? 1 : delta == 3 ? -1 : 0), 0, 68);
			if ((next / 2) != (current / 2))
			{
				// One 6,656-byte track shares the media engine with block I/O.
				m_media_available = std::max(machine().time(), m_media_available) + media_time() * 13;
				m_track_ready = m_media_available;
			}
			m_half_track[m_floppy_drive] = next;
			m_floppy_phase |= 1 << phase;
		}
		else
			m_floppy_phase &= ~(1 << phase);
	}
	else if (offset == 8 || offset == 9)
	{
		m_motor = BIT(offset, 0);
		if (!m_motor)
			floppy(m_floppy_drive).flush();
	}
	else if (offset == 10 || offset == 11)
		m_floppy_drive = offset & 1;
	else if (offset == 12 || offset == 13)
		m_floppy_mode = (m_floppy_mode & 2) | (offset & 1);
	else
		m_floppy_mode = (m_floppy_mode & 1) | ((offset & 1) << 1);

	auto &disk = floppy(m_floppy_drive);
	if (!m_motor || !floppy_present(m_floppy_drive))
		return 0;
	if (machine().time() < m_track_ready)
		return 0;
	disk.seek(m_half_track[m_floppy_drive] / 2);
	if (writing && m_floppy_mode == 3)
		disk.write(data);
	if (!writing && !(offset & 1))
	{
		if (m_floppy_mode == 0)
			return disk.read();
		if (m_floppy_mode == 1)
			return disk.readonly() ? 0x80 : 0;
	}
	return 0;
}

void a2bus_cffa3000_device::floppy_next()
{
	if (m_floppy_stage == 1)
	{
		unsigned const track = m_ram[0x81b];
		unsigned const sector = m_ram[0x817];
		uint16_t const destination = get(0x800, 2);
		m_half_track[m_floppy_drive] = std::min(track * 2, 68U);
		if (!floppy_present(m_floppy_drive) || !floppy(m_floppy_drive).sector(track, sector, &m_ram[0x800]))
			std::fill_n(&m_ram[0x800], 256, 0);
		// $68a2..$68f4 patches DOS logical T0S7 after signature validation.
		if (m_settings[10] && !track && sector == 1 && get(0x800, 4) == 0x49854884)
		{
			m_ram[0x800] = 0x20;
			m_ram[0x801] = 0x80;
			m_ram[0x802] = 0xc0 + m_floppy_slot_number;
			m_ram[0x803] = 0xea;
		}
		m_floppy_stage = 2;
		transfer(0xc800, destination, 256);
	}
	else
	{
		m_floppy_stage = 0;
		m_phase = 0;
		finish(0);
	}
}


cffa_floppy_image_device::cffa_floppy_image_device(const machine_config &config, const char *tag, device_t *owner, uint32_t clock) :
	device_t(config, CFFA_FLOPPY, tag, owner, clock), device_image_interface(config, *this)
{
}

void cffa_floppy_image_device::device_start()
{
	save_item(NAME(m_data));
	save_item(NAME(m_track));
	save_item(NAME(m_position));
	save_item(NAME(m_offset));
	save_item(NAME(m_format));
	save_item(NAME(m_volume));
	save_item(NAME(m_dirty));
	save_item(NAME(m_ready));
	save_item(NAME(m_protected));
}

std::pair<std::error_condition, std::string> cffa_floppy_image_device::call_load()
{
	m_offset = 0;
	m_format = is_filetype("nib") ? 2 : is_filetype("po") ? 1 : 0;
	m_volume = 254;
	m_protected = false;
	if (is_filetype("2mg"))
	{
		uint8_t header[64];
		if (fread(header, 64) != 64 || memcmp(header, "2IMG", 4))
			return { image_error::INVALIDIMAGE, "Invalid 2IMG header" };
		m_format = header[12];
		m_protected = BIT(header[19], 7);
		m_offset = uint32_t(header[24]) | (uint32_t(header[25]) << 8) | (uint32_t(header[26]) << 16) | (uint32_t(header[27]) << 24);
		if (BIT(header[17], 0))
			m_volume = header[16];
	}
	if (m_format > 2 || length() < m_offset || length() - m_offset != 35U * (m_format == 2 ? 6656U : 4096U))
		return { image_error::INVALIDIMAGE, "Expected a 35-track CFFA3000 disk image" };
	m_track = -1;
	m_dirty = false;
	m_ready = false;
	return { std::error_condition(), std::string() };
}

unsigned cffa_floppy_image_device::sector_index(unsigned physical) const
{
	static constexpr uint8_t dos[] = { 0,7,14,6,13,5,12,4,11,3,10,2,9,1,8,15 };
	static constexpr uint8_t prodos[] = { 0,8,1,9,2,10,3,11,4,12,5,13,6,14,7,15 };
	return m_format == 1 ? prodos[physical] : dos[physical];
}

void cffa_floppy_image_device::seek(unsigned track)
{
	if (int(track) == m_track || track >= 35 || !exists())
		return;
	flush();
	m_track = track;
	m_position = 0;
	m_ready = false;
	std::fill(std::begin(m_data), std::end(m_data), 0xff);
	fseek(m_offset + track * (m_format == 2 ? 6656 : 4096), SEEK_SET);
	if (m_format == 2)
	{
		fread(m_data, 6656);
		return;
	}
	uint8_t sectors[4096]{};
	fread(sectors, sizeof(sectors));
	unsigned pos = 48;
	auto byte = [this, &pos](uint8_t value) { m_data[pos++] = value; };
	auto odd_even = [&byte](uint8_t value) { byte((value >> 1) | 0xaa); byte(value | 0xaa); };
	for (unsigned sector = 0; sector < 16; sector++)
	{
		pos += 20;
		byte(0xd5); byte(0xaa); byte(0x96);
		odd_even(m_volume); odd_even(track); odd_even(sector); odd_even(m_volume ^ track ^ sector);
		byte(0xde); byte(0xaa); byte(0xeb);
		pos += 6;
		byte(0xd5); byte(0xaa); byte(0xad);
		uint8_t const *data = &sectors[256 * sector_index(sector)];
		uint8_t previous = 0;
		for (unsigned i = 0; i < 342; i++)
		{
			uint8_t value;
			if (i >= 86)
				value = data[i - 86] >> 2;
			else
			{
				value = ((data[i] & 1) << 1) | ((data[i] & 2) >> 1) | ((data[i + 86] & 1) << 3) | ((data[i + 86] & 2) << 1);
				if (i < 84)
					value |= ((data[i + 172] & 1) << 5) | ((data[i + 172] & 2) << 3);
			}
			byte(cffa_gcr[value ^ previous]);
			previous = value;
		}
		byte(cffa_gcr[previous]);
		byte(0xde); byte(0xaa); byte(0xeb);
		pos += 16;
	}
}

bool cffa_floppy_image_device::decode(unsigned sector, uint8_t *data) const
{
	auto at = [this](unsigned offset) { return m_data[offset % 6656]; };
	for (unsigned start = 0; start < 6656; start++)
	{
		if (at(start) != 0xd5 || at(start + 1) != 0xaa || at(start + 2) != 0x96)
			continue;
		auto odd_even = [&at](unsigned p) { return ((at(p) << 1) | 1) & at(p + 1); };
		if (odd_even(start + 7) != sector || odd_even(start + 5) != m_track ||
			(odd_even(start + 3) ^ odd_even(start + 5) ^ sector) != odd_even(start + 9))
			continue;
		unsigned pos = start + 14;
		for (; pos < start + 100; pos++)
			if (at(pos) == 0xd5 && at(pos + 1) == 0xaa && at(pos + 2) == 0xad)
				break;
		if (pos == start + 100)
			continue;
		pos += 3;
		uint8_t decoded[343];
		uint8_t value = 0;
		bool valid = true;
		for (unsigned i = 0; i < 343; i++)
		{
			auto found = std::find(std::begin(cffa_gcr), std::end(cffa_gcr), at(pos++));
			if (found == std::end(cffa_gcr))
			{
				valid = false;
				break;
			}
			value ^= found - std::begin(cffa_gcr);
			decoded[i] = value;
		}
		if (!valid || value || at(pos) != 0xde || at(pos + 1) != 0xaa)
			continue;
		for (unsigned i = 0; i < 256; i++)
		{
			unsigned const shift = (i / 86) * 2;
			uint8_t const low = (decoded[i % 86] >> shift) & 3;
			data[i] = (decoded[i + 86] << 2) | ((low & 1) << 1) | (low >> 1);
		}
		return true;
	}
	return false;
}

bool cffa_floppy_image_device::sector(unsigned track, unsigned sector, uint8_t *data)
{
	if (!exists() || track >= 35 || sector >= 16)
		return false;
	seek(track);
	return decode(sector, data);
}

void cffa_floppy_image_device::flush()
{
	if (!m_dirty || !exists() || readonly() || m_track < 0)
		return;
	if (m_format == 2)
	{
		fseek(m_offset + m_track * 6656, SEEK_SET);
		fwrite(m_data, 6656);
	}
	else
	{
		uint8_t sector[256];
		for (unsigned i = 0; i < 16; i++)
			if (decode(i, sector))
			{
				fseek(m_offset + m_track * 4096 + sector_index(i) * 256, SEEK_SET);
				fwrite(sector, 256);
			}
	}
	m_dirty = false;
}

uint8_t cffa_floppy_image_device::read()
{
	// Reference Manual v1.3 p.15: access-driven, alternating invalid/valid.
	m_ready = !m_ready;
	if (m_ready)
		return 0;
	uint8_t const result = m_data[m_position];
	m_position = (m_position + 1) % 6656;
	return result;
}

void cffa_floppy_image_device::write(uint8_t data)
{
	if (!readonly())
	{
		m_data[m_position] = data;
		m_dirty = true;
	}
	m_position = (m_position + 1) % 6656;
}


// DOS RWTS acceleration and fallback, AVR $5d0e..$6262.
void a2bus_cffa3000_device::rwts_next()
{
	static constexpr uint8_t physical[] = { 0,13,11,9,7,5,3,1,14,12,10,8,6,4,2,15 };
	if (m_rwts_stage == 4)
	{
		m_rwts_stage = 0;
		if (m_ram[0x820] == 0x20 && m_ram[0x821] == 0x80 && (m_ram[0x822] & 0xf0) == 0xc0 && m_ram[0x823] == 0xea)
		{
			std::copy_n(&m_ram[0x820], 4, m_rwts_patch);
			m_rwts_unpatched = true;
			put(0x820, 0x49854884, 4);
			transfer(0xc820, m_rwts_address, 4);
		}
		else
		{
			m_phase = 0;
			finish(0);
		}
		return;
	}
	if (m_rwts_stage == 3)
	{
		m_rwts_stage = 0;
		m_phase = 0;
		finish(0);
		return;
	}
	unsigned const drive = unsigned(m_ram[0x902]) - 1;
	unsigned const track = m_ram[0x904];
	unsigned const sector = m_ram[0x905];
	unsigned const operation = m_ram[0x90c];
	unsigned const buffer = get(0x908, 2);
	if (drive >= 2 || operation == 3 || operation > 4 || track >= 35 ||
		((operation == 1 || operation == 2) && (sector >= 16 || (buffer > 0x3fff && buffer < 0x5000))) ||
		!floppy_present(drive) || !floppy(drive).sector_image())
	{
		m_rwts_stage = 0;
		m_phase = 0;
		finish(1); // Let the original RWTS handle unsupported requests.
		return;
	}
	auto &disk = floppy(drive);
	if (m_rwts_stage == 1)
	{
		m_ram[0x90d] = 0;
		if (m_ram[0x903] && m_ram[0x903] != disk.volume())
			m_ram[0x90d] = 0x20;
		else if (operation == 4)
			m_ram[0x90d] = disk.format() ? 0 : 0x40;
		else if (operation == 1)
		{
			if (disk.sector(track, physical[sector], &m_ram[0x800]))
			{
				m_rwts_stage = 2;
				transfer(0xc800, buffer, 256);
				return;
			}
			m_ram[0x90d] = 0x40;
		}
		else if (operation == 2)
		{
			if (disk.readonly())
				m_ram[0x90d] = 0x10;
			else
			{
				m_rwts_stage = 2;
				transfer(buffer, 0xc800, 256);
				return;
			}
		}
	}
	else if (operation == 2)
	{
		// $6098 restores the original RWTS header before writing T0S7.
		if (!track && sector == 7 && m_ram[0x800] == 0x20 && m_ram[0x801] == 0x80 &&
			(m_ram[0x802] & 0xf8) == 0xc0 && m_ram[0x803] == 0xea)
			put(0x800, 0x49854884, 4);
		if (!disk.write_sector(track, physical[sector], &m_ram[0x800]))
			m_ram[0x90d] = 0x40;
	}
	m_half_track[drive] = track * 2;
	m_floppy_drive = drive;
	m_ram[0x90e] = disk.volume();
	m_ram[0x90f] = m_ram[0x901];
	m_ram[0x910] = m_ram[0x902];
	m_rwts_stage = 3;
	transfer(0xc90d, m_rwts_iob + 13, 4);
}

bool cffa_floppy_image_device::write_sector(unsigned track, unsigned sector, const uint8_t *data)
{
	if (!exists() || readonly() || m_format == 2 || track >= 35 || sector >= 16)
		return false;
	flush();
	fseek(m_offset + track * 4096 + sector_index(sector) * 256, SEEK_SET);
	bool const written = fwrite(data, 256) == 256;
	m_track = -1;
	return written;
}

bool cffa_floppy_image_device::format()
{
	if (!exists() || readonly() || m_format == 2)
		return false;
	uint8_t zeros[512]{};
	fseek(m_offset, SEEK_SET);
	for (unsigned block = 0; block < 280; block++)
		if (fwrite(zeros, 512) != 512)
			return false;
	m_dirty = false;
	m_track = -1;
	return true;
}

DEFINE_DEVICE_TYPE_PRIVATE(A2BUS_CFFA3000, device_a2bus_card_interface, a2bus_cffa3000_device, "cffa3000", "CFFA3000 CompactFlash/USB interface (partial)")
