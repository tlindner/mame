// license:BSD-3-Clause
// copyright-holders:Nathan Woods
/*********************************************************************

    gime.h

    Implementation of CoCo GIME (Graphics Interrupt Memory Enhancement)
    video chip.

***************************************************************************/

#ifndef MAME_TRS_GIME_H
#define MAME_TRS_GIME_H

#pragma once

#include "machine/6883sam.h"
#include "machine/ram.h"
#include "video/mc6847.h"


//**************************************************************************
//  GIME CORE
//**************************************************************************

class cococart_slot_device;

class gime_device : public mc6847_friend_device, public sam6883_friend_device_interface
{
public:
	virtual std::vector<std::string> searchpath() const override;

	static constexpr int SCREEN_WIDTH = 720;
	static constexpr int NARROW_BORDER = (SCREEN_WIDTH - 512) / 2;
	static constexpr int WIDE_BORDER = (SCREEN_WIDTH - 640) / 2;

	auto irq_wr_callback() { return m_write_irq.bind(); }
	auto firq_wr_callback() { return m_write_firq.bind(); }
	auto floating_bus_rd_callback() { return m_read_floating_bus.bind(); }

	// offset is the CPU page (0-8); data is 1 when reads from it must go to
	// cart_r for a dynamic cartridge, 0 when the page's banks serve them
	auto cart_page_wr_callback() { return m_write_cart_page.bind(); }

	// read/write
	uint8_t read(offs_t offset);
	void write(offs_t offset, uint8_t data);

	// used to turn on/off reading/writing to $FF40-$FF5F
	bool spare_chip_select_enabled() { return m_gime_registers[0] & 0x04 ? true : false; }

	// the GIME seems to intercept writes to $FF22 (not precisely sure how)
	void pia_write(offs_t offset, uint8_t data);

	// updates the cart ROM
	void update_cart_rom();

	// cartridge ROM reads for a page mapped to a dynamic cartridge
	template <int Page> u8 cart_r(offs_t offset) { return cart_page_r(Page, offset); }

	/* updates the screen -- this will call begin_update(),
	   followed by update_row() repeatedly and after all row
	   updating is complete, end_update() */
	bool update_composite(bitmap_rgb32 &bitmap, const rectangle &cliprect);
	bool update_rgb(bitmap_rgb32 &bitmap, const rectangle &cliprect);

	// ROM decoder
	static void decode_gime_font_rom(const uint8_t *raw_rom, uint8_t dest[][12], int char_count, int row_offset, const int *source_order = nullptr);

	// interrupt outputs
	bool firq_r() const { return m_firq != 0x00; }
	bool irq_r() const { return m_irq != 0x00; }

	// interrupt inputs
	void set_il0(bool value) { set_interrupt_value(INTERRUPT_EI0, value); }
	void set_il1(bool value) { set_interrupt_value(INTERRUPT_EI1, value); }
	void set_il2(bool value) { set_interrupt_value(INTERRUPT_EI2, value); }

protected:
	gime_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock, bool pal);

	// device-level overrides
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_post_load() override;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

	// other overrides
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	virtual void new_frame() override;
	virtual TIMER_CALLBACK_MEMBER(horizontal_sync_changed) override;
	virtual void enter_body() override;
	virtual void enter_bottom_border() override;
	virtual int end_scanline() override;
	virtual void field_sync_changed(bool line) override;
	virtual attotime field_sync_delay() override;
	virtual attotime horizontal_sync_off_time() override;
	virtual void record_border_scanline(uint16_t physical_scanline) override;
	virtual void record_partial_border_scanline(uint16_t physical_scanline, int32_t start_clock, int32_t end_clock) override;
	virtual void record_full_body_scanline(uint16_t physical_scanline, uint16_t logical_scanline) override;
	virtual void record_partial_body_scanline(uint16_t physical_scanline, uint16_t logical_scanline, int32_t start_clock, int32_t end_clock) override;

protected:
	typedef mc6847_friend_device super;

	// a CPU access to a palette register, in screen pixels
	struct palette_access
	{
		int16_t m_start;        // the register shows instead of the picture from here
		int16_t m_change;       // a write takes effect here
		int16_t m_end;          // the picture shows again from here
		uint8_t m_index;
		uint8_t m_previous;
		uint8_t m_color;
	};

	// there can be one for each fast CPU cycle in a scanline
	static constexpr int MAX_PALETTE_ACCESSES = 114;

	// a write to the video mode or resolution registers
	struct resolution_change
	{
		int16_t m_position;     // in the GIME's count of the scanline, see picture_tracker
		uint8_t m_ff98_value;
		uint8_t m_ff99_value;
		uint32_t m_video_position;
	};

	// there can be one for each fast CPU cycle in a scanline
	static constexpr int MAX_RESOLUTION_CHANGES = 114;

	// follows where the picture starts and ends in a scanline
	struct picture_tracker
	{
		picture_tracker(bool open = false) : m_open(open) { }
		bool step(int position, bool wide);

		bool m_open;                // showing the picture, not the side borders
		bool m_starting = false;
		uint8_t m_delay = 0;
		int m_starts = 0;
	};

	struct scanline_record
	{
		uint8_t m_border[SCREEN_WIDTH];
		uint8_t m_css[512];
		uint8_t m_line_in_row;
		uint8_t m_ff22_value;
		uint8_t m_ff98_value;
		uint8_t m_ff99_value;
		uint8_t m_mode[160];
		uint8_t m_data[160];
		uint8_t m_palette[16];
		uint8_t m_palette_access_count;
		palette_access m_palette_accesses[MAX_PALETTE_ACCESSES];
		uint8_t m_resolution_changed;
		int16_t m_picture_start;    // these are only used when the above is set
		int16_t m_picture_end;
		uint8_t m_pixels[SCREEN_WIDTH];
	};

	typedef uint32_t (gime_device::*get_data_func)(uint32_t, uint8_t *, uint8_t *);

	class palette_resolver
	{
	public:
		palette_resolver(const pixel_t *palette);
		const pixel_t *get_palette(const uint8_t *colors);
		pixel_t lookup(uint8_t color);

	private:
		const pixel_t *m_palette;
		pixel_t m_resolved_palette[16];
		uint8_t m_resolved_colors[16];
		bool m_resolved;
	};

	enum
	{
		INTERRUPT_TMR       = 0x20,
		INTERRUPT_HBORD     = 0x10,
		INTERRUPT_VBORD     = 0x08,
		INTERRUPT_EI2       = 0x04,
		INTERRUPT_EI1       = 0x02,
		INTERRUPT_EI0       = 0x01
	};

	enum timer_type_t
	{
		GIME_TIMER_63USEC,
		GIME_TIMER_279NSEC
	};

	// font
	uint8_t hires_font[128][12]{};

	// callbacks
	devcb_write_line   m_write_irq;
	devcb_write_line   m_write_firq;
	devcb_read8        m_read_floating_bus;
	devcb_write8       m_write_cart_page;

	// device state
	uint8_t                     m_gime_registers[16];
	uint8_t                     m_mmu[16];
	uint8_t                     m_ff22_value;
	uint8_t                     m_ff23_value;
	uint8_t                     m_interrupt_value;
	uint8_t                     m_irq;
	uint8_t                     m_firq;
	bool                        m_timer_stopped;    // stopped at zero, output held active
	bool                        m_timer_pending;    // next tick loads the counter
	bool                        m_is_blinking;
	bool                        m_blink_divider;
	bool                        m_composite_phase_invert;

	// video state
	bool                        m_legacy_video;
	uint32_t                    m_video_position;
	uint32_t                    m_scanline_pitch = 0;
	uint16_t                    m_scanline_lines_per_row = 1;
	bool                        m_row_advance_pending = false;
	uint8_t                     m_horizontal_offset = 0;
	bool                        m_horizontal_offset_latched = false;
	bool                        m_horizontal_offset_taken = false;
	uint8_t                     m_line_in_row;
	bool                        m_row_step = false;         // 1986 GIME only
	uint32_t                    m_row_requests = 0;
	scanline_record             m_scanlines[25+25+192+26+25+1]; // the last is for lines too low to show
	uint16_t                    m_scanlines_recorded = 0;
	attotime                    m_interrupt_time;           // of the last interrupts
	uint8_t                     m_late_irq = 0;             // those that set a flag
	uint8_t                     m_late_firq = 0;
	uint16_t                    m_previous_scanlines_recorded = 0;
	bool                        m_displayed_rgb;

	// palette state
	uint8_t                     m_palette[16];
	palette_access              m_palette_accesses[MAX_PALETTE_ACCESSES];
	uint8_t                     m_palette_access_count = 0;

	// the picture across the side borders
	bool                        m_picture_open = false;     // at the start of this scanline
	bool                        m_recorded_from_start = false;
	picture_tracker             m_picture_tracker;
	int16_t                     m_position = 0;             // how far into this scanline it is
	int16_t                     m_picture_start = 0;        // in screen pixels, for this scanline
	int16_t                     m_picture_end = 0;
	uint8_t                     m_fetch_word = 0;
	uint32_t                    m_scanline_position = 0;
	uint32_t                    m_previous_scanline_position = 0;
	uint8_t                     m_scanline_ff98 = 0;        // settings at the start of this scanline
	uint8_t                     m_scanline_ff99 = 0;

	// resolution changes within the current scanline
	resolution_change           m_resolution_changes[MAX_RESOLUTION_CHANGES];
	uint8_t                     m_resolution_change_count = 0;

	// incidentals
	required_device<cpu_device> m_maincpu;
	required_device<ram_device> m_ram;
	emu_timer *                 m_gime_clock_timer;
	emu_timer *                 m_vertical_border_timer;
	emu_timer *                 m_start_address_timer;
	emu_timer *                 m_horizontal_border_timer;
	emu_timer *                 m_cpu_clock_timer;
	required_device<cococart_slot_device> m_cart_device;
	memory_bank *               m_read_banks[9];
	memory_bank *               m_write_banks[9];
	offs_t                      m_cart_read_offsets[9];
	uint8_t *                   m_rom;
	required_memory_region      m_rom_region;
	uint8_t *                   m_cart_rom;
	uint32_t                    m_cart_size;
	pixel_t                     m_composite_palette[64];
	pixel_t                     m_composite_bw_palette[64];
	pixel_t                     m_rgb_palette[64];
	uint8_t                     m_dummy_bank[0x2000];

	// read/write
	u8 cart_page_r(int page, offs_t offset);
	uint8_t read_gime_register(offs_t offset);
	uint8_t read_mmu_register(offs_t offset);
	uint8_t read_palette_register(offs_t offset);
	uint8_t read_floating_bus();
	void write_gime_register(offs_t offset, uint8_t data);
	void write_mmu_register(offs_t offset, uint8_t data);
	void write_palette_register(offs_t offset, uint8_t data);
	void add_palette_access(uint8_t index, uint8_t previous, uint8_t color);
	void record_palette(uint16_t physical_scanline);
	void write_sam_register(offs_t offset);

	// memory
	void update_memory();
	void update_memory(int bank);
	uint8_t *memory_pointer(uint32_t address);

	// interrupts
	void interrupt_rising_edge(uint8_t interrupt);
	void change_gime_irq(uint8_t data);
	void change_gime_firq(uint8_t data);
	uint8_t active_interrupt_sources() const;
	uint8_t late_interrupts() const;

	ATTR_FORCE_INLINE void set_interrupt_value(uint8_t interrupt, bool value)
	{
		/* save the old interrupt value */
		uint8_t old_interrupt_value = m_interrupt_value;

		/* update the interrupt value */
		if (value)
			m_interrupt_value |= interrupt;
		else
			m_interrupt_value &= ~interrupt;

		/* was this a rising edge? */
		if (value && ((old_interrupt_value & interrupt) == 0))
		{
			interrupt_rising_edge(interrupt);
		}
	}

	// timer
	timer_type_t timer_type();
	const char *timer_type_string();
	uint16_t timer_value() const { return ((m_gime_registers[0x04] & 0x0f) << 8) | m_gime_registers[0x05]; }
	void reset_timer();
	void change_timer_clock();
	void expire_timer(bool stop);
	void schedule_timer(int ticks, bool count_now = false);
	TIMER_CALLBACK_MEMBER(timer_elapsed);
	TIMER_CALLBACK_MEMBER(horizontal_border_interrupt);
	TIMER_CALLBACK_MEMBER(vertical_border_interrupt);
	TIMER_CALLBACK_MEMBER(take_start_address);
	TIMER_CALLBACK_MEMBER(cpu_clock_changed);

	// video
	bool update_screen(bitmap_rgb32 &bitmap, const rectangle &cliprect, const pixel_t *palette);
	void update_field_length();
	void update_geometry();
	std::pair<int, int> horizontal_active_area() const;
	int clocks_since_scanline_start() const;
	bool slow_cycle_can_start() const;
	void update_rgb_palette();
	void update_composite_palette();
	void update_border(uint16_t physical_scanline, int32_t start_clock, int32_t end_clock);
	pixel_t get_composite_color(int color);
	pixel_t get_rgb_color(int color);
	offs_t get_video_base();
	uint16_t get_lines_per_row();
	uint32_t native_row_pitch(uint8_t ff99) const;
	static int dot_delay(uint8_t ff98, uint8_t ff99);
	int edge_delay(uint8_t ff98, uint8_t ff99) const;
	uint32_t row_requests(uint8_t ff99) const;
	uint32_t legacy_row_scale() const;
	void toggle_row_address(uint32_t bits);
	void settle_row_address(uint32_t requests);
	void change_row_requests(uint8_t old_ff99);
	void start_row();
	bool at_end_of_row();
	int scanline_position(int delay) const;
	void advance_picture(int position);
	uint32_t get_data_mc6847(uint32_t video_position, uint8_t *data, uint8_t *mode);
	uint32_t get_data_without_attributes(uint32_t video_position, uint8_t *data, uint8_t *mode);
	uint32_t get_data_with_attributes(uint32_t video_position, uint8_t *data, uint8_t *mode);

	// template function for doing video update collection
	template<uint8_t xres, get_data_func get_data, bool record_mode>
	uint32_t record_scanline_res(int scanline, int32_t start_clock, int32_t end_clock);
	void record_body_scanline(uint16_t physical_scanline, uint16_t logical_scanline, int32_t start_clock, int32_t end_clock);
	void add_resolution_change(int delay);
	void change_horizontal_edges(uint8_t old_ff98, uint8_t old_ff99);
	bool picture_changed(uint16_t physical_scanline) const;
	void record_changed_picture(uint16_t physical_scanline);

	// rendering sampled graphics
	typedef uint32_t (gime_device::*emit_samples_proc)(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start);
	uint32_t emit_dummy_samples(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start);
	uint32_t emit_narrow_mc6847_samples(const scanline_record *scanline, int sample_start, int sample_count, bool long_row, uint8_t mode, pixel_t *pixels, const pixel_t *palette);
	template<int xscale, bool overlapping_colors = false, bool narrow = false>
	uint32_t emit_mc6847_samples(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start);
	static int underline_line(uint8_t ff98);
	template<int xscale>
	uint32_t emit_gime_text_samples(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start);
	template<int xscale, int bits_per_pixel>
	uint32_t emit_gime_graphics_samples(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start);
	uint32_t emit_recorded_pixels(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start);
	template<int sample_count, emit_samples_proc emit_samples>
	void render_scanline(const scanline_record *scanline, pixel_t *pixels, int min_x, int max_x, palette_resolver *resolver);
};


//**************************************************************************
//  VARIATIONS
//**************************************************************************

class gime_ntsc_device : public gime_device
{
public:
	template <typename T, typename U, typename V, typename W>
	gime_ntsc_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock, T &&cpu_tag, U &&ram_tag, V &&ext_tag, W &&region_tag)
		: gime_ntsc_device(mconfig, tag, owner, clock)
	{
		m_maincpu.set_tag(std::forward<T>(cpu_tag));
		m_cpu.set_tag(std::forward<T>(cpu_tag));
		m_ram.set_tag(std::forward<U>(ram_tag));
		m_cart_device.set_tag(std::forward<V>(ext_tag));
		m_rom_region.set_tag(std::forward<W>(region_tag));
	}

	gime_ntsc_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);
};

class gime_pal_device : public gime_device
{
public:
	template <typename T, typename U, typename V, typename W>
	gime_pal_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock, T &&cpu_tag, U &&ram_tag, V &&ext_tag, W &&region_tag)
		: gime_pal_device(mconfig, tag, owner, clock)
	{
		m_maincpu.set_tag(std::forward<T>(cpu_tag));
		m_cpu.set_tag(std::forward<T>(cpu_tag));
		m_ram.set_tag(std::forward<U>(ram_tag));
		m_cart_device.set_tag(std::forward<V>(ext_tag));
		m_rom_region.set_tag(std::forward<W>(region_tag));
	}

	gime_pal_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);
};

DECLARE_DEVICE_TYPE(GIME_NTSC, gime_ntsc_device)
DECLARE_DEVICE_TYPE(GIME_PAL, gime_pal_device)

#endif //MAME_TRS_GIME_H
