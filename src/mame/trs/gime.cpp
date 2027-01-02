// license:BSD-3-Clause
// copyright-holders:Nathan Woods
// thanks-to:Sean Riddle, Luc Dion, Stephen Dennis
/*********************************************************************

    gime.cpp

    Implementation of CoCo GIME (Graphics Interrupt Memory Enhancement)
    video chip.

    Mid frame raster effects (source John Kowalski)

    Here are the things that get changed mid-frame:
    - Palette registers ($FFB0-$FFBF)
    - Horizontal resolution (switches between 256 and 320 pixels, $FF99)
    - Horizontal scroll position (bits 0-6 $FF9F)
    - Horizontal virtual screen (bit 7 $FF9F)
    - Pixel height (bits 0-2 $FF98)
    - Border color ($FF9A)

    On the positive side, you don't have to worry about registers
    $FF9D/$FF9E being changed mid-frame.  Even if they are changed
    mid-frame, they have no effect on the displayed image.  The video
    address only gets latched at the top of the frame.


    TIMING

    We divide a single frame into five regions

    Region              Scanlines (on 192)  Field Sync (before right border)
    ------              ------------------  --------------------------------
    Top Border          25                  1
    Body                192                 1
    Bottom Border       27                  1
    Vertical Retrace    6                   0
    Vertical Blanking   13                  1

    The NTSC GIME has 263 scanlines per field, one more than the MC6847.
    The extra line precedes field sync, preserving the distance from field
    sync to the next active area.  Both spacings matter for raster effects.

    Horizontal sync appears to be low only during retrace/blanking but
    field sync switches as soon as the last body pixel is displayed

    Note that the GIME trailing edges field sync after the bottom
    border; this is different than the MC6847

**********************************************************************

    SOFTWARE FOR TIMING TESTING

    Various CoCo 3 programs can "stress test" timing in various ways

    COLOR3: This program was in Rainbow January 1987.  It will synchronize
    with field sync by polling bit 7 of $FF03 (PIA0) (specifically, it polls
    until the rising edge of writes to PIA0 CB1).  This causes the loop to
    be broken out at the top of vblank.  COLOR3 also synchronizes on
    horizontal sync through PIA0; it counts 70 hsyncs to get to a point 32
    scanlines into the body.

    DEMO: This SockMaster demo has a main loop that adjusts GIME registers
    and shuffles some graphics bytes.  From a timing perspective, the
    critical piece is a SYNC with PIA field sync (specifically, it SYNCs
    with the trailing edge of writes to PIA0 CB1).  DEMO does not attempt
    to synchronize on horizontal sync; it relies on CPU timing.

    MOON: SockMaster demo.  Uses GIME interrupts; FIRQ gets fast interrupts
    and IRQ gets slow interrupts.  Since it does not use the PIA field
    sync, it can be used to demonstrate how the GIME's slow interrupt
    is distinct.

    BOINK: SockMaster demo.  Like DEMO, it SYNCs on the trailing edge
    of PIA field sync.  Also uses non standard $FF99 LPF mode.  If
    BOINK "wobbles vertically", it suggests that the main loop is not
    executing within a single field sync.  BOINK also makes extensive
    use of $FF9F scrolling with bit 7 cleared.

    CRYSTAL CITY: Jeremy Spiller game.  The intro uses an attribute-less
    GIME text mode

    ARKANOID: Abuses TIMER = 0 for ball ricochet sounds

    POP*STAR PILOT: Timer is synchronized with scanlines.

    Cloud Kingdoms: 512K bank switch on scanline.

    kbchk: Keyboard interrupt test.
           https://github.com/callsop/coco-test

    GIMESCAN, GIMETORT, GIMETST1: Luc Dion's tests of GIME timing, interrupts
    and changes made within a scanline.

    GIMEBRD, GIMERIB, GIMEOVR: Luc Dion's tests of pictures in the side
    borders.  GIMEOVR also measures how they change the 1986 GIME's frame.

    OVERSCAN: Shows a picture across both side borders on a 1987 GIME.

**********************************************************************

    CREDITS

    Much of the timing here comes from Luc Dion's work on real 1986 and 1987
    GIMEs:

    https://github.com/Frozenbeefpie/gime-measurements
        Measurements of both chips (CC BY 4.0).  Used for the interrupt,
        border and field sync timing, the timer, when the video start address
        is taken, the text blink rate, the 199 line mode, 20 byte rows, color
        depth 3, the marks left by palette accesses, bit 4 of $FF99 in the
        legacy modes, and pictures in the side borders.  Daniel Spears measured
        the length of the palette marks on the 1987 GIME.

    https://github.com/Frozenbeefpie/gime-twins
        GIME Twins, a model of both chips (MIT License).  Used for the row
        address of both GIMEs and row counter of the 1986 GIME, for the fetch
        and shift timing behind mode changes within a scanline, for where the
        picture starts and ends, and for how the width of the dots delays HS
        and HBORD.

    GIME Twins credits its equations read from the dies of both chips to
    Stephen Dennis's gime-die project (MIT License), which also confirmed the
    text blink rate on the 1986 GIME:

    https://github.com/brazilofmux/gime-die

**********************************************************************/


#include "emu.h"
#include "gime.h"

#include "bus/coco/cococart.h"
#include "machine/ram.h"



//**************************************************************************
//  CONSTANTS
//**************************************************************************

#define USE_HORIZONTAL_CLIP     false
#define GIME_TYPE_1987          0
#define NO_ATTRIBUTE            0x80

// Active-video offset from HS rise, in VDG clocks.  In native video it matches
// real 1986 and 1987 GIMEs' captures of Luc Dion's GIMETST1, whose title screen
// changes the palette six times a line.  In legacy video it matches a real CoCo
// 3's capture of Dragon Fire's mid-line CSS changes at the castle window edges.
static constexpr int GIME_ACTIVE_VIDEO_CLOCK = 42;

// HBORD is timed as if active video was this many VDG clocks after HS rise
static constexpr int GIME_HBORD_ACTIVE_VIDEO_CLOCK = 40;

// master clocks in a CPU cycle at the fast rate
static constexpr int GIME_FAST_CYCLE_CLOCKS = 16;

// Time to give the CPU to run for one fast cycle.  It only runs the cycles that
// fit before a timer expires, so allow a little more in case of rounding.
static constexpr int GIME_ONE_FAST_CYCLE_CLOCKS = GIME_FAST_CYCLE_CLOCKS + 4;

// The GIME takes the horizontal offset register this many VDG clocks (three
// fast CPU cycles) before active video.  This matches real 1986 and 1987
// GIMEs' captures of Luc Dion's GIMETORT.
static constexpr int GIME_HORIZONTAL_OFFSET_LEAD_CLOCKS = 6;

// Palette and border color changes show this many pixels (at 640 across) later
// than the above, from real captures of Luc Dion's GIMETORT.
static constexpr int GIME_COLOR_CHANGE_DELAY = 2;

// $FF98 and $FF99 writes within active video change the mode and resolution this
// many pixels (at 640 across) later than the above, from real captures of ROWTEST
// and GIMETORT.
static constexpr int GIME_MODE_CHANGE_DELAY = 3;
static constexpr int GIME_RESOLUTION_CHANGE_DELAY = GIME_TYPE_1987 ? 3 : 2;

// HS is low for 88 pixel clocks (80 on the 1987 GIME), ending at our
// scanline boundary.  Craig Allsop's GIME video and sync tests time PIA HS
// edges, field sync, VBORD and the line-rate timer against this falling edge.
static constexpr int GIME_HSYNC_LOW_PIXEL_CLOCKS = GIME_TYPE_1987 ? 80 : 88;

// The GIME counts HS falling right on a CPU cycle boundary, but the PIA sees it a
// pixel clock later, in the next cycle.  Craig Allsop's tests need the timer to
// count HS a cycle before the PIA sees it, and real 1986 and 1987 GIMEs' captures
// of ROWTEST, which waits for HS, need the delay on both chips.  HBORD is also
// just after the boundary.  Luc Dion's GIMESCAN and driedamble's EDGES need that.
static constexpr int GIME_HSYNC_DELAY_PIXEL_CLOCKS = 1;
static constexpr int GIME_HBORD_DELAY_CLOCKS = 1;

// A read of $FF92 or $FF93 misses an interrupt that came less than this long
// before it, and leaves it for the next read.  Enabling HBORD still flags it if
// it ended less than this long before the write.  Luc Dion's GIMESCAN shows both,
// by how HBORD moves with the width of the dots.
static constexpr int GIME_INTERRUPT_READ_CLOCKS = 6;
static constexpr int GIME_HBORD_ENABLE_CLOCKS = 12;

// Scanlines in a field at 60 Hz and 50 Hz, as Luc Dion measured, and those from
// field sync falling to our first one
static constexpr int GIME_FIELD_LINES_60HZ = 263;
static constexpr int GIME_FIELD_LINES_50HZ = 314;
static constexpr int GIME_FIELD_SYNC_LINES = 18;

// The GIME counts 114 fast CPU cycles in a scanline, of eight pixels each.  Our
// scanline starts at the first of these positions within that count.  The others
// place our narrow active video and our screen in it.
static constexpr int GIME_FIRST_POSITION = 71;
static constexpr int GIME_POSITIONS = 114 * 8;
static constexpr int GIME_NARROW_VIDEO_POSITION = 239;
static constexpr int GIME_PIXEL_POSITION = 135;     // for the fetched pixels
static constexpr int GIME_BORDER_POSITION = 132;    // for the side borders

// The 1987 GIME moves to the next row at the first of these.  The 1986 GIME can
// from the second one, as HS falls, until the picture starts.  Wide dots delay
// HS, see dot_delay.
static constexpr int GIME_ROW_POSITION = 16 * 8 + 4;
static constexpr int GIME_ROW_REQUEST_POSITION = 112 * 8 + 7;

// The bytes per row set the rate of fetches between these positions, and they
// run at the full rate in the rest of the scanline.  These match real 1986 and
// 1987 GIMEs' captures of GIMEBRD, whose picture continues across the borders.
static constexpr int GIME_FETCH_RATE_START = GIME_TYPE_1987 ? 140 : 134;
static constexpr int GIME_FETCH_RATE_END = 109 * 8 + 4;

// the GIME's count of scanlines at the first one of ours, as refreshes use it
static constexpr int GIME_FIRST_SCANLINE = GIME_TYPE_1987 ? 16 : 17;

// VDG clocks of active video in 32- and 40-byte modes
static constexpr int GIME_ACTIVE_VIDEO_CLOCKS = 128;
static constexpr int GIME_WIDE_ACTIVE_VIDEO_CLOCKS = 160;

#define LOG_INT_MASKING (1U <<  1)
#define LOG_GIME        (1U <<  2)
#define LOG_TIMER       (1U <<  3)
#define LOG_PALETTE     (1U <<  4)
#define LOG_MMU         (1U <<  5)
#define LOG_FBITS       (1U <<  6)
#define LOG_VBITS       (1U <<  7)
#define LOG_PBITS       (1U <<  8)
#define LOG_TBITS       (1U <<  9)
#define LOG_MBITS       (1U << 10)
#define LOG_RBITS       (1U << 11)

#define VERBOSE (0)
//#define VERBOSE (LOG_GIME|LOG_PBITS|LOG_PBITS|LOG_MMU)

#include "logmacro.h"

#define LOGINTMASKING(...) LOGMASKED(LOG_INT_MASKING, __VA_ARGS__)
#define LOGGIME(...) LOGMASKED(LOG_GIME, __VA_ARGS__)
#define LOGTIMER(...) LOGMASKED(LOG_TIMER, __VA_ARGS__)
#define LOGPALETTE(...) LOGMASKED(LOG_PALETTE, __VA_ARGS__)
#define LOGMMU(...) LOGMASKED(LOG_MMU, __VA_ARGS__)
#define LOGFBITS(...) LOGMASKED(LOG_FBITS, __VA_ARGS__)
#define LOGVBITS(...) LOGMASKED(LOG_VBITS, __VA_ARGS__)
#define LOGPBITS(...) LOGMASKED(LOG_PBITS, __VA_ARGS__)
#define LOGTBITS(...) LOGMASKED(LOG_TBITS, __VA_ARGS__)
#define LOGMBITS(...) LOGMASKED(LOG_MBITS, __VA_ARGS__)
#define LOGRBITS(...) LOGMASKED(LOG_RBITS, __VA_ARGS__)



//**************************************************************************
//  DEVICE SETUP
//**************************************************************************

//-------------------------------------------------
//  ctor
//-------------------------------------------------

gime_device::gime_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock, bool pal)
	: mc6847_friend_device(mconfig, type, tag, owner, clock, true, pal ? 312 : 263, 25+192+26+1, 8, true, pal, pal ? 0 : 1)
	, sam6883_friend_device_interface(mconfig, *this, 8)
	, m_write_irq(*this)
	, m_write_firq(*this)
	, m_read_floating_bus(*this, 0)
	, m_write_cart_page(*this)
	, m_maincpu(*this, finder_base::DUMMY_TAG)
	, m_ram(*this, finder_base::DUMMY_TAG)
	, m_cart_device(*this, finder_base::DUMMY_TAG)
	, m_rom(nullptr)
	, m_rom_region(*this, finder_base::DUMMY_TAG)
{
}



//-------------------------------------------------
//  device_start - device-specific startup
//-------------------------------------------------

void gime_device::device_start()
{
	if (!m_ram->started())
		throw device_missing_dependencies();

	if (!m_cart_device->started())
		throw device_missing_dependencies();

	if (!m_cpu->started())
		throw device_missing_dependencies();

	const uint8_t *font_rom_base = m_font_rom_region->base();
	auto *text_fontdata = m_character_map.get_text_fontdata();

	// lo-res GIME font ROM (characters scattered across three raw blocks)
	int source_order[96], out_idx = 0;
	for (int ch = 64; ch <= 95;  ch++) source_order[out_idx++] = ch;
	for (int ch = 32; ch <= 63;  ch++) source_order[out_idx++] = ch;
	for (int ch = 96; ch <= 127; ch++) source_order[out_idx++] = ch;

	decode_gime_font_rom(font_rom_base, *text_fontdata, 96, /*row_offset=*/1, source_order);

	// inherited device_start - need to do this after checking dependencies
	// and after setting up 8x12 low res font
	super::device_start();

	// decode the hi-res GIME font ROM. 128 characters, no index remapping,
	// glyphs start at row 0 of the 12-row canvas.
	decode_gime_font_rom(font_rom_base, hires_font, 128, /*row_offset=*/0);

	// initialize variables
	memset(m_scanlines, 0, sizeof(m_scanlines));
	m_interrupt_value = INTERRUPT_TMR | INTERRUPT_VBORD;
	m_irq = 0x00;
	m_firq = 0x00;
	m_timer_stopped = true;
	m_timer_pending = true;

	// allocate timer
	m_gime_clock_timer = timer_alloc(FUNC(gime_device::timer_elapsed), this);
	m_vertical_border_timer = timer_alloc(FUNC(gime_device::vertical_border_interrupt), this);
	m_start_address_timer = timer_alloc(FUNC(gime_device::take_start_address), this);
	m_horizontal_border_timer = timer_alloc(FUNC(gime_device::horizontal_border_interrupt), this);
	m_cpu_clock_timer = timer_alloc(FUNC(gime_device::cpu_clock_changed), this);

	// setup banks
	assert(std::size(m_read_banks) == std::size(m_write_banks));
	for (int i = 0; i < std::size(m_read_banks); i++)
	{
		char buffer[8];
		snprintf(buffer, std::size(buffer), "rbank%d", i);
		m_read_banks[i] = machine().root_device().membank(buffer);
		snprintf(buffer, std::size(buffer), "wbank%d", i);
		m_write_banks[i] = machine().root_device().membank(buffer);
	}

	// set up ROM/RAM pointers
	m_rom = m_rom_region->base();
	m_cart_rom = m_cart_device->get_cart_base();
	m_cart_size = m_cart_device->get_cart_size();
	std::fill(std::begin(m_cart_read_offsets), std::end(m_cart_read_offsets), 0);

	// populate palettes
	m_composite_phase_invert = false;
	update_rgb_palette();
	update_composite_palette();

	// set up save states
	save_item(NAME(m_gime_registers));
	save_item(NAME(m_mmu));
	save_item(NAME(m_sam_state));
	save_item(NAME(m_ff22_value));
	save_item(NAME(m_ff23_value));
	save_item(NAME(m_interrupt_value));
	save_item(NAME(m_irq));
	save_item(NAME(m_firq));
	save_item(NAME(m_timer_stopped));
	save_item(NAME(m_timer_pending));
	save_item(NAME(m_is_blinking));
	save_item(NAME(m_blink_divider));
	save_item(NAME(m_palette));
	save_item(NAME(m_palette_access_count));
	save_item(STRUCT_MEMBER(m_palette_accesses, m_start));
	save_item(STRUCT_MEMBER(m_palette_accesses, m_change));
	save_item(STRUCT_MEMBER(m_palette_accesses, m_end));
	save_item(STRUCT_MEMBER(m_palette_accesses, m_index));
	save_item(STRUCT_MEMBER(m_palette_accesses, m_previous));
	save_item(STRUCT_MEMBER(m_palette_accesses, m_color));
	save_item(NAME(m_resolution_change_count));
	save_item(STRUCT_MEMBER(m_resolution_changes, m_position));
	save_item(STRUCT_MEMBER(m_resolution_changes, m_ff98_value));
	save_item(STRUCT_MEMBER(m_resolution_changes, m_ff99_value));
	save_item(NAME(m_composite_phase_invert));
	save_item(NAME(m_video_position));
	save_item(NAME(m_scanline_pitch));
	save_item(NAME(m_scanline_lines_per_row));
	save_item(NAME(m_row_advance_pending));
	save_item(NAME(m_horizontal_offset));
	save_item(NAME(m_horizontal_offset_latched));
	save_item(NAME(m_horizontal_offset_taken));
	save_item(NAME(m_line_in_row));
	save_item(NAME(m_legacy_video));
	save_item(NAME(m_scanlines_recorded));
	save_item(NAME(m_interrupt_time));
	save_item(NAME(m_late_irq));
	save_item(NAME(m_late_firq));
	save_item(NAME(m_previous_scanlines_recorded));
	save_item(NAME(m_picture_open));
	save_item(NAME(m_picture_tracker.m_open));
	save_item(NAME(m_picture_tracker.m_starting));
	save_item(NAME(m_picture_tracker.m_delay));
	save_item(NAME(m_picture_tracker.m_starts));
	save_item(NAME(m_position));
	save_item(NAME(m_recorded_from_start));
	save_item(NAME(m_row_step));
	save_item(NAME(m_row_requests));
	save_item(NAME(m_picture_start));
	save_item(NAME(m_picture_end));
	save_item(NAME(m_fetch_word));
	save_item(NAME(m_scanline_position));
	save_item(NAME(m_previous_scanline_position));
	save_item(NAME(m_scanline_ff98));
	save_item(NAME(m_scanline_ff99));

	for (int i = 0; i < std::size(m_scanlines); i++)
	{
		save_item(NAME(m_scanlines[i].m_border), i);
		save_item(NAME(m_scanlines[i].m_css), i);
		save_item(NAME(m_scanlines[i].m_line_in_row), i);
		save_item(NAME(m_scanlines[i].m_ff22_value), i);
		save_item(NAME(m_scanlines[i].m_ff98_value), i);
		save_item(NAME(m_scanlines[i].m_ff99_value), i);
		save_item(NAME(m_scanlines[i].m_mode), i);
		save_item(NAME(m_scanlines[i].m_data), i);
		save_item(NAME(m_scanlines[i].m_palette), i);
		save_item(NAME(m_scanlines[i].m_palette_access_count), i);
		save_item(STRUCT_MEMBER(m_scanlines[i].m_palette_accesses, m_start), i);
		save_item(STRUCT_MEMBER(m_scanlines[i].m_palette_accesses, m_change), i);
		save_item(STRUCT_MEMBER(m_scanlines[i].m_palette_accesses, m_end), i);
		save_item(STRUCT_MEMBER(m_scanlines[i].m_palette_accesses, m_index), i);
		save_item(STRUCT_MEMBER(m_scanlines[i].m_palette_accesses, m_previous), i);
		save_item(STRUCT_MEMBER(m_scanlines[i].m_palette_accesses, m_color), i);
		save_item(NAME(m_scanlines[i].m_resolution_changed), i);
		save_item(NAME(m_scanlines[i].m_picture_start), i);
		save_item(NAME(m_scanlines[i].m_picture_end), i);
		save_item(NAME(m_scanlines[i].m_pixels), i);
	}
}



//-------------------------------------------------
//  update_rgb_palette
//-------------------------------------------------

void gime_device::update_rgb_palette()
{
	for (int color = 0; color < 64; color++)
	{
		m_rgb_palette[color] = get_rgb_color(color);
	}
}



//-------------------------------------------------
//  update_composite_palette
//-------------------------------------------------

void gime_device::update_composite_palette()
{
	for (int color = 0; color < 64; color++)
	{
		m_composite_palette[color] = get_composite_color(color);
		m_composite_bw_palette[color] = black_and_white(m_composite_palette[color]);
	}
}



//-------------------------------------------------
//  get_composite_color
//-------------------------------------------------

inline gime_device::pixel_t gime_device::get_composite_color(int color)
{
	static const pixel_t composite_palette[64] =
	{
		0x000000, 0x004c00, 0x004300, 0x0a3100, 0x2f1b00, 0x550100, 0x6c0000, 0x770006,
		0x71004b, 0x5c008b, 0x3b00b8, 0x1100ca, 0x001499, 0x002c62, 0x004011, 0x004b00,
		0x2d2d2d, 0x069800, 0x288f00, 0x537d00, 0x786700, 0xa04c00, 0xb63402, 0xc3224c,
		0xbd1693, 0xa814d5, 0x881cfe, 0x5e2cff, 0x105ee9, 0x0076b2, 0x008b60, 0x009618,
		0x747474, 0x41d714, 0x62cf00, 0x8ebd00, 0xb4a700, 0xdd8c01, 0xf5733a, 0xfe6085,
		0xfd53ce, 0xe950ff, 0xc958ff, 0x9e67ff, 0x4e9aff, 0x36b3f7, 0x26c9a3, 0x2bd558,
		0xfdfdfe, 0x88e85a, 0xa1e03f, 0xbed238, 0xd8c342, 0xf1b161, 0xfea08d, 0xfe95bf,
		0xfd8ef1, 0xef8eff, 0xd895ff, 0xb9a1ff, 0x86c4ff, 0x78d4f2, 0x71e2b6, 0xffffff,
	};

	// composite output with phase inverted
	static const pixel_t composite_palette_180[64] =
	{
		0x000000, 0x5a0e5a, 0x4f0c4f, 0x360f40, 0x0d213c, 0x003334, 0x004141, 0x004943,
		0x005409, 0x005600, 0x114c00, 0x263700, 0x392500, 0x491d00, 0x4f0f3e, 0x590e59,
		0x2d2d2d, 0xb11fb7, 0x9932c1, 0x7248c5, 0x4a5bc2, 0x1a6eba, 0x0077a9, 0x008c62,
		0x009619, 0x039700, 0x238f00, 0x467800, 0x9c4e00, 0xb23c00, 0xb92e59, 0xb6209e,
		0x747474, 0xe852ff, 0xcd60ff, 0xa677ff, 0x7d8aff, 0x4d9eff, 0x32b4ed, 0x29c7a2,
		0x2ad459, 0x39d223, 0x50c11a, 0x72a911, 0xcf831e, 0xf47733, 0xff5f85, 0xfe54d1,
		0xfdfdfc, 0xef8fff, 0xd697ff, 0xb8a4ff, 0x9eb3ff, 0x86c6ff, 0x76d4e7, 0x74ddb3,
		0x77e683, 0x80e170, 0x92d56b, 0xacc466, 0xeaac71, 0xffa385, 0xff95c1, 0xffffff
	};

	return (m_composite_phase_invert) ? composite_palette_180[color] : composite_palette[color];
}



//-------------------------------------------------
//  get_rgb_color
//-------------------------------------------------

inline gime_device::pixel_t gime_device::get_rgb_color(int color)
{
	return  (((color >> 4) & 2) | ((color >> 2) & 1)) * 0x550000 |
			(((color >> 3) & 2) | ((color >> 1) & 1)) * 0x005500 |
			(((color >> 2) & 2) | ((color >> 0) & 1)) * 0x000055;
}



//-------------------------------------------------
//  device_reset - device-specific reset
//-------------------------------------------------

void gime_device::device_reset()
{
	/* Tepolt verifies that the GIME registers are all cleared on initialization */
	memset(m_gime_registers, 0, sizeof(m_gime_registers));

	/* initialize MMU */
	for (int i = 0; i < 8; i++)
		m_mmu[i] = m_mmu[i + 8] = 56 + i;

	/* initialize palette */
	memset(m_palette, 0, sizeof(m_palette));
	m_palette_access_count = 0;
	m_resolution_change_count = 0;

	/* clear SAM state */
	m_sam_state = 0x0000;

	/* clear interrupts; the video timing keeps running, so the border
	   sources keep their state */
	m_irq = 0x00;
	m_firq = 0x00;
	m_is_blinking = false;
	m_blink_divider = false;

	m_legacy_video = false;
	m_scanline_pitch = 0;
	m_scanline_lines_per_row = 1;
	m_row_advance_pending = false;
	m_row_step = true;
	m_row_requests = 0;
	m_horizontal_offset = 0;
	m_horizontal_offset_latched = false;
	m_horizontal_offset_taken = false;
	m_scanline_ff98 = 0;
	m_scanline_ff99 = 0;

	m_displayed_rgb = false;

	m_ff22_value = 0;
	m_ff23_value = 0;

	// the CPU starts at the slow rate, after a fast cycle if it has to wait
	// for a slow one to start
	if (slow_cycle_can_start())
		update_cpu_clock();
	else
	{
		m_sam_state |= SAM_STATE_R1;
		update_cpu_clock();
		m_sam_state &= ~SAM_STATE_R1;
		m_cpu_clock_timer->adjust(clocks_to_attotime(GIME_ONE_FAST_CYCLE_CLOCKS));
	}
	update_memory();
	reset_timer();
}



//-------------------------------------------------
//  device_post_load - device-specific post load
//-------------------------------------------------

void gime_device::device_post_load()
{
	super::device_post_load();
	update_cart_rom();
	update_memory();
	update_cpu_clock();
}



//-------------------------------------------------
//  device_input_ports
//-------------------------------------------------

ioport_constructor gime_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(mc6847_artifacting);
}



//**************************************************************************
//  TIMER
//
//  The CoCo 3 had a timer that was always running, it
//  would decrement over and over again until zero was reached, and at that
//  point, would flag an interrupt.  At this point, the timer starts back up
//  again.
//
//  Writing $FF94 loads the timer, which then counts down and flags an
//  interrupt when it passes zero, on the value plus one'th tick.  Changing
//  TINS only changes what it counts.
//  The 1986 GIME spends one more tick reloading, so after that the interrupt
//  comes every value plus two ticks; the 1987 GIME every value plus one.  The
//  slow timer ticks when HS falls; the fast timer ticks every eight master
//  clocks.  Craig Allsop's GIME video and sync tests (group 3) check all of
//  this to the CPU cycle.
//
//  If the registers hold zero when the timer expires, it stops and holds its
//  output active, so an interrupt enabled after that is flagged at once.
//  Writing zero to a running timer makes it expire on the next tick.  A
//  stopped timer loads a new value on the next tick, even if only $FF95 was
//  written.  Luc Dion measured this on both GIMEs; his GIMESCAN checks it.
//
//  Most CoCo 3 docs, including the specs that Tandy released, say that the
//  high speed timer is 70ns (half of the speed of the main clock crystal).
//  However, it seems that this is in error, and the GIME timer is really a
//  279ns timer (one eighth the speed of the main clock crystal.  Gault's
//  FAQ agrees with this
//
//**************************************************************************

//-------------------------------------------------
//  timer_type
//-------------------------------------------------

gime_device::timer_type_t gime_device::timer_type()
{
	// wraps the GIME register access and returns an enumeration
	return (m_gime_registers[0x01] & 0x20) ? GIME_TIMER_279NSEC : GIME_TIMER_63USEC;
}



//-------------------------------------------------
//  timer_type_string
//-------------------------------------------------

const char *gime_device::timer_type_string()
{
	const char *result;
	switch(timer_type())
	{
		case GIME_TIMER_63USEC:
			result = "63USEC";
			break;
		case GIME_TIMER_279NSEC:
			result = "279NSEC";
			break;
		default:
			fatalerror("Should not get here\n");
	}
	return result;
}



//-------------------------------------------------
//  timer_elapsed
//-------------------------------------------------

TIMER_CALLBACK_MEMBER(gime_device::timer_elapsed)
{
	const uint16_t value = timer_value();

	if (m_timer_pending)
	{
		// this tick loads the counter instead of counting
		if (value != 0)
		{
			m_timer_pending = false;
			m_timer_stopped = false;
			set_interrupt_value(INTERRUPT_TMR, false);
			schedule_timer(value + 1);
		}
		else if (!m_timer_stopped)
		{
			expire_timer(true);
		}
	}
	else if (value == 0)
	{
		expire_timer(true);
	}
	else
	{
		// the counter reloads from the timer registers and keeps going; the
		// 1986 GIME takes one extra tick to reload
		expire_timer(false);
		m_timer_pending = !GIME_TYPE_1987;
		schedule_timer(GIME_TYPE_1987 ? (value + 1) : 1);
	}
}



//-------------------------------------------------
//  expire_timer
//-------------------------------------------------

void gime_device::expire_timer(bool stop)
{
	/* change the blinking value on every second expiry - note that we don't have to use update_value() */
	m_blink_divider = !m_blink_divider;
	if (!m_blink_divider)
		m_is_blinking = !m_is_blinking;

	/* twiddle the timer interrupt, leaving it active if the timer stops */
	set_interrupt_value(INTERRUPT_TMR, true);
	if (!stop)
		set_interrupt_value(INTERRUPT_TMR, false);

	m_timer_stopped = stop;
	m_timer_pending = stop;
}



//-------------------------------------------------
//  reset_timer
//-------------------------------------------------

void gime_device::reset_timer()
{
	/* value is from 0-4095 */
	const uint16_t value = timer_value();

	if (value == 0)
	{
		if (!m_timer_stopped)
		{
			// the slow timer of the 1987 GIME stops at once if the CPU is
			// slow or HS is low; otherwise the next tick stops the timer
			const bool fast_cpu = m_sam_state & SAM_STATE_R1;
			if (GIME_TYPE_1987 && timer_type() == GIME_TIMER_63USEC && (!fast_cpu || !hs_r()))
			{
				m_gime_clock_timer->adjust(attotime::never);
				expire_timer(true);
			}
			else
			{
				schedule_timer(1, true);
			}
		}
	}
	else if (!GIME_TYPE_1987 && m_timer_pending)
	{
		// the 1986 GIME still loads the counter on the next tick
		schedule_timer(1, true);
	}
	else
	{
		m_timer_pending = false;
		m_timer_stopped = false;
		set_interrupt_value(INTERRUPT_TMR, false);
		schedule_timer(value + 1, true);
	}

	LOGTIMER("%s: reset_timer(): timer_type=%s value=%d\n", describe_context(), timer_type_string(), value);
}



//-------------------------------------------------
//  schedule_timer - fire the timer interrupt on
//  the given timer tick after now
//-------------------------------------------------

void gime_device::schedule_timer(int ticks, bool count_now)
{
	if (timer_type() == GIME_TIMER_279NSEC)
	{
		// fast ticks come every eight master clocks
		m_gime_clock_timer->adjust(clocks_to_attotime(ticks * 8));
	}
	else
	{
		// slow ticks come once a scanline, when HS falls
		const int period = 228 * 8;
		const int phase = period - GIME_HSYNC_LOW_PIXEL_CLOCKS * 2 + edge_delay(m_gime_registers[0x08], m_gime_registers[0x09]);

		// the first tick is the next HS fall after now, or one right now if
		// the CPU has just started the timer
		int first = (phase - clocks_since_scanline_start()) % period;
		if (first < 0 || (first == 0 && !count_now))
			first += period;

		m_gime_clock_timer->adjust(clocks_to_attotime(first + (ticks - 1) * period));
	}
}



//-------------------------------------------------
//  change_timer_clock - TINS has changed
//-------------------------------------------------

void gime_device::change_timer_clock()
{
	if (m_gime_clock_timer->expire().is_never())
		return;

	// how many ticks of the other clock were left?
	const int period = (timer_type() == GIME_TIMER_279NSEC) ? 228 * 8 : 8;
	const int clocks = int(attotime_to_clocks(m_gime_clock_timer->remaining() + clocks_to_attotime(1) / 2));
	schedule_timer(std::max((clocks + period - 1) / period, 1));
}



//**************************************************************************
//  MEMORY AND REGISTERS
//**************************************************************************

//-------------------------------------------------
//  update_memory
//-------------------------------------------------

inline void gime_device::update_memory()
{
	for (int bank = 0; bank <= 8; bank++)
	{
		update_memory(bank);
	}
}



//-------------------------------------------------
//  update_memory
//-------------------------------------------------

void gime_device::update_memory(int bank)
{
	// choose bank
	int const bank_index = bank;
	bool cart_selected = false;
	assert((bank >= 0) && (bank < std::size(m_read_banks)) && (bank < std::size(m_write_banks)));
	memory_bank *read_bank = m_read_banks[bank];
	memory_bank *write_bank = m_write_banks[bank];

	// bank 8 is really $FE00-$FEFF; it is weird so adjust for it
	offs_t offset;
	bool force_ram;
	bool enable_mmu = (m_gime_registers[0] & 0x40) ? true : false;
	if (bank == 8)
	{
		bank = 7;
		offset = 0x1e00;
		force_ram = (m_gime_registers[0] & 0x08);
		enable_mmu = enable_mmu && !(m_gime_registers[0] & 0x08);
	}
	else
	{
		offset = 0x0000;
		force_ram = false;
	}

	// is the MMU enabled at $FF90?
	int block;
	if (enable_mmu)
	{
		// check TR register at $FF91
		bank += (m_gime_registers[1] & 0x01) ? 8 : 0;

		// perform the MMU lookup
		block = m_mmu[bank];

		// also check $FF9B - relevant for the 2-8 MB upgrade
		block |= ((uint32_t) ((m_gime_registers[11] >> 4) & 0x03)) << 8;
	}
	else
	{
		// the MMU is not enabled
		block = bank + 56;
	}

	// are we actually in ROM?
	uint8_t *memory;
	bool is_read_only;
	if (((block & 0x3f) >= 0x3c) && !(m_sam_state & SAM_STATE_TY) && !force_ram)
	{
		// we're in ROM
		const uint8_t rom_mode = m_gime_registers[0] & 3;

		// are we in onboard ROM or cart ROM?
		if (rom_mode == 3 || (rom_mode < 2 && (block & 0x3f) >= 0x3e))
		{
			if (m_cart_rom)
			{
				// perform the look up (ROM page is pinned to MMU slot)
				m_cart_read_offsets[bank_index] = (((bank & 3) ^ 2) * 0x2000) % m_cart_size + offset;
				cart_selected = m_cart_device->cts_read_is_dynamic();
				memory = &m_cart_rom[(((bank & 3) ^ 2) * 0x2000) % m_cart_size];
			}
			else
			{
				memory = 0;
			}
		}
		else
		{
			memory = &m_rom[(bank & 3) * 0x2000];
		}
		is_read_only = true;
	}
	else
	{
		// we're in RAM
		memory = memory_pointer(block * 0x2000);
		is_read_only = false;
	}

	// Dynamic cartridges (e.g. flash status and read-triggered programming)
	// need CTS cycles only in pages that currently select cartridge ROM.
	m_write_cart_page(bank_index, cart_selected ? 1 : 0);

	// set the banks
	if (memory)
	{
		read_bank->set_base(memory + offset);
		write_bank->set_base(is_read_only ? m_dummy_bank : memory + offset);
	}
	else
	{
		read_bank->set_base(m_dummy_bank);
		write_bank->set_base(m_dummy_bank);
	}
}



//-------------------------------------------------
//  cart_page_r - cartridge ROM read for a page
//  mapped to a dynamic cartridge
//-------------------------------------------------

u8 gime_device::cart_page_r(int page, offs_t offset)
{
	return m_cart_device->cts_read(m_cart_read_offsets[page] + offset);
}



//-------------------------------------------------
//  memory_pointer
//-------------------------------------------------

uint8_t *gime_device::memory_pointer(uint32_t address)
{
	return &m_ram->pointer()[address % m_ram->size()];
}



//-------------------------------------------------
//  pia_write - observe writes to pia 1
//-------------------------------------------------

void gime_device::pia_write(offs_t offset, uint8_t data)
{
	if (offset == 0x03)
		m_ff23_value = data;

	/* only cache writes to $FF22 if the data register is addressed */
	if (offset == 0x02 && ((m_ff23_value & 0x04) == 0x04))
	{
		if (m_legacy_video && ((m_ff22_value ^ data) & MODE_CSS))
			video_flush();
		m_ff22_value = data;
	}
}



//-------------------------------------------------
//  update_cart_rom
//-------------------------------------------------

void gime_device::update_cart_rom()
{
	m_cart_rom = m_cart_device->get_cart_base();
	m_cart_size = m_cart_device->get_cart_size();
	update_memory();
}



//-------------------------------------------------
//  read
//-------------------------------------------------

uint8_t gime_device::read(offs_t offset)
{
	uint8_t data = 0x00;

	switch(offset & 0xf0)
	{
		case 0x00:
			data = read_gime_register(offset);    // $FF90 - $FF9F
			break;

		case 0x10:
			data = read_mmu_register(offset);     // $FFA0 - $FFAF
			break;

		case 0x20:
			data = read_palette_register(offset); // $FFB0 - $FFBF
			break;

		default:
			data = read_floating_bus();
			break;
	}

	return data;
}



//-------------------------------------------------
//  read_gime_register
//-------------------------------------------------

inline uint8_t gime_device::read_gime_register(offs_t offset)
{
	offset &= 0x0f;

	uint8_t result;
	switch(offset)
	{
		case 2: // $FF92 - read pending IRQs
			{
				const uint8_t late = late_interrupts() & m_late_irq;
				result = m_irq & ~late;
				change_gime_irq(late);
			}
			break;

		case 3: // $FF93 - read pending FIRQs
			{
				const uint8_t late = late_interrupts() & m_late_firq;
				result = m_firq & ~late;
				change_gime_firq(late);
			}
			break;

#ifdef NOPE_NOT_READABLE
		case 14:
		case 15:
			// these (I guess) are readable (Mametesters bug #05135)
			result = m_gime_registers[offset];
			break;
#endif

		default:
			// the others are not readable; read floating bus (Mametesters bug #05135)
			result = read_floating_bus();
			break;
	}
	return result;
}



//-------------------------------------------------
//  read_mmu_register
//-------------------------------------------------

inline uint8_t gime_device::read_mmu_register(offs_t offset)
{
	return (m_mmu[offset & 0x0f] & 0x3f) | (read_floating_bus() & 0xc0);
}



//-------------------------------------------------
//  read_palette_register
//-------------------------------------------------

inline uint8_t gime_device::read_palette_register(offs_t offset)
{
	// Bits 7/6 are floating, and behave oddly.  On a real CoCo 3
	//
	//  POKE&HFFB1,255:PRINTPEEK(&HFFB1)    returns 127.
	//  POKE&HFFB1,0:PRINTPEEK(&HFFB1)      returns 64
	//
	// This is because of the floating bus
	const uint8_t color = m_palette[offset & 0x0f];
	add_palette_access(offset & 0x0f, color, color);
	return color | (read_floating_bus() & 0xc0);
}



//-------------------------------------------------
//  read_floating_bus
//-------------------------------------------------

inline uint8_t gime_device::read_floating_bus()
{
	return m_read_floating_bus(0);
}



//-------------------------------------------------
//  write
//-------------------------------------------------

void gime_device::write(offs_t offset, uint8_t data)
{
	switch(offset & 0xf0)
	{
		case 0x00:
			write_gime_register(offset & 0x0f, data);               // $FF90 - $FF9F
			break;

		case 0x10:
			write_mmu_register(offset & 0x0f, data);                // $FFA0 - $FFAF
			break;

		case 0x20:
			write_palette_register(offset & 0x0f, data & 0x3f);     // $FFB0 - $FFBF
			break;

		case 0x30:
		case 0x40:
			write_sam_register(offset - 0x30);                      // $FFC0 - $FFDF
			break;
	}
}



//-------------------------------------------------
//  write_gime_register
//-------------------------------------------------

inline void gime_device::write_gime_register(offs_t offset, uint8_t data)
{
	// sanity check input
	offset &= 0x0f;

	LOGGIME("%s: CoCo3 GIME: $%04x <== $%02x\n", describe_context(), offset + 0xff90, data);

	// make the change, and track the difference
	uint8_t xorval = m_gime_registers[offset] ^ data;
	if (offset == 0x0a && (xorval & 0x3f) && !m_legacy_video)
		video_flush();
	if ((offset == 0x08 || offset == 0x09 || offset == 0x0f) && xorval)
		advance_picture(scanline_position((offset == 0x08) ? GIME_MODE_CHANGE_DELAY : GIME_RESOLUTION_CHANGE_DELAY));
	if (((offset == 0x08 && (xorval & 0x87)) || (offset == 0x09 && (xorval & 0x1f))
		|| (offset == 0x0f && xorval)) && (!m_legacy_video || (offset == 0x09 && (xorval & 0x10))))
	{
		// Flush before mode, row height or offset changes.  A write before the
		// active area leaves the pending row advance alone, so the new height
		// applies to it; a later write only affects the next line.
		video_flush();
	}
	m_gime_registers[offset] = data;

	switch(offset)
	{
		case 0x00:
			// $FF90 Initialization register 0
			//        Bit 7 COCO 1=CoCo compatible mode
			//        Bit 6 MMUEN 1=MMU enabled
			//        Bit 5 IEN 1 = GIME chip IRQ enabled
			//        Bit 4 FEN 1 = GIME chip FIRQ enabled
			//        Bit 3 MC3 1 = RAM at FEXX is constant
			//        Bit 2 MC2 1 = standard SCS (Spare Chip Select)
			//        Bit 1 MC1 ROM map control
			//        Bit 0 MC0 ROM map control
			if (xorval & 0x4b)
				update_memory();

			// IRQ master switch changed?
			if (xorval & 0x20)
			{
				if (data & 0x20)
					m_write_irq(irq_r());
				else
					m_write_irq(false);
			}

			// FIRQ master switch changed?
			if (xorval & 0x10)
			{
				if (data & 0x10)
					m_write_firq(firq_r());
				else
					m_write_firq(false);
			}
			break;

		case 0x01:
			//  $FF91 Initialization register 1
			//        Bit 7 Unused
			//        Bit 6 Unused
			//        Bit 5 TINS Timer input select; 1 = 280 nsec, 0 = 63.5 usec
			//        Bit 4 Unused
			//        Bit 3 Unused
			//        Bit 2 Unused
			//        Bit 1 Unused
			//        Bit 0 TR Task register select
			if (xorval & 0x01)
				update_memory();

			// The timer keeps its count
			if (xorval & 0x20)
				change_timer_clock();
			break;

		case 0x02:
			//  $FF92 Interrupt request enable register
			//        Bit 7 Unused
			//        Bit 6 Unused
			//        Bit 5 TMR Timer interrupt
			//        Bit 4 HBORD Horizontal border interrupt
			//        Bit 3 VBORD Vertical border interrupt
			//      ! Bit 2 EI2 Serial data interrupt
			//        Bit 1 EI1 Keyboard interrupt
			//        Bit 0 EI0 Cartridge interrupt
			LOGINTMASKING("%s: GIME IRQ: Interrupts { %s%s%s%s%s%s} enabled\n",
				describe_context(),
				(data & 0x20) ? "TMR " : "",
				(data & 0x10) ? "HBORD " : "",
				(data & 0x08) ? "VBORD " : "",
				(data & 0x04) ? "EI2 " : "",
				(data & 0x02) ? "EI1 " : "",
				(data & 0x01) ? "EI0 " : "");

			// Interrupts are acknowledged by reading this register.  Writing
			// it leaves pending interrupts alone, even ones being disabled;
			// Craig Allsop's GIME tests 3.8 and 3.9 read them back afterwards.
			//
			// A flag is set when its source and its enable bit both become
			// active, so enabling an interrupt whose source is already active
			// flags it straight away.  Luc Dion's GIMETST1 relies on this to
			// take a VBORD FIRQ in the border.
			change_gime_irq(m_irq | (active_interrupt_sources() & xorval & data));
			break;

		case 0x03:
			//  $FF93 Fast interrupt request enable register
			//        Bit 7 Unused
			//        Bit 6 Unused
			//        Bit 5 TMR Timer interrupt
			//        Bit 4 HBORD Horizontal border interrupt
			//        Bit 3 VBORD Vertical border interrupt
			//      ! Bit 2 EI2 Serial data interrupt
			//        Bit 1 EI1 Keyboard interrupt
			//        Bit 0 EI0 Cartridge interrupt
			LOGINTMASKING("%s: GIME FIRQ: Interrupts { %s%s%s%s%s%s} enabled\n",
				describe_context(),
				(data & 0x20) ? "TMR " : "",
				(data & 0x10) ? "HBORD " : "",
				(data & 0x08) ? "VBORD " : "",
				(data & 0x04) ? "EI2 " : "",
				(data & 0x02) ? "EI1 " : "",
				(data & 0x01) ? "EI0 " : "");

			// Interrupts are acknowledged by reading this register.  Writing
			// it leaves pending interrupts alone, even ones being disabled;
			// Craig Allsop's GIME tests 3.8 and 3.9 read them back afterwards.
			//
			// A flag is set when its source and its enable bit both become
			// active, so enabling an interrupt whose source is already active
			// flags it straight away.  Luc Dion's GIMETST1 relies on this to
			// take a VBORD FIRQ in the border.
			change_gime_firq(m_firq | (active_interrupt_sources() & xorval & data));
			break;

		case 0x04:
			//  $FF94 Timer register MSB
			//        Bits 4-7 Unused
			//        Bits 0-3 High order four bits of the timer
			reset_timer();
			break;

		case 0x05:
			//  $FF95 Timer register LSB
			//        Bits 0-7 Low order eight bits of the timer
			//
			// This does not restart a running timer, but a stopped one
			// loads the new value on the next tick
			if (m_timer_stopped)
				schedule_timer(1, true);
			break;

		case 0x08:
			//  $FF98 Video Mode Register
			//        Bit 7 BP 0 = Text modes, 1 = Graphics modes
			//        Bit 6 Unused
			//      ! Bit 5 BPI Burst Phase Invert (Color Set)
			//        Bit 4 MOCH 1 = Monochrome on Composite
			//      ! Bit 3 H50 1 = 50 Hz power, 0 = 60 Hz power
			//        Bits 0-2 LPR Lines per row
			if (xorval & 0x20)
			{
				// on phase invert re-load the alternate composite palette
				m_composite_phase_invert = (data & 0x20);
				update_composite_palette();
			}
			if (xorval & 0x80)
			{
				change_row_requests(m_gime_registers[0x09]);
				add_resolution_change(GIME_MODE_CHANGE_DELAY);
				change_horizontal_edges(data ^ xorval, m_gime_registers[0x09]);
			}
			if (xorval & 0x08)
			{
				update_field_length();
				update_geometry();
			}

			break;

		case 0x09:
			//  $FF99 Video Resolution Register
			//        Bit 7 Undefined
			//        Bits 5-6 LPF Lines per Field (Number of Rows)
			//        Bits 2-4 HRES Horizontal Resolution
			//                     000=16 bytes per row
			//                     001=20 bytes per row
			//                     010=32 bytes per row
			//                     011=40 bytes per row
			//                     100=64 bytes per row
			//                     101=80 bytes per row
			//                     110=128 bytes per row
			//                     111=160 bytes per row
			//        Bits 0-1 CRES Color Resolution
			if (xorval & 0x60)
				update_geometry();
			if (xorval & 0x1f)
			{
				change_row_requests(data ^ xorval);
				add_resolution_change(GIME_RESOLUTION_CHANGE_DELAY);
				change_horizontal_edges(m_gime_registers[0x08], data ^ xorval);
			}
			break;

		case 0x0a:
			//  $FF9A Border Register
			//        Bits 6,7 Unused
			//        Bits 0-5 BRDR Border color
			break;

		case 0x0c:
			//  $FF9C Vertical Scroll Register
			//        Bits 4-7 Reserved
			//        Bits 0-3 VSC Vertical Scroll bits
			break;

		case 0x0b:
			//  $FF9B Two/Eight Megabyte Upgrade register
			//
			// This variable is weird; it affects both the video position, but
			// it also affects normal memory mapping.  However, changing $FF9B
			// alone won't affect the MMU; writes to $FFAx are required to "latch"
			// in the $FF9B value.
			//
			// The reason that $FF9B is not mentioned in official documentation
			// is because it is only meaningful in CoCo 3's with the 2MB upgrade
			break;

		case 0x0d:
		case 0x0e:
			//  $FF9B,$FF9D,$FF9E Vertical Offset Registers
			//
			//  According to JK, if an odd value is placed in $FF9E on the 1986
			//  GIME, the GIME crashes
			break;

		case 0x0f:
			//  $FF9F Horizontal Offset Register
			//       Bit 7 HVEN Horizontal Virtual Enable
			//       Bits 0-6 X0-X6 Horizontal Offset Address
			//
			//  Unline $FF9D-E, this value can be modified mid frame
			//
			//  Note that the FF9F offset is shifted by one bit (e.g. - $FF9F=$03 will
			//  be a six byte offset).  Also note that scanlines wrap at 256 byte boundaries
			//  without regard to bit 7.
			//
			//  On the 1986 GIME, changing bit 7 within a row can also move the row
			//  address on.  The status panel of Cloud Kingdoms depends on this.
			if (xorval & 0x80)
			{
				change_row_requests(m_gime_registers[0x09]);
				add_resolution_change(GIME_RESOLUTION_CHANGE_DELAY);
			}
			break;
	}
}



//-------------------------------------------------
//  write_mmu_register
//-------------------------------------------------

inline void gime_device::write_mmu_register(offs_t offset, uint8_t data)
{
	offset &= 0x0f;

	// Check to see if the MMU register has changed.  If we have more than 512k of RAM
	// then we have to always update because this is the point at which the MMU makes
	// decisions based off of $FF9B
	if ((m_mmu[offset] != data) || (m_ram->size() > 512*1024))
	{
		m_mmu[offset] = data;
		update_memory(offset & 0x07);
	}

	LOGMMU("%s: MMU Write: $%04x <== $%02X\n",describe_context(), 0xffa0+offset, data );
}



//-------------------------------------------------
//  write_palette_register
//-------------------------------------------------

inline void gime_device::write_palette_register(offs_t offset, uint8_t data)
{
	offset &= 0x0f;

	LOGPALETTE("%s: CoCo3 Palette: $%04x <== $%02x\n", describe_context(), offset + 0xffB0, data);

	// capture the video data fetched so far
	if (m_palette[offset] != data)
		video_flush();

	add_palette_access(offset, m_palette[offset], data);
	m_palette[offset] = data;
}



//-------------------------------------------------
//  add_palette_access - note where on the current
//  scanline the CPU accesses a palette register
//-------------------------------------------------

void gime_device::add_palette_access(uint8_t index, uint8_t previous, uint8_t color)
{
	if (machine().side_effects_disabled() || m_palette_access_count >= MAX_PALETTE_ACCESSES)
		return;

	// The CPU takes over the palette's address lines for the access, so the
	// picture shows the register's color instead of its own.  This lasts for
	// a CPU cycle on the 1986 GIME, and 3/4 of one on the 1987 GIME.  At the
	// fast rate, GIMETORT gives its position.  At the slow rate only its
	// length is known, so it is assumed to end as late after the cycle.
	const int cycle = (m_sam_state & SAM_STATE_R1) ? 8 : 16;
	const int active_clock = GIME_ACTIVE_VIDEO_CLOCK;
	const int position = clocks_since_scanline_start() / 2 - active_clock * 4 + NARROW_BORDER;

	palette_access &access = m_palette_accesses[m_palette_access_count++];
	access.m_start = position + 8 - cycle;
	access.m_change = position + GIME_COLOR_CHANGE_DELAY;
	access.m_end = access.m_start + (GIME_TYPE_1987 ? cycle * 3 / 4 : cycle);
	access.m_index = index;
	access.m_previous = previous;
	access.m_color = color;
}



//-------------------------------------------------
//  record_palette - record the palette at the
//  start of a completed scanline, and the accesses
//  made to it since
//-------------------------------------------------

void gime_device::record_palette(uint16_t physical_scanline)
{
	scanline_record &scanline = m_scanlines[physical_scanline];

	// undo this scanline's writes to find the palette it started with
	uint8_t colors[16];
	std::copy_n(m_palette, 16, colors);
	for (int i = m_palette_access_count - 1; i >= 0; i--)
		colors[m_palette_accesses[i].m_index] = m_palette_accesses[i].m_previous;

	for (int i = 0; i < 16; i++)
		update_value(&scanline.m_palette[i], colors[i]);
	update_value(&scanline.m_palette_access_count, m_palette_access_count);
	for (int i = 0; i < m_palette_access_count; i++)
	{
		const palette_access &access = m_palette_accesses[i];
		update_value(&scanline.m_palette_accesses[i].m_start, access.m_start);
		update_value(&scanline.m_palette_accesses[i].m_change, access.m_change);
		update_value(&scanline.m_palette_accesses[i].m_end, access.m_end);
		update_value(&scanline.m_palette_accesses[i].m_index, access.m_index);
		update_value(&scanline.m_palette_accesses[i].m_previous, access.m_previous);
		update_value(&scanline.m_palette_accesses[i].m_color, access.m_color);
	}
}



//-------------------------------------------------
//  write_sam_register
//-------------------------------------------------

inline void gime_device::write_sam_register(offs_t offset)
{
	// The GIME has no address dependent rate, and ignores $FFD6-$FFD7
	if ((offset >> 1) == 11)
		return;

	/* change the SAM state */
	uint16_t xorval = alter_sam_state(offset);

	/* $FFDE-F can trigger a memory update */
	if (xorval & SAM_STATE_TY)
		update_memory();

	// Changing the clock in the middle of a time slice would also change the
	// length of the cycles already run in it, putting the CPU out of step
	// with the video timing, so end the slice first.
	if (xorval & SAM_STATE_R1)
	{
		// The cycle that writes here already runs at the new rate, but has
		// been counted at the old one.  A slow cycle takes one more fast
		// cycle, and another if it had to wait to start.  A fast one takes
		// one less, which cpu_clock_changed makes up.  This matches real
		// 1986 and 1987 GIMEs' captures of Luc Dion's GIMETORT.
		const bool speed_up = m_sam_state & SAM_STATE_R1;
		if (!speed_up)
			m_cpu->adjust_icount(slow_cycle_can_start() ? -2 : -1);

		m_cpu_clock_timer->adjust(attotime::zero, speed_up ? 1 : 0);
	}

	if (xorval & (SAM_STATE_F6|SAM_STATE_F5|SAM_STATE_F4|SAM_STATE_F3|SAM_STATE_F2|SAM_STATE_F1|SAM_STATE_F0))
	{
		LOGFBITS("%s: SAM F Address: $%04x\n",
			describe_context(),
			display_offset());
	}

	if (xorval & (SAM_STATE_V0|SAM_STATE_V1|SAM_STATE_V2))
	{
		LOGVBITS("%s: SAM V Bits: $%02x\n",
			describe_context(),
			(m_sam_state & (SAM_STATE_V0|SAM_STATE_V1|SAM_STATE_V2)));
	}

	if (xorval & (SAM_STATE_P1))
	{
		LOGPBITS("%s: SAM P1 Bit: $%02x\n",
			describe_context(),
			(m_sam_state & (SAM_STATE_P1)) >> 10);
	}

	if (xorval & (SAM_STATE_TY))
	{
		LOGTBITS("%s: SAM TY Bits: $%02x\n",
			describe_context(),
			(m_sam_state & (SAM_STATE_TY)) >> 15);
	}

	if (xorval & (SAM_STATE_M0|SAM_STATE_M1))
	{
		LOGMBITS("%s: SAM M Bits: $%02x\n",
			describe_context(),
			(m_sam_state & (SAM_STATE_M0|SAM_STATE_M1)) >> 9);
	}

	if (xorval & SAM_STATE_R1)
	{
		LOGRBITS("%s: SAM R1 Bit: $%02x\n",
			describe_context(),
			(m_sam_state & SAM_STATE_R1) >> 12);
	}
}


//-------------------------------------------------
//  cpu_clock_changed
//-------------------------------------------------

TIMER_CALLBACK_MEMBER(gime_device::cpu_clock_changed)
{
	if (param)
	{
		// make up a fast cycle, by running two in the time of one
		m_cpu->owner()->set_unscaled_clock(clock() / sam6883_friend_device_interface::m_divider);
		m_cpu_clock_timer->adjust(clocks_to_attotime(GIME_ONE_FAST_CYCLE_CLOCKS));
	}
	else
		update_cpu_clock();
}



//-------------------------------------------------
//  interrupt_rising_edge
//-------------------------------------------------

void gime_device::interrupt_rising_edge(uint8_t interrupt)
{
	if (!late_interrupts())
		m_late_irq = m_late_firq = 0;
	m_interrupt_time = machine().time();

	// evaluate IRQ
	if (m_gime_registers[0x02] & interrupt)
	{
		m_late_irq |= interrupt & ~m_irq;
		change_gime_irq(m_irq | interrupt);
	}

	// evaluate FIRQ
	if (m_gime_registers[0x03] & interrupt)
	{
		m_late_firq |= interrupt & ~m_firq;
		change_gime_firq(m_firq | interrupt);
	}
}


//-------------------------------------------------
//  change_gime_irq
//-------------------------------------------------

void gime_device::change_gime_irq(uint8_t data)
{
	// did the value actually change?
	if (m_irq != data)
	{
		m_irq = data;
		if (m_gime_registers[0x00] & 0x20)
			m_write_irq(irq_r());
		else
			m_write_irq(false);
	}
}


//-------------------------------------------------
//  change_gime_firq
//-------------------------------------------------

void gime_device::change_gime_firq(uint8_t data)
{
	// did the value actually change?
	if (m_firq != data)
	{
		m_firq = data;
		if (m_gime_registers[0x00] & 0x10)
			m_write_firq(firq_r());
		else
			m_write_firq(false);
	}
}


//**************************************************************************
//  VIDEO STATE
//**************************************************************************

//-------------------------------------------------
//  get_video_base
//
//  The purpose of the ff9d_mask and ff9e_mask is to mask out bits that are
//  ignored in lo-res mode.  Specifically, $FF9D is masked with $E0, and
//  $FF9E is masked with $3F
//
//  John Kowalski confirms this behaviour
//-------------------------------------------------

inline offs_t gime_device::get_video_base()
{
	offs_t result;
	uint8_t ff9d_mask, ff9e_mask;

	if (m_legacy_video)
	{
		/* legacy video gets the base address from the SAM addresses, and masks out GIME variables */
		result = display_offset();
		ff9d_mask = 0xe0;
		ff9e_mask = 0x3f;
	}
	else
	{
		/* GIME video ignores the SAM addresses, relying on the GIME variables exclusively */
		result = 0;
		ff9d_mask = 0xff;
		ff9e_mask = 0xff;
	}

	result += (offs_t(m_gime_registers[0x0e] & ff9e_mask) << 3) |
			(offs_t(m_gime_registers[0x0d] & ff9d_mask) << (8 + 3));
	return result;
}



//-------------------------------------------------
//  new_frame
//-------------------------------------------------

void gime_device::new_frame()
{
	/* call inherited function */
	super::new_frame();

	/* latch in legacy video value */
	bool legacy_video_changed = update_value(&m_legacy_video, m_gime_registers[0] & 0x80 ? true : false);

	m_scanline_pitch = 0;
	m_scanline_lines_per_row = 1;
	m_row_advance_pending = false;
	m_row_step = true;
	m_row_requests = 0;
	m_horizontal_offset_latched = false;
	m_horizontal_offset_taken = false;

	// a frame can be shorter than the one before, see end_scanline
	for (int y = m_scanlines_recorded; y < m_previous_scanlines_recorded; y++)
	{
		for (int x = 0; x < SCREEN_WIDTH; x++)
			update_value(&m_scanlines[y].m_border[x], uint8_t(0));
		update_value(&m_scanlines[y].m_line_in_row, uint8_t(~0));
	}
	m_previous_scanlines_recorded = m_scanlines_recorded;
	m_scanlines_recorded = 0;

	/* latch in the vertical scroll position */
	m_line_in_row = m_gime_registers[0x00] & 0x80 ? 0 : m_gime_registers[0x0c] & 0x0f;
	if (m_line_in_row >= get_lines_per_row())
		m_line_in_row = 0;

	/* update the geometry, as appropriate */
	update_field_length();
	if (legacy_video_changed)
		update_geometry();

	// fit the screen to the field
	if (!m_pal && screen().height() != GIME_FIELD_LINES_60HZ + m_extra_scanlines)
	{
		const int lines = GIME_FIELD_LINES_60HZ + m_extra_scanlines;
		screen().configure(912, lines, rectangle(0, SCREEN_WIDTH - 1, 1, 239 + m_extra_scanlines), clocks_to_attotime(lines * 228 * 8));
		set_video_changed();
	}
}



//-------------------------------------------------
//  horizontal_sync_changed
//-------------------------------------------------

TIMER_CALLBACK_MEMBER(gime_device::horizontal_sync_changed)
{
	// Defer row advancement until the next body line is captured, so its
	// lines-per-row setting applies before fetching that line's data.
	if (param)
	{
		m_row_advance_pending = (m_scanline_pitch != 0);
		if (m_row_advance_pending && !m_legacy_video)
			m_line_in_row = (m_line_in_row + 1) & 0x0f;
		m_horizontal_offset_latched = false;
		m_horizontal_offset_taken = false;
		m_palette_access_count = 0;
		m_resolution_change_count = 0;
		m_picture_open = m_picture_tracker.m_open;
		m_picture_tracker = picture_tracker(m_picture_open);
		m_picture_start = m_picture_open ? 0 : SCREEN_WIDTH;
		m_picture_end = SCREEN_WIDTH;
		m_previous_scanline_position = m_scanline_position;
		m_position = GIME_FIRST_POSITION;
		m_scanline_ff98 = m_gime_registers[0x08];
		m_scanline_ff99 = m_gime_registers[0x09];
	}

	// HBORD starts at the end of the active area
	if (param)
	{
		const auto [start, end] = horizontal_active_area();
		m_horizontal_border_timer->adjust(clocks_to_attotime(end));
		adjust_horizontal_sync_off(horizontal_sync_off_time());
	}
}



//-------------------------------------------------
//  change_horizontal_edges - a new width moves the
//  end of the picture, or misses it.  A new dot
//  width moves HBORD and HS falling, see dot_delay.
//-------------------------------------------------

void gime_device::change_horizontal_edges(uint8_t old_ff98, uint8_t old_ff99)
{
	const int old_delay = edge_delay(old_ff98, old_ff99);
	const int delay = edge_delay(m_gime_registers[0x08], m_gime_registers[0x09]);
	const bool width_changed = !m_legacy_video && ((old_ff99 ^ m_gime_registers[0x09]) & 0x04);
	if (!width_changed && delay == old_delay)
		return;

	const int clocks = clocks_since_scanline_start();
	const int end = horizontal_active_area().second;
	const int moved = !width_changed ? 0 : (old_ff99 & 0x04) ? -128 : 128;
	if (clocks < end - delay - moved + old_delay)
	{
		if (!width_changed || clocks < end)
			m_horizontal_border_timer->adjust(clocks_to_attotime(std::max(end - clocks, 0)));
		else
			m_horizontal_border_timer->reset();
	}

	if (delay != old_delay)
	{
		if (hs_r())
		{
			const attotime off = horizontal_sync_off_time(), now = clocks_to_attotime(clocks);
			adjust_horizontal_sync_off(off > now ? off - now : attotime::zero);
		}

		// the slow timer counts HS falling
		if (timer_type() == GIME_TIMER_63USEC && !m_gime_clock_timer->expire().is_never())
		{
			const attotime moved_by = clocks_to_attotime(std::abs(delay - old_delay));
			const attotime remaining = m_gime_clock_timer->remaining();
			m_gime_clock_timer->adjust(delay > old_delay ? remaining + moved_by : remaining > moved_by ? remaining - moved_by : attotime::zero);
		}
	}
}



//-------------------------------------------------
//  picture_tracker::step - advance to a position
//  in the GIME's count of the scanline.  Returns
//  whether the picture is about to start.
//
//  In the side borders, the picture starts at one
//  count for each width, or 32 cycles after it.  It
//  then ends at one count only, so a program that
//  changes the width in time to miss that keeps
//  the picture open through the side borders.
//  John Kowalski (Sock Master) found this trick.
//  The counts are from GIME Twins and gime-die (see
//  CREDITS above), and match real 1986 and 1987
//  GIMEs' captures of Luc Dion's GIMEBRD and
//  GIMEOVR.
//-------------------------------------------------

bool gime_device::picture_tracker::step(int position, bool wide)
{
	const int cycle = position / 8;
	const int phase = position & 7;
	const bool start = !m_open && (cycle & 0x5f) == (wide ? 19 : 27);

	// The 1986 GIME counts a start that a change of width then cuts short.
	// The picture needs the start to last until the next cycle, or on the
	// 1987 GIME, to be there in the middle of the cycle.
	if (GIME_TYPE_1987 ? (phase == 4) : (phase == 0))
		m_delay = (m_delay << 1) | ((GIME_TYPE_1987 ? start : m_starting) ? 1 : 0);
	if (start && !m_starting)
		m_starts++;
	m_starting = start;

	if (position % 8 == 4)
	{
		if (BIT(m_delay, GIME_TYPE_1987 ? 2 : 1))
			m_open = true;
		if (cycle == (wide ? 101 : 93))
			m_open = false;
	}
	return start || (phase == 0 && BIT(m_delay, 0));
}



//-------------------------------------------------
//  end_scanline - returns how far to advance the
//  count of scanlines
//
//  The 1986 GIME counts scanlines by the starts of
//  the picture, so a scanline without one makes the
//  frame longer, and one with two makes it shorter.
//  Luc Dion's GIMEOVR reports this from a real 1986
//  GIME, and that it does not happen on a 1987.
//-------------------------------------------------

int gime_device::end_scanline()
{
	if (m_legacy_video)
	{
		m_picture_tracker = picture_tracker();
		return 1;
	}

	// this scanline was counted as if it had one start, unless it was open
	advance_picture(GIME_FIRST_POSITION + GIME_POSITIONS);
	return GIME_TYPE_1987 ? 1 : ((m_picture_tracker.m_open ? 0 : 1) + m_picture_tracker.m_starts - (m_picture_open ? 0 : 1));
}



//-------------------------------------------------
//  scanline_position - where we are in the GIME's
//  count of the scanline
//-------------------------------------------------

int gime_device::scanline_position(int delay) const
{
	return clocks_since_scanline_start() / 2 - GIME_ACTIVE_VIDEO_CLOCK * 4 + GIME_NARROW_VIDEO_POSITION + delay;
}



//-------------------------------------------------
//  advance_picture - follow the starts and ends of
//  the picture, and the row address, up to a
//  position in the scanline
//-------------------------------------------------

void gime_device::advance_picture(int position)
{
	if (m_legacy_video)
		return;

	const bool wide = m_gime_registers[0x09] & 0x04;
	position = std::min(position, GIME_FIRST_POSITION + GIME_POSITIONS);
	if (position <= m_position)
		return;

	for ( ; m_position < position; m_position++)
	{
		// nothing happens in the other cycles
		const int cycle = m_position / 8;
		if (!((cycle >= 16 && cycle <= 21) || (cycle >= 27 && cycle <= 29) || (cycle >= 51 && cycle <= 53)
			|| (cycle >= 59 && cycle <= 61) || cycle == 93 || cycle == 101 || (cycle >= 112 && cycle <= 114)))
		{
			m_position |= 7;
			continue;
		}

		const bool was_open = m_picture_tracker.m_open;
		const int starts = m_picture_tracker.m_starts;
		m_picture_tracker.step(m_position, wide);
		if (m_picture_tracker.m_open != was_open)
			(was_open ? m_picture_end : m_picture_start) = std::clamp(m_position - GIME_BORDER_POSITION, 0, int(SCREEN_WIDTH));
		if (m_picture_tracker.m_open && !was_open)
			m_scanline_position = m_video_position;

		if (GIME_TYPE_1987 ? (m_position == GIME_ROW_POSITION) : (m_picture_tracker.m_starts != starts))
			start_row();
		if (!GIME_TYPE_1987 && m_position == GIME_ROW_REQUEST_POSITION + dot_delay(m_gime_registers[0x08], m_gime_registers[0x09]))
		{
			m_row_step = false;
			settle_row_address(row_requests(m_gime_registers[0x09]));
		}
	}
	m_position = position;
}



//-------------------------------------------------
//  horizontal_active_area - start and end of the
//  active area as HBORD sees it, in master clocks
//  from the scanline boundary
//-------------------------------------------------

std::pair<int, int> gime_device::horizontal_active_area() const
{
	// Luc Dion measured HBORD starting 95 CPU cycles after HS falls on the
	// 1986 GIME, or 8 later in 40-column modes, and lasting until the active
	// area of the next line, on border lines too.  Unlike the picture, it
	// does not move between legacy and native video.
	const bool wide = !m_legacy_video && (m_gime_registers[0x09] & 0x04);
	const int start = GIME_HBORD_ACTIVE_VIDEO_CLOCK - (wide ? 16 : 0);
	const int length = wide ? GIME_WIDE_ACTIVE_VIDEO_CLOCKS : GIME_ACTIVE_VIDEO_CLOCKS;
	const int delay = GIME_HBORD_DELAY_CLOCKS + edge_delay(m_gime_registers[0x08], m_gime_registers[0x09]);
	return std::make_pair(start * 8 + delay, (start + length) * 8 + delay);
}



//-------------------------------------------------
//  clocks_since_scanline_start - rounded to the
//  nearest master clock
//-------------------------------------------------

int gime_device::clocks_since_scanline_start() const
{
	const attotime since = machine().time() - scanline_start_time();
	return int(attotime_to_clocks(since + clocks_to_attotime(1) / 2));
}



//-------------------------------------------------
//  slow_cycle_can_start - slow CPU cycles start
//  on every second fast cycle, always the same
//  ones in each scanline.  Luc Dion's GIMESCAN
//  tells them apart, by when a read of the PIA
//  loses field sync.
//-------------------------------------------------

bool gime_device::slow_cycle_can_start() const
{
	return (clocks_since_scanline_start() / GIME_FAST_CYCLE_CLOCKS) & 1;
}



//-------------------------------------------------
//  late_interrupts - whether the last interrupts
//  came too late for a read now, as a mask
//-------------------------------------------------

uint8_t gime_device::late_interrupts() const
{
	return (machine().time() - m_interrupt_time < clocks_to_attotime(GIME_INTERRUPT_READ_CLOCKS)) ? 0xff : 0x00;
}



//-------------------------------------------------
//  active_interrupt_sources
//-------------------------------------------------

uint8_t gime_device::active_interrupt_sources() const
{
	// HBORD changes twice a line, so rather than being tracked it is worked
	// out here
	const auto [start, end] = horizontal_active_area();
	const int clocks = clocks_since_scanline_start();
	const bool hbord = clocks - GIME_HBORD_ENABLE_CLOCKS < start || clocks >= end;
	return m_interrupt_value | (hbord ? INTERRUPT_HBORD : 0);
}



//-------------------------------------------------
//  horizontal_border_interrupt
//-------------------------------------------------

TIMER_CALLBACK_MEMBER(gime_device::horizontal_border_interrupt)
{
	set_interrupt_value(INTERRUPT_HBORD, true);
	set_interrupt_value(INTERRUPT_HBORD, false);
}



//-------------------------------------------------
//  enter_body
//-------------------------------------------------

void gime_device::enter_body()
{
	// VBORD is active outside the active area
	m_vertical_border_timer->adjust(field_sync_delay(), 0);
}



//-------------------------------------------------
//  field_sync_changed
//-------------------------------------------------

void gime_device::field_sync_changed(bool line)
{
	super::field_sync_changed(line);

	// The 1987 GIME latches the start address four lines after field sync
	// falls, in every mode.  Luc Dion measured this, and his GIMETORT shows a
	// different page on each GIME because of it.
	if (GIME_TYPE_1987 && !line)
		m_start_address_timer->adjust(clocks_to_attotime(4 * 228 * 4 * 2));
}



//-------------------------------------------------
//  take_start_address
//-------------------------------------------------

TIMER_CALLBACK_MEMBER(gime_device::take_start_address)
{
	m_video_position = get_video_base();
	m_scanline_pitch = 0;
	m_row_advance_pending = false;
}



//-------------------------------------------------
//  enter_bottom_border
//-------------------------------------------------

void gime_device::enter_bottom_border()
{
	m_vertical_border_timer->adjust(field_sync_delay(), 1);

	// the row address stays put until the next picture
	m_scanline_pitch = 0;
}


//-------------------------------------------------
//  field_sync_delay
//-------------------------------------------------

attotime gime_device::field_sync_delay()
{
	// Field sync and VBORD share a horizontal timing point on GIME.
	// VBORD occurs near the left border, after HS rises, rather than at
	// the scanline boundary.  The 1986 GIME offset from HS falling is
	// 161/225 pixel clocks in 40/32-column modes; the 1987 GIME's is 137 in
	// both.  Both are two more at high resolution.
	const bool wide = !m_legacy_video && (m_gime_registers[0x09] & 0x04);
	const bool high_resolution = !m_legacy_video && (m_gime_registers[0x09] & 0x10);
	const int pixel_clocks = (GIME_TYPE_1987 ? 137 : wide ? 161 : 225) + (high_resolution ? 2 : 0);
	return clocks_to_attotime((pixel_clocks - GIME_HSYNC_LOW_PIXEL_CLOCKS) * 2);
}



//-------------------------------------------------
//  horizontal_sync_off_time - the PIA sees HS
//  fall this long after the scanline boundary
//  that precedes it
//-------------------------------------------------

attotime gime_device::horizontal_sync_off_time()
{
	return clocks_to_attotime((228 * 4 - GIME_HSYNC_LOW_PIXEL_CLOCKS + GIME_HSYNC_DELAY_PIXEL_CLOCKS) * 2 + edge_delay(m_gime_registers[0x08], m_gime_registers[0x09]));
}


TIMER_CALLBACK_MEMBER(gime_device::vertical_border_interrupt)
{
	// The 1986 GIME latches the start address as the top border ends, not at
	// the start of the frame.  Luc Dion's GIMETST1 points $FF9D at other
	// memory through vertical blanking and most of the top border and restores
	// it a few lines before the picture.
	if (!GIME_TYPE_1987 && !param)
		m_video_position = get_video_base();

	set_interrupt_value(INTERRUPT_VBORD, param != 0);
}



//-------------------------------------------------
//  update_border
//-------------------------------------------------

void gime_device::update_border(uint16_t physical_scanline, int32_t start_clock, int32_t end_clock)
{
	uint8_t border;
	if (m_legacy_video)
	{
		/* legacy video */
		if (m_ff22_value & MODE_AG)
		{
			// graphics, green or white
			border = (~m_ff22_value & MODE_CSS) ? 0x12 : 0x3f;
		}
		else if ((m_ff22_value & MODE_GM2) && !(m_ff22_value & MODE_GM1))
		{
			// text, green or orange
			border = (~m_ff22_value & MODE_CSS) ? 0x12 : 0x26;
		}
		else
		{
			// text, black
			border = 0x00;
		}
	}
	else
	{
		/* get the border value from $FF9A */
		border = m_gime_registers[0x0a] & 0x3f;
	}
	const int active_clock = GIME_ACTIVE_VIDEO_CLOCK;
	const int left_pixel = NARROW_BORDER + (m_legacy_video ? 0 : GIME_COLOR_CHANGE_DELAY);
	const int first_pixel = std::clamp((start_clock - active_clock) * 4 + left_pixel, 0, SCREEN_WIDTH);
	const int last_pixel = std::clamp((end_clock - active_clock) * 4 + left_pixel, 0, SCREEN_WIDTH);
	for (int x = first_pixel; x < last_pixel; x++)
	{
		update_value(&m_scanlines[physical_scanline].m_border[x], border);
		if (x >= NARROW_BORDER && x < NARROW_BORDER + 512)
			update_value(&m_scanlines[physical_scanline].m_css[x - NARROW_BORDER], uint8_t(m_ff22_value & MODE_CSS));
	}
}



//-------------------------------------------------
//  record_border_scanline
//-------------------------------------------------

void gime_device::record_border_scanline(uint16_t physical_scanline)
{
	record_partial_border_scanline(physical_scanline, 0, 228);
}

void gime_device::record_partial_border_scanline(uint16_t physical_scanline, int32_t start_clock, int32_t end_clock)
{
	physical_scanline = std::min<uint16_t>(physical_scanline, std::size(m_scanlines) - 1);
	m_scanlines_recorded = std::max<uint16_t>(m_scanlines_recorded, physical_scanline + 1);
	update_border(physical_scanline, start_clock, end_clock);
	update_value(&m_scanlines[physical_scanline].m_line_in_row, uint8_t(~0));
}



//-------------------------------------------------
//  get_lines_per_row
//-------------------------------------------------

inline uint16_t gime_device::get_lines_per_row()
{
	uint16_t lines_per_row;
	if (m_legacy_video)
	{
		if (m_ff22_value & MODE_AG)
		{
			static const int gime_legacy_lines_per_row_graphic[8] =
			{
				3, 3, 3, 2, 2, 1, 1, 1
			};

			int i = m_sam_state & (SAM_STATE_V0|SAM_STATE_V1|SAM_STATE_V2);
			lines_per_row = gime_legacy_lines_per_row_graphic[i];
		}
		else
		{
			// http://cocogamedev.mxf.yuku.com/topic/4299238#.VyC6ozArI-U
			static const int ff9c_lines_per_row_alpha[16] =
			{
				11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 4, 3, 2, 1, 12
			};

			int i = m_gime_registers[0x0c] & 0x0f;
			lines_per_row = ff9c_lines_per_row_alpha[i];
		}
	}
	else
	{
		switch(m_gime_registers[0x08] & 0x07)
		{
			case 0x00:
			case 0x01:
				lines_per_row = 1;
				break;
			case 0x02:
				lines_per_row = 2;
				break;
			case 0x03:
				lines_per_row = 8;
				break;
			case 0x04:
				lines_per_row = 9;
				break;
			case 0x05:
				lines_per_row = 10;
				break;
			case 0x06:
				lines_per_row = 11;
				break;
			case 0x07:
				lines_per_row = 0xffff;
				break;
		}
	}
	return lines_per_row;
}



//-------------------------------------------------
//  native_row_pitch - bytes per row in the native
//  video mode, without the virtual screen
//-------------------------------------------------

uint32_t gime_device::native_row_pitch(uint8_t ff99) const
{
	const uint32_t scale = (ff99 & 0x04) ? 5 : 4;
	if (m_gime_registers[0x08] & 0x80)
		return ((ff99 & 0x1c) == 0x04) ? 16 : (4 << ((ff99 >> 3) & 0x03)) * scale;
	return ((ff99 & 0x10) ? 16 : 8) * scale * ((ff99 & 0x01) ? 2 : 1);
}



//-------------------------------------------------
//  dot_delay - wider dots come out later, and so
//  does HS.  This is in screen pixels, from when it
//  happens with dots of two pixels.
//-------------------------------------------------

int gime_device::dot_delay(uint8_t ff98, uint8_t ff99)
{
	int dot_shift;
	if (ff98 & 0x80)
	{
		const int row_size = BIT(ff99, 3, 2), depth = BIT(ff99, 0, 2);
		// asking for more than 640 dots gives the widest ones, and color depth
		// 3 counts as 2
		dot_shift = (row_size == 3 && depth == 0) ? 3 : std::min(2 - row_size + std::min<int>(depth, 2), 3);
	}
	else
		dot_shift = 1 - BIT(ff99, 4);
	return (2 << dot_shift) - 4;
}



//-------------------------------------------------
//  edge_delay - how much later the CPU sees HBORD
//  and HS falling because of the width of the dots,
//  in master clocks
//-------------------------------------------------

int gime_device::edge_delay(uint8_t ff98, uint8_t ff99) const
{
	return m_legacy_video ? 0 : dot_delay(ff98, ff99) * 2;
}



//-------------------------------------------------
//  row_requests - which bits of the row address
//  change to get to the next row
//
//  Each GIME adds one kind of row wrongly, at the
//  addresses where it would carry into bit 8.  This
//  and the functions below follow Luc Dion's GIME
//  Twins and the gime-die project (see CREDITS).
//-------------------------------------------------

uint32_t gime_device::row_requests(uint8_t ff99) const
{
	if (m_gime_registers[0x0f] & 0x80)
		return 0x100;

	const uint32_t pitch = native_row_pitch(ff99);
	uint32_t requests = (m_video_position ^ (m_video_position + pitch)) & 0x1f8;
	if (pitch == (GIME_TYPE_1987 ? 32 : 40) && (m_video_position & 0xf8) == 0xd8)
		requests ^= 0x100;
	return requests;
}



//-------------------------------------------------
//  toggle_row_address - bits 9 and up count when
//  bit 8 falls
//-------------------------------------------------

void gime_device::toggle_row_address(uint32_t bits)
{
	const bool carry = m_video_position & bits & 0x100;
	m_video_position = ((m_video_position ^ bits) + (carry ? 0x200 : 0)) & 0x7ffff;
}



//-------------------------------------------------
//  settle_row_address - on the 1986 GIME, a bit of
//  the row address changes when its request goes
//  away.  That is normally all of them as the
//  picture starts, but changing the row length can
//  take one away early.  The address that results
//  can then change the requests again.
//-------------------------------------------------

void gime_device::settle_row_address(uint32_t requests)
{
	const uint32_t bits = m_row_requests & ~requests;
	m_row_requests = requests;
	toggle_row_address(bits);
}



//-------------------------------------------------
//  change_row_requests - a write has changed the
//  length of the rows
//-------------------------------------------------

void gime_device::change_row_requests(uint8_t old_ff99)
{
	if (GIME_TYPE_1987 || m_legacy_video || m_row_step)
		return;

	const auto settle = [this] (uint8_t ff99)
	{
		for (int i = 0; i < 9; i++)
		{
			const uint32_t requests = row_requests(ff99);
			const bool done = !(m_row_requests & ~requests);
			settle_row_address(requests);
			if (done)
				break;
		}
	};

	// Bit 2 of $FF99 acts before bits 3 and 4.  Going from 80 to 40 bytes
	// passes through the shortest rows, and then through none.
	const uint8_t new_ff99 = m_gime_registers[0x09];
	settle((old_ff99 & ~0x04) | (new_ff99 & 0x04));
	if ((old_ff99 & 0x18) == 0x10 && (new_ff99 & 0x18) == 0x08)
	{
		settle(new_ff99 & ~0x18);
		settle_row_address(0);
	}
	settle(new_ff99);
}



//-------------------------------------------------
//  at_end_of_row - the GIME ends a row when the
//  four bit line counter has all bits of the
//  height set, using the height in effect at the
//  start of the line.  When the height gets
//  smaller within a row, the counter can miss the
//  end and run on, as ROWTEST shows on a real 1986
//  GIME.  Height code 0 has no bits to match, so
//  it always ends the row.
//-------------------------------------------------

bool gime_device::at_end_of_row()
{
	const uint16_t lines_per_row = get_lines_per_row();
	return (m_gime_registers[0x08] & 0x07) == 0x00 || (m_line_in_row & lines_per_row) == lines_per_row;
}



//-------------------------------------------------
//  start_row - move to the next row if this one has
//  ended.  The first scanline of the picture shows
//  the first row, whatever the line counter is.
//-------------------------------------------------

void gime_device::start_row()
{
	const bool end_of_row = at_end_of_row();
	if (GIME_TYPE_1987)
	{
		if (m_row_advance_pending && end_of_row)
			toggle_row_address(row_requests(m_gime_registers[0x09]));
	}
	else
	{
		if (!m_row_advance_pending)
			m_row_requests = 0;
		m_row_step = end_of_row;
		settle_row_address(end_of_row ? 0 : row_requests(m_gime_registers[0x09]));
	}
	if (m_row_advance_pending && end_of_row)
		m_line_in_row = 0;
}



//-------------------------------------------------
//  legacy_row_scale - how many times as long bit 4
//  of $FF99 makes a row in the legacy modes
//-------------------------------------------------

uint32_t gime_device::legacy_row_scale() const
{
	return (m_ff22_value & MODE_AG) ? 4 : 2;
}



//-------------------------------------------------
//  record_scanline_res
//-------------------------------------------------

template<uint8_t xres, gime_device::get_data_func get_data, bool record_mode>
inline uint32_t gime_device::record_scanline_res(int scanline, int32_t start_clock, int32_t end_clock)
{
	int column;
	/* capture 512K memory bank per scan line */
	uint32_t bank_512k = (m_gime_registers[0x0b] & 0x0f) * 0x80000;
	uint32_t base_offset = m_legacy_video ? 0 : (m_horizontal_offset & 0x7f) * 2;
	uint32_t offset = 0;

	// Wide modes add sixteen VDG clocks at each side of the active area.
	const bool wide = !m_legacy_video && (m_scanlines[scanline].m_ff99_value & 0x04);
	const int active_clock = GIME_ACTIVE_VIDEO_CLOCK - (wide ? 16 : 0);
	const int active_clocks = wide ? 160 : 128;
	const int first_column = std::clamp((start_clock - active_clock) * xres / active_clocks, 0, int(xres));
	const int last_column = std::clamp((end_clock - active_clock) * xres / active_clocks, 0, int(xres));

	/* main loop */
	for (column = 0; column < xres; column++)
	{
		/* input data */
		uint8_t data, mode;
		offset += ((*this).*(get_data))((m_video_position + ((base_offset + offset) & 0xff)) | bank_512k, &data, &mode);

		if (column < first_column || column >= last_column)
			continue;

		/* and record the pertinent values */
		if (record_mode)
			update_value(&m_scanlines[scanline].m_mode[column], mode);
		update_value(&m_scanlines[scanline].m_data[column], data);
	}

	return offset;
}



//-------------------------------------------------
//  get_data_mc6847 - used for retrieving data/mode
//  in legacy video modes
//-------------------------------------------------

uint32_t gime_device::get_data_mc6847(uint32_t video_position, uint8_t *data, uint8_t *mode)
{
	*data = *memory_pointer(video_position);
	*mode = (m_ff22_value & (MODE_AG|MODE_GM2|MODE_GM1|MODE_GM0|MODE_CSS))
		| ((*data & 0x80) == 0x80 ? MODE_AS : 0)
		| ((*data & 0xc0) == 0x40 ? MODE_INV : 0);

	// postprocess the mode to remove unnecessary flags
	*mode = mc6847_friend_device::simplify_mode(*data, *mode);
	return 1;
}



//-------------------------------------------------
//  get_data_without_attributes - used for
//  retrieving data/mode in GIME graphics or GIME
//  text modes without attributes
//-------------------------------------------------

uint32_t gime_device::get_data_without_attributes(uint32_t video_position, uint8_t *data, uint8_t *mode)
{
	*data = *memory_pointer(video_position);
	*mode = NO_ATTRIBUTE;
	return 1;
}



//-------------------------------------------------
//  get_data_with_attributes - used for retrieving
//  data/mode in GIME text modes with attributes
//-------------------------------------------------

uint32_t gime_device::get_data_with_attributes(uint32_t video_position, uint8_t *data, uint8_t *mode)
{
	*data = *memory_pointer(video_position + 0);
	*mode = *memory_pointer(video_position + 1);

	/* is the blink attribute specified? */
	if (UNEXPECTED(*mode & 0x80))
	{
		/* if so - and we're blinking - then clear the character */
		if (m_is_blinking)
		{
			*data = 0x20;
			*mode &= ~0x40;
		}

		/* clear the blink bit */
		*mode &= ~0x80;
	}
	return 2;
}



//-------------------------------------------------
//  record_body_scanline
//-------------------------------------------------

void gime_device::record_full_body_scanline(uint16_t physical_scanline, uint16_t logical_scanline)
{
	record_body_scanline(physical_scanline, logical_scanline, 0, 228);
}

void gime_device::record_body_scanline(uint16_t physical_scanline, uint16_t logical_scanline, int32_t start_clock, int32_t end_clock)
{
	physical_scanline = std::min<uint16_t>(physical_scanline, std::size(m_scanlines) - 1);
	m_scanlines_recorded = std::max<uint16_t>(m_scanlines_recorded, physical_scanline + 1);
	if (end_clock >= 228)
		record_palette(physical_scanline);
	advance_picture(GIME_FIRST_POSITION + end_clock * 4);

	// Native fetch and decode formats are stored per scanline.  Keep later
	// partial captures in that same format rather than reinterpreting bytes
	// already fetched before a trailing graphics/text or resolution change.
	const uint8_t ff98 = m_horizontal_offset_latched ? m_scanlines[physical_scanline].m_ff98_value : m_gime_registers[0x08];
	const uint8_t ff99 = m_horizontal_offset_latched ? m_scanlines[physical_scanline].m_ff99_value : m_gime_registers[0x09];
	const bool wide = !m_legacy_video && (ff99 & 0x04);
	const int active_clock = GIME_ACTIVE_VIDEO_CLOCK - (wide ? 16 : 0);
	const int active_end_clock = active_clock + (wide ? 160 : 128);
	// A blanking-only flush must not replace the completed line's mode,
	// height or pitch with the settings intended for the following line.
	if (end_clock <= active_clock || start_clock >= active_end_clock)
	{
		// The GIME takes the horizontal offset shortly before active video
		if (!m_horizontal_offset_taken && end_clock > active_clock - GIME_HORIZONTAL_OFFSET_LEAD_CLOCKS)
		{
			m_horizontal_offset = m_gime_registers[0x0f];
			m_horizontal_offset_taken = true;
		}
		update_border(physical_scanline, start_clock, end_clock);
		if (end_clock >= 228 && picture_changed(physical_scanline))
			record_changed_picture(physical_scanline);
		return;
	}

	// Keep the same horizontal offset for all partial captures.
	const bool first_capture = !m_horizontal_offset_latched;
	if (first_capture)
	{
		if (!m_horizontal_offset_taken)
			m_horizontal_offset = m_gime_registers[0x0f];
		m_horizontal_offset_taken = true;
		m_horizontal_offset_latched = true;
		update_value(&m_scanlines[physical_scanline].m_resolution_changed, uint8_t(0));
	}

	// Advance once per scanline when the row height expires.
	// Infinite-height mode suppresses advancement.  Native modes do this in
	// start_row.
	if (m_legacy_video && m_row_advance_pending)
	{
		m_line_in_row = (m_line_in_row + 1) & 0x0f;
		if (m_line_in_row >= std::min(m_scanline_lines_per_row, get_lines_per_row()))
		{
			m_line_in_row = 0;
			// bit 4 of $FF99 counts as it is now, not as it was for the row
			m_video_position += m_scanline_pitch * (BIT(ff99, 4) ? legacy_row_scale() : 1);
		}
		m_row_advance_pending = false;
	}
	if (first_capture)
	{
		if (m_picture_open)
			m_scanline_position = m_video_position;
		m_recorded_from_start = start_clock <= active_clock;
	}

	/* update the border first */
	update_border(physical_scanline, start_clock, end_clock);

	/* set the line in row */
	update_value(&m_scanlines[physical_scanline].m_line_in_row, m_line_in_row);

	uint32_t pitch = 0;
	if (m_legacy_video)
	{
		/* legacy video */
		update_value(&m_scanlines[physical_scanline].m_ff22_value, m_ff22_value);
		update_value(&m_scanlines[physical_scanline].m_ff99_value, ff99);

		const bool narrow = BIT(ff99, 4);
		switch(m_ff22_value & (MODE_AG|MODE_GM2|MODE_GM1|MODE_GM0))
		{
			case MODE_AG:
			case MODE_AG|MODE_GM0:
			case MODE_AG|MODE_GM1|MODE_GM0:
			case MODE_AG|MODE_GM2|MODE_GM0:
			case MODE_AG|MODE_GM1:
			case MODE_AG|MODE_GM2:
			case MODE_AG|MODE_GM2|MODE_GM1:
			case MODE_AG|MODE_GM2|MODE_GM1|MODE_GM0:
				if (narrow && (m_sam_state & SAM_STATE_V0))
					pitch = record_scanline_res<64, &gime_device::get_data_mc6847, true>(physical_scanline, start_clock, end_clock);
				else if (narrow)
					pitch = record_scanline_res<128, &gime_device::get_data_mc6847, true>(physical_scanline, start_clock, end_clock);
				else if (m_sam_state & SAM_STATE_V0)
					pitch = record_scanline_res<16, &gime_device::get_data_mc6847, true>(physical_scanline, start_clock, end_clock);
				else
					pitch = record_scanline_res<32, &gime_device::get_data_mc6847, true>(physical_scanline, start_clock, end_clock);

				break;

			case 0:
			case MODE_GM0:
			case MODE_GM1:
			case MODE_GM1|MODE_GM0:
			case MODE_GM2:
			case MODE_GM2|MODE_GM0:
			case MODE_GM2|MODE_GM1:
			case MODE_GM2|MODE_GM1|MODE_GM0:
				if (narrow)
					pitch = record_scanline_res<64, &gime_device::get_data_mc6847, true>(physical_scanline, start_clock, end_clock);
				else
					pitch = record_scanline_res<32, &gime_device::get_data_mc6847, true>(physical_scanline, start_clock, end_clock);
				break;

			default:
				/* should not get here */
				fatalerror("Should not get here\n");
		}
		if (narrow)
			pitch /= legacy_row_scale();
	}
	else
	{
		/* CoCo 3 video */
		update_value(&m_scanlines[physical_scanline].m_ff98_value, ff98);
		update_value(&m_scanlines[physical_scanline].m_ff99_value, ff99);

		/* is this graphics or text? */
		if (ff98 & 0x80)
		{
			/* graphics */
			switch(ff99 & 0x1c)
			{
				case 0x00:  pitch = record_scanline_res< 16, &gime_device::get_data_without_attributes, false>(physical_scanline, start_clock, end_clock); break;
				case 0x04:  pitch = record_scanline_res< 20, &gime_device::get_data_without_attributes, false>(physical_scanline, start_clock, end_clock); break;
				case 0x08:  pitch = record_scanline_res< 32, &gime_device::get_data_without_attributes, false>(physical_scanline, start_clock, end_clock); break;
				case 0x0c:  pitch = record_scanline_res< 40, &gime_device::get_data_without_attributes, false>(physical_scanline, start_clock, end_clock); break;
				case 0x10:  pitch = record_scanline_res< 64, &gime_device::get_data_without_attributes, false>(physical_scanline, start_clock, end_clock); break;
				case 0x14:  pitch = record_scanline_res< 80, &gime_device::get_data_without_attributes, false>(physical_scanline, start_clock, end_clock); break;
				case 0x18:  pitch = record_scanline_res<128, &gime_device::get_data_without_attributes, false>(physical_scanline, start_clock, end_clock); break;
				case 0x1c:  pitch = record_scanline_res<160, &gime_device::get_data_without_attributes, false>(physical_scanline, start_clock, end_clock); break;
				default:
					fatalerror("Should not get here\n");
			}

			// Luc Dion found that 20 byte rows start only 16 bytes apart
			if ((ff99 & 0x1c) == 0x04)
				pitch = 16;
		}
		else
		{
			/* text */
			switch(ff99 & 0x15)
			{
				case 0x00:  pitch = record_scanline_res< 32, &gime_device::get_data_without_attributes, true>(physical_scanline, start_clock, end_clock);  break;
				case 0x01:  pitch = record_scanline_res< 32, &gime_device::get_data_with_attributes,    true>(physical_scanline, start_clock, end_clock);  break;
				case 0x04:  pitch = record_scanline_res< 40, &gime_device::get_data_without_attributes, true>(physical_scanline, start_clock, end_clock);  break;
				case 0x05:  pitch = record_scanline_res< 40, &gime_device::get_data_with_attributes,    true>(physical_scanline, start_clock, end_clock);  break;
				case 0x10:  pitch = record_scanline_res< 64, &gime_device::get_data_without_attributes, true>(physical_scanline, start_clock, end_clock);  break;
				case 0x11:  pitch = record_scanline_res< 64, &gime_device::get_data_with_attributes,    true>(physical_scanline, start_clock, end_clock);  break;
				case 0x14:  pitch = record_scanline_res< 80, &gime_device::get_data_without_attributes, true>(physical_scanline, start_clock, end_clock);  break;
				case 0x15:  pitch = record_scanline_res< 80, &gime_device::get_data_with_attributes,    true>(physical_scanline, start_clock, end_clock);  break;
				default:
					fatalerror("Should not get here\n");
			}
		}

		/* is the GIME horizontal virtual screen enabled? */
		if (m_horizontal_offset & 0x80)
		{
			pitch = 256;
		}
	}

	if (end_clock >= 228 && picture_changed(physical_scanline))
		record_changed_picture(physical_scanline);

	/* sanity checks */
	assert(pitch > 0);

	// A trailing mode change must not replace the pitch or height of the
	// row already fetched.  The next line must consume that row's advance
	// even when its new mode has a greater height (Cloud Kingdoms).
	if (first_capture || m_legacy_video)
	{
		m_scanline_pitch = pitch;
		m_scanline_lines_per_row = get_lines_per_row();
	}
}



//-------------------------------------------------
//  add_resolution_change - note a change made to
//  the video mode or resolution registers
//-------------------------------------------------

void gime_device::add_resolution_change(int delay)
{
	if (m_legacy_video || m_resolution_change_count >= MAX_RESOLUTION_CHANGES)
		return;

	resolution_change &change = m_resolution_changes[m_resolution_change_count++];
	change.m_position = scanline_position(delay);
	change.m_ff98_value = m_gime_registers[0x08];
	change.m_ff99_value = m_gime_registers[0x09];
	change.m_video_position = m_video_position;
}



//-------------------------------------------------
//  picture_changed - does this native scanline
//  need its picture worked out pixel by pixel?
//-------------------------------------------------

bool gime_device::picture_changed(uint16_t physical_scanline) const
{
	if (m_legacy_video)
		return false;

	uint8_t ff98 = m_scanline_ff98, ff99 = m_scanline_ff99;
	bool changed = false;
	for (int i = 0; i < m_resolution_change_count; i++)
	{
		const resolution_change &change = m_resolution_changes[i];
		const int x = change.m_position - GIME_PIXEL_POSITION;
		if (((change.m_ff98_value ^ ff98) & 0x80) || ((change.m_ff99_value ^ ff99) & 0x1b))
			changed = changed || (x >= m_picture_start && x < m_picture_end);
		ff98 = change.m_ff98_value;
		ff99 = change.m_ff99_value;
	}

	// the bytes already recorded are for this width
	const int border = (m_scanlines[physical_scanline].m_ff99_value & 0x04) ? WIDE_BORDER : NARROW_BORDER;
	return changed || m_picture_open || !m_recorded_from_start || m_picture_start != border || m_picture_end != SCREEN_WIDTH - border;
}



//-------------------------------------------------
//  record_changed_picture - work out the pixels
//  of a native scanline whose mode or resolution
//  changed within the picture, or whose picture
//  does not start and end where it should
//
//  The GIME reads two bytes every eight pixels (at
//  640 across), and the resolution decides which
//  of them it keeps, when it moves to the next two,
//  when it starts to shift a byte out, and how
//  long each dot lasts.  A change affects each of
//  these from then on, so the picture near it can
//  repeat, skip or mix data.  This timing follows
//  Luc Dion's GIME Twins (see CREDITS above); it
//  matches real 1986 and 1987 GIMEs' captures of
//  his GIMETORT, and of ROWTEST.
//-------------------------------------------------

void gime_device::record_changed_picture(uint16_t physical_scanline)
{
	scanline_record &scanline = m_scanlines[physical_scanline];

	// Indexed by the bytes read per row:  16/20, 32/40, 64/80 and 128/160.
	// Each pattern is for the number of the eight pixel cell.
	struct cell_pattern { uint8_t m_mask, m_value; };
	static constexpr cell_pattern keep_first[4]  = { { 7, 4 }, { 3, 0 }, { 1, 0 }, { 0, 0 } };
	static constexpr cell_pattern keep_second[4] = { { 7, 1 }, { 3, 3 }, { 1, 0 }, { 0, 0 } };
	static constexpr cell_pattern shift_load[4]  = { { 3, 1 }, { 1, 1 }, { 0, 0 }, { 0, 0 } };
	const auto matches = [] (const cell_pattern &pattern, int cell) { return (cell & pattern.m_mask) == pattern.m_value; };

	const uint32_t bank_512k = (m_gime_registers[0x0b] & 0x0f) * 0x80000;
	const uint32_t base_offset = (m_horizontal_offset & 0x7f) * 2;

	// use the graphics bytes already recorded where there are some
	const bool wide = scanline.m_ff99_value & 0x04;
	const bool normal_start = m_recorded_from_start && m_picture_start == (wide ? WIDE_BORDER : NARROW_BORDER);
	const int recorded_bytes = (normal_start && (scanline.m_ff98_value & 0x80)) ? (4 << BIT(scanline.m_ff99_value, 3, 2)) * (wide ? 5 : 4) : 0;
	uint32_t row_position = m_scanline_position;
	const auto fetch = [&] (int offset) -> uint8_t
	{
		return (offset < recorded_bytes) ? scanline.m_data[offset] : *memory_pointer((row_position + ((base_offset + offset) & 0xff)) | bank_512k);
	};

	bool graphics = false, attributes = false;
	int row_size = 0, load_rate = 0, depth = 0, dot_shift = 0, underline = -1;
	uint8_t current_ff99 = 0;
	const auto set_resolution = [&] (uint8_t ff98, uint8_t ff99)
	{
		current_ff99 = ff99;
		graphics = ff98 & 0x80;
		attributes = !graphics && (ff99 & 0x01);
		if (graphics)
		{
			row_size = load_rate = BIT(ff99, 3, 2);
			depth = BIT(ff99, 0, 2);
			if (row_size == 3 && depth == 0)
				depth = 1;
			dot_shift = 2 - row_size + depth;
		}
		else
		{
			load_rate = 1 + BIT(ff99, 4);
			row_size = load_rate + (attributes ? 1 : 0);
			dot_shift = 1 - BIT(ff99, 4);
			underline = underline_line(ff98);
		}
	};
	set_resolution(m_scanline_ff98, m_scanline_ff99);

	// The screen follows HS, so only a difference between the dots of the picture
	// and those before it shows
	const int hsync_delay = dot_delay(m_scanline_ff98, m_scanline_ff99);
	int start_delay = hsync_delay, end_delay = hsync_delay;

	// a byte loads into the shifter with its first dot in the lowest bits, so
	// after a color depth change, what is left of it comes out in another order
	const auto arrange = [&] (uint8_t data) -> uint8_t
	{
		switch (depth)
		{
			case 0:     return bitswap<8>(data, 0, 1, 2, 3, 4, 5, 6, 7);
			case 1:     return bitswap<8>(data, 1, 0, 3, 2, 5, 4, 7, 6);
			default:    return bitswap<8>(data, 3, 2, 1, 0, 7, 6, 5, 4);
		}
	};

	// the GIME fetches the picture, and otherwise refreshes memory
	const auto is_fetching = [] (int position)
	{
		return position >= 16 * 8 + (GIME_TYPE_1987 ? 8 : 4) && position < 109 * 8 + (GIME_TYPE_1987 ? 8 : 4);
	};

	const int refresh_line = scanline_count() + GIME_FIRST_SCANLINE;

	uint8_t word = m_fetch_word;
	bool advance = true;
	uint8_t fetched[2] = { 0, 0 };
	uint8_t held = 0;               // graphics, or the attributes of text
	uint8_t held_character = 0;     // text, or the first byte of each two in the largest rows
	uint8_t shifter = 0, text_shifter = 0, attribute = 0;
	uint8_t next_color = 0, color = 0;

	// move to the next two bytes when the clock for the row size rises
	const auto clock_word = [&] (int size, int cell, int phase)
	{
		// outside the picture and side borders, this runs at its full rate
		bool new_advance;
		switch ((cell * 8 + phase >= GIME_FETCH_RATE_START && cell * 8 + phase < GIME_FETCH_RATE_END) ? size : 3)
		{
			case 0:     new_advance = BIT(cell, 2);     break;
			case 1:     new_advance = !BIT(cell, 1);    break;
			case 2:     new_advance = !BIT(cell, 0);    break;
			default:    new_advance = phase < 4;        break;
		}
		if (new_advance && !advance)
			word = (word + 1) & 0x7f;
		advance = new_advance;
	};

	int change = 0;
	picture_tracker tracker(m_picture_open);
	for (int position = GIME_FIRST_POSITION; position < GIME_FIRST_POSITION + GIME_POSITIONS; position++)
	{
		const int cell = position / 8;
		const int phase = position & 7;

		while (change < m_resolution_change_count && m_resolution_changes[change].m_position <= position)
		{
			// The row size of text depends on two bits of $FF99.  When one
			// clears as the other sets, both are clear for a moment, which
			// selects the smaller sizes and can clock the address once more.
			// ROWTEST shows this on real 1986 and 1987 GIMEs.
			const resolution_change &next = m_resolution_changes[change++];
			const bool was_graphics = graphics;
			const uint8_t old_ff99 = current_ff99;
			if (next.m_position >= GIME_PIXEL_POSITION + m_picture_start)
				row_position = next.m_video_position;
			set_resolution(next.m_ff98_value, next.m_ff99_value);
			if (!was_graphics && !graphics && ((old_ff99 ^ current_ff99) & 0x11) == 0x11 && BIT(old_ff99, 4) != BIT(old_ff99, 0))
			{
				clock_word(0, cell, phase);
				clock_word(1, cell, phase);
			}
		}
		if (position - GIME_PIXEL_POSITION == m_picture_start)
			start_delay = (2 << dot_shift) - 4;
		if (position - GIME_PIXEL_POSITION == m_picture_end - 1)
			end_delay = (2 << dot_shift) - 4;

		// text with attributes takes the second byte in the cell after the first
		if (phase == 0 && ((attributes && row_size == 2) ? BIT(cell, 0) : matches(keep_second[row_size], cell)))
			((graphics || attributes) ? held : held_character) = fetched[1];

		clock_word(row_size, cell, phase);

		// each start of the picture goes back to the first two bytes
		if (tracker.step(position, current_ff99 & 0x04))
			word = 0;

		if (phase == 6)
		{
			if (is_fetching(position - 2))
			{
				fetched[0] = fetch(word * 2);
				fetched[1] = fetch(word * 2 + 1);
			}
			else
			{
				// A refresh takes some of the address from the count of scanlines,
				// and what it reads shows at the left of an open side border.
				// The 1987 GIME has not moved to the next row yet.
				const uint32_t position_at_refresh = GIME_TYPE_1987 ? m_previous_scanline_position : m_scanline_position;
				const uint32_t address = (position_at_refresh & ~0x18) + ((base_offset + word * 2) & 0xff);
				const uint32_t refresh = (address & ~0x1e0) | (BIT(refresh_line, 1, 3) << 5) | (BIT(refresh_line, 0) << 8) | bank_512k;
				fetched[0] = *memory_pointer(refresh);
				fetched[1] = *memory_pointer(refresh | 1);
			}
			if (matches(keep_first[row_size], cell))
				((graphics && row_size < 3) ? held : held_character) = fetched[0];
		}

		// one dot
		const int dot_mask = (1 << dot_shift) - 1;
		if ((position & dot_mask) == (3 & dot_mask))
		{
			color = next_color;
			if (graphics)
			{
				// with both color resolution bits set, only palette 0 shows
				const int bits = 1 << depth;
				next_color = (depth == 3) ? 0 : (shifter & ((1 << bits) - 1));
				shifter >>= bits;
			}
			else
			{
				const bool blinked = (attribute & 0x80) && m_is_blinking;
				const bool underlined = attributes && (attribute & 0x40) && m_line_in_row == underline;
				const bool lit = (BIT(text_shifter, 7) || underlined) && !(attributes && blinked);
				if (attributes)
					next_color = lit ? (8 | BIT(attribute, 3, 3)) : BIT(attribute, 0, 3);
				else
					next_color = lit ? 1 : 0;
				shifter = 0;
			}
			text_shifter <<= 1;

			const bool load = (phase == 3) && matches(shift_load[load_rate], cell);
			if (load || (phase == 7 && graphics && row_size == 3))
			{
				shifter = arrange((graphics && row_size == 3 && phase == 3) ? held_character : held);
				text_shifter = (m_line_in_row < 8) ? hires_font[held_character & 0x7f][m_line_in_row] : 0;
				attribute = held;
			}
		}

		const int x = position - GIME_PIXEL_POSITION - hsync_delay;
		if (x >= 0 && x < SCREEN_WIDTH)
			update_value(&scanline.m_pixels[x], color);
	}
	m_fetch_word = word;

	const int picture_start = m_picture_open ? 0 : std::clamp(m_picture_start + start_delay - hsync_delay, 0, int(SCREEN_WIDTH));
	const int picture_end = (m_picture_end == SCREEN_WIDTH) ? m_picture_end : std::clamp(m_picture_end + end_delay - hsync_delay, 0, int(SCREEN_WIDTH));
	update_value(&scanline.m_picture_start, int16_t(picture_start));
	update_value(&scanline.m_picture_end, int16_t(picture_end));
	update_value(&scanline.m_resolution_changed, uint8_t(1));
}



//-------------------------------------------------
//  record_partial_body_scanline
//-------------------------------------------------

void gime_device::record_partial_body_scanline(uint16_t physical_scanline, uint16_t logical_scanline, int32_t start_clock, int32_t end_clock)
{
	record_body_scanline(physical_scanline, logical_scanline, start_clock, end_clock);
}



//-------------------------------------------------
//  update_field_length - how many scanlines the
//  50 Hz bit gives this field.  Turning it off
//  late ends the field at the next count that
//  has the bits of the last one at 60 Hz set.
//-------------------------------------------------

void gime_device::update_field_length()
{
	// the PAL machine always has its longer field, and once field sync has
	// fallen the next field is the one to change
	if (m_pal || scanline_count() >= field_sync_falling_edge_scanline())
		return;

	const int line = scanline_count() + GIME_FIELD_SYNC_LINES;
	int lines = GIME_FIELD_LINES_50HZ;
	if (!(m_gime_registers[0x08] & 0x08))
	{
		const int last = GIME_FIELD_LINES_60HZ - 2;
		lines = std::max(GIME_FIELD_LINES_60HZ, line + 1);
		while (((lines - 2) & last) != last)
			lines++;
	}
	if (lines > line)
		m_extra_scanlines = lines - GIME_FIELD_LINES_60HZ;
}



//-------------------------------------------------
//  update_geometry
//-------------------------------------------------

void gime_device::update_geometry()
{
	uint16_t top_border_scanlines, body_scanlines;

	switch(m_gime_registers[9] & 0x60) // GIME affects scanlines change even in legacy modes
	{
		case 0x00:
			// 192 lines (and legacy video)
			top_border_scanlines = 25;
			body_scanlines = 192;
			break;

		case 0x20:
			// "200" lines, but Luc Dion measured 199 on 60 Hz GIMEs
			top_border_scanlines = 23;
			body_scanlines = m_pal ? 200 : 199;
			break;

		case 0x40:
			// zero/infinite lines
			//
			// If specified within the border, the border will go forever.  If specified within the body, the body will go forever.  This
			// suggests that there is a counter that counts scanlines, and we switch border <=> body when we hit some maximum count
			top_border_scanlines = ~0;
			body_scanlines = ~0;
			break;

		case 0x60:
			// 225 lines
			top_border_scanlines = 8;
			body_scanlines = 225;
			break;

		default:
			fatalerror("Should not get here\n");
	}

	// the picture is lower in the longer 50 Hz field, and "200" lines are 201
	if (!m_pal && (m_gime_registers[8] & 0x08) && body_scanlines != uint16_t(~0))
	{
		const bool lines_200 = (m_gime_registers[9] & 0x60) == 0x20;
		top_border_scanlines += lines_200 ? 25 : 27;
		if (lines_200)
			body_scanlines = 201;
	}

	// bit 3 of $FF99 controls "wideness"
	bool wide = !m_legacy_video && (m_gime_registers[9] & 0x08);

	// set the geometry
	set_geometry(top_border_scanlines, body_scanlines, wide);
}



//**************************************************************************
//  VIDEO BLITTING
//**************************************************************************

//-------------------------------------------------
//  emit_dummy_samples
//-------------------------------------------------

uint32_t gime_device::emit_dummy_samples(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start)
{
	fatalerror("Should not get here\n");
}

//-------------------------------------------------
//  emit_narrow_mc6847_samples - legacy modes with
//  bit 4 of $FF99 set
//
//  The GIME reads twice as many characters or four
//  times as many graphics bytes for a row, and the
//  dots get narrower to match.  PMODE 4's would be
//  narrower than the GIME can make them, so they
//  become the widest ones, and each shows the first
//  bit of two bytes.  Captures of a real 1987 GIME
//  show this in text, semigraphics and all PMODEs;
//  Luc Dion found the same on both GIMEs for text,
//  semigraphics and PMODE 4.
//-------------------------------------------------

uint32_t gime_device::emit_narrow_mc6847_samples(const scanline_record *scanline, int sample_start, int sample_count, bool long_row, uint8_t mode, pixel_t *pixels, const pixel_t *palette)
{
	const uint8_t *data = &scanline->m_data[sample_start];
	if (!(mode & MODE_AG))
	{
		if (!(mode & MODE_AS))
			return super::emit_mc6847_samples<1>(mode, data, sample_count, pixels, palette, super::m_charrom_cb, sample_start, scanline->m_line_in_row);

		// a semigraphics block only has room for its left half
		for (int i = 0; i < sample_count; i++)
		{
			pixel_t block[16];
			super::emit_mc6847_samples<2>(mode, &data[i], 1, block, palette, super::m_charrom_cb, sample_start + i, scanline->m_line_in_row);
			std::copy_n(block, 8, &pixels[i * 8]);
		}
		return sample_count * 8;
	}

	if (mode & MODE_GM0)
	{
		// two colors
		const pixel_t *const colors = &palette[(mode & MODE_CSS) ? 10 : 8];
		if (!long_row)
		{
			super::emit_graphics<1, 1>(data, sample_count, pixels, 0, colors);
			return sample_count * 8;
		}

		// The modes that show bits 6, 4, 2 and 0 twice should start with bit 6,
		// but this has not been measured
		const int bit = ((mode & (MODE_GM2|MODE_GM1)) == (MODE_GM2|MODE_GM1)) ? 7 : 6;
		for (int i = 0; i < sample_count; i++)
			std::fill_n(&pixels[i * 4], 4, colors[BIT(scanline->m_data[(sample_start + i) & ~1], bit)]);
		return sample_count * 4;
	}

	// four colors
	const pixel_t *const colors = &palette[(mode & MODE_CSS) ? 4 : 0];
	if (long_row)
	{
		super::emit_graphics<2, 1>(data, sample_count, pixels, 0, colors);
		return sample_count * 4;
	}
	if (!(mode & (MODE_GM2|MODE_GM1)))
	{
		super::emit_graphics<2, 2>(data, sample_count, pixels, 0, colors);
		return sample_count * 8;
	}

	// the shifter advances one bit per color here, see emit_mc6847_samples
	for (int i = 0; i < sample_count * 8; i++)
		pixels[i] = colors[((data[i / 8] << (i & 7)) >> 6) & 3];
	return sample_count * 8;
}

//-------------------------------------------------
//  emit_mc6847_samples
//-------------------------------------------------

template<int xscale, bool overlapping_colors, bool narrow>
inline uint32_t gime_device::emit_mc6847_samples(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start)
{
	const uint8_t mode = scanline->m_mode[sample_start];
	const auto emit = [&](uint8_t css_mode, pixel_t *output)
	{
		const uint8_t *data = &scanline->m_data[sample_start];
		if constexpr (narrow)
			return emit_narrow_mc6847_samples(scanline, sample_start, sample_count, xscale == 1, css_mode, output, palette);
		if constexpr (overlapping_colors)
		{
			// In 16-byte legacy four-color modes the shifter advances one bit
			// per color sample: 7:6, 6:5, ... 1:0, then bit 0 followed by zero.
			const uint16_t color_base = (css_mode & MODE_CSS) ? 4 : 0;
			for (int i = 0; i < sample_count; i++)
			{
				for (int bit = 0; bit < 8; bit++)
				{
					const pixel_t color = palette[color_base + (((data[i] << bit) >> 6) & 3)];
					std::fill_n(&output[(i * 8 + bit) * xscale * 2], xscale * 2, color);
				}
			}
			return uint32_t(sample_count * 8 * xscale * 2);
		}
		uint8_t paired_data[32];
		if constexpr (xscale == 1)
		{
			switch (css_mode & (MODE_AG|MODE_GM2|MODE_GM1|MODE_GM0))
			{
			case MODE_AG|MODE_GM0:
			case MODE_AG|MODE_GM1|MODE_GM0:
			case MODE_AG|MODE_GM2|MODE_GM0:
				// With 32-byte fetches in these legacy two-color modes, GIME
				// displays bits 6, 4, 2 and 0 twice instead of all eight bits.
				for (int i = 0; i < sample_count; i++)
				{
					const uint8_t bits = data[i] & 0x55;
					paired_data[i] = bits | (bits << 1);
				}
				data = paired_data;
				break;

			default:
				break;
			}
		}
		return super::emit_mc6847_samples<xscale>(css_mode,
			data, sample_count, output, palette,
			super::m_charrom_cb, sample_start, scanline->m_line_in_row);
	};
	const uint32_t count = emit(mode, pixels);
	const unsigned visible_count = std::min<unsigned>(count, 512 - std::min(pixel_start, 512));

	// CSS is an output signal, not a byte-fetch attribute.  Decode the same
	// samples with the other color set only when CSS changes within this run.
	for (unsigned i = 0; i < visible_count; i++)
	{
		if (scanline->m_css[pixel_start + i] != (mode & MODE_CSS))
		{
			pixel_t alternate[1024];
			emit(mode ^ MODE_CSS, alternate);
			for (; i < visible_count; i++)
			{
				if (scanline->m_css[pixel_start + i] != (mode & MODE_CSS))
					pixels[i] = alternate[i];
			}
			break;
		}
	}
	return count;
}


//-------------------------------------------------
//  emit_gime_graphics_samples
//-------------------------------------------------

template<int xscale, int bits_per_pixel>
inline uint32_t gime_device::emit_gime_graphics_samples(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start)
{
	const uint8_t *data = &scanline->m_data[sample_start];
	const uint32_t pixel_count = sample_count * (8 / bits_per_pixel) * xscale;

	// With both color resolution bits set, real GIMEs only show palette 0
	if ((scanline->m_ff99_value & 0x03) == 0x03)
		std::fill_n(pixels, pixel_count, palette[0]);
	else
		mc6847_friend_device::emit_graphics<bits_per_pixel, xscale>(data, sample_count, pixels, 0, palette);
	return pixel_count;
}



//-------------------------------------------------
//  underline_line - the line of a character that
//  the underline attribute lights up
//-------------------------------------------------

int gime_device::underline_line(uint8_t ff98)
{
	/* to quote SockMaster:
	*
	* The underline attribute will light up the bottom scan line of the character
	* if the lines are set to 8 or 9.  Not appear at all when less, or appear on
	* the 2nd to bottom scan line if set higher than 9.  Further exception being
	* the $x7 setting where the whole screen is filled with only one line of data
	* - but it's glitched - the line repeats over and over again every 16 scan
	* lines..  Nobody will use this mode, but that's what happens if you want to
	* make things really authentic :)
	*/
	switch(ff98 & 0x07)
	{
		case 0x03:
			return 7;
		case 0x04:
		case 0x05:
			return 8;
		case 0x06:
			return 9;
	}
	return -1;
}



//-------------------------------------------------
//  emit_gime_text_samples
//-------------------------------------------------

template<int xscale>
inline uint32_t gime_device::emit_gime_text_samples(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start)
{
	uint8_t attribute = scanline->m_mode[sample_start];
	const uint8_t *data = &scanline->m_data[sample_start];

	/* determine the background/foreground colors */
	uint8_t bg = (attribute == NO_ATTRIBUTE) ? 0 : ((attribute >> 0) & 0x07) + 0x00;
	uint8_t fg = (attribute == NO_ATTRIBUTE) ? 1 : ((attribute >> 3) & 0x07) + 0x08;

	/* underline attribute */
	const int underline = ((attribute != NO_ATTRIBUTE) && (attribute & 0x40)) ? underline_line(scanline->m_ff98_value) : -1;

	for (int i = 0; i < sample_count; i++)
	{
		for (int j = 0; j < 8; j++)
		{
			for (int k = 0; k < xscale; k++)
			{
				uint8_t font_byte = scanline->m_line_in_row < 8 ? hires_font[data[i] & 0x7f][scanline->m_line_in_row] : 0;
				bool bit = (scanline->m_line_in_row == underline) || ((font_byte >> (7 - j)) & 0x01);
				pixels[(i * 8 + j) * xscale + k] = bit ? palette[fg] : palette[bg];
			}
		}
	}
	return sample_count * 8 * xscale;
}



//-------------------------------------------------
//  emit_recorded_pixels - for scanlines whose
//  resolution changed, in samples of eight pixels
//-------------------------------------------------

uint32_t gime_device::emit_recorded_pixels(const scanline_record *scanline, int sample_start, int sample_count, pixel_t *pixels, const pixel_t *palette, int pixel_start)
{
	const int first = scanline->m_picture_start + sample_start * 8;
	const int count = std::clamp(scanline->m_picture_end - first, 0, sample_count * 8);
	for (int i = 0; i < count; i++)
		pixels[i] = palette[scanline->m_pixels[first + i]];
	return sample_count * 8;
}



//-------------------------------------------------
//  render_scanline
//-------------------------------------------------

template<int sample_count, gime_device::emit_samples_proc emit_samples>
inline void gime_device::render_scanline(const scanline_record *scanline, pixel_t *pixels, int min_x, int max_x, palette_resolver *resolver)
{

	/* is this a wide video mode? */
	bool wide = !m_legacy_video && (scanline->m_ff99_value & 0x04);

	/* size up the borders */
	int left_border, right_border;
	if (sample_count > 0)
	{
		left_border = wide ? WIDE_BORDER : NARROW_BORDER;
		right_border = SCREEN_WIDTH - left_border;
	}
	else
	{
		left_border = SCREEN_WIDTH;
		right_border = SCREEN_WIDTH;
	}

	/* a resolution change can move the start and end of the picture */
	const bool resolution_changed = !m_legacy_video && (sample_count > 0) && scanline->m_resolution_changed;
	if (resolution_changed)
	{
		left_border = scanline->m_picture_start;
		right_border = scanline->m_picture_end;
	}

	/* left border */
	for (int x = min_x; x < left_border; x++)
	{
		pixels[x] = resolver->lookup(scanline->m_border[x]);
	}

	/* right border */
	for (int x = right_border; x <= max_x; x++)
	{
		pixels[x] = resolver->lookup(scanline->m_border[x]);
	}

	/* offset the pixel counts depending on wide */
	pixels += left_border;

	// artifacts are worked out for dots of two pixels, which narrow dots do not fit
	const bool narrow = m_legacy_video && (scanline->m_ff99_value & 0x10);
	const bool artifacting = m_legacy_video && !narrow && (sample_count > 0) && m_artifacter.get_ntsc_artifacting();
	uint8_t artifact_modes[256]{};
	pixel_t artifact_colors[256][2]{};

	/* body - draw all of it for each palette used, and keep the part where that palette applies */
	const pixel_t *resolved_palette = nullptr;
	const palette_access *const accesses = scanline->m_palette_accesses;
	const int access_count = scanline->m_palette_access_count;
	const int body_width = right_border - left_border;
	uint8_t colors[16];
	std::copy_n(scanline->m_palette, 16, colors);
	for (int first_pixel = 0, access = 0; first_pixel < body_width; )
	{
		/* apply the changes made so far */
		for ( ; (access < access_count) && (accesses[access].m_change - left_border <= first_pixel); access++)
			colors[accesses[access].m_index] = accesses[access].m_color;

		/* find the next one */
		int last_pixel = body_width;
		for (int i = access; i < access_count; i++)
		{
			if (accesses[i].m_color != accesses[i].m_previous)
			{
				last_pixel = std::min(body_width, accesses[i].m_change - left_border);
				break;
			}
		}

		/* resolve the palette */
		resolved_palette = resolver->get_palette(colors);

		pixel_t buffer[SCREEN_WIDTH];
		pixel_t *const output = (resolution_changed || last_pixel - first_pixel < body_width) ? buffer : pixels;
		for (int x = 0, pixel_position = 0; x < sample_count; )
		{
			/* determine how many bytes exist for which the mode is identical */
			int x2 = x + 1;
			while ((x2 < sample_count) && (scanline->m_mode[x] == scanline->m_mode[x2]))
				x2++;

			/* emit the samples, with a (hopefully) aggressively inlined function */
			const uint32_t pixel_count = ((*this).*(emit_samples))(scanline, x, x2 - x, &output[pixel_position], resolved_palette, pixel_position);

			if (artifacting)
			{
				// GIME output has two pixels per legacy artifact sample.
				const unsigned start = std::min<unsigned>(std::max(pixel_position, first_pixel) / 2, 256);
				const unsigned end = std::min<unsigned>(std::min<int>(pixel_position + pixel_count, last_pixel) / 2, 256);
				for (unsigned i = start; i < end; i++)
				{
					const uint8_t mode = (scanline->m_mode[x] & ~MODE_CSS) | scanline->m_css[i * 2];
					artifact_modes[i] = mode;
					artifact_colors[i][0] = resolved_palette[(mode & MODE_CSS) ? 10 : 8];
					artifact_colors[i][1] = resolved_palette[(mode & MODE_CSS) ? 11 : 9];
				}
			}
			pixel_position += pixel_count;

			/* update x */
			x = x2;
		}

		if (output == buffer)
			std::copy(&buffer[first_pixel], &buffer[last_pixel], &pixels[first_pixel]);
		first_pixel = last_pixel;
	}

	/* artifacting */
	if (artifacting)
	{
		m_artifacter.process_artifacts<2>(pixels, scanline->m_mode[0], resolved_palette, artifact_modes, artifact_colors);
	}

	/* marks left by palette accesses */
	for (int i = 0; i < access_count; i++)
	{
		const int start = std::max(accesses[i].m_start - left_border, 0);
		const int end = std::min(accesses[i].m_end - left_border, body_width);
		for (int x = start; x < end; x++)
			pixels[x] = resolver->lookup((x < accesses[i].m_change - left_border) ? accesses[i].m_previous : accesses[i].m_color);
	}
}



//-------------------------------------------------
//  update_screen
//-------------------------------------------------

bool gime_device::update_screen(bitmap_rgb32 &bitmap, const rectangle &cliprect, const pixel_t *RESTRICT palette)
{
	int min_x = USE_HORIZONTAL_CLIP ? cliprect.left() : 0;
	int max_x = USE_HORIZONTAL_CLIP ? cliprect.right() : (SCREEN_WIDTH - 1);
	int min_y = cliprect.top();
	int max_y = cliprect.bottom();
	palette_resolver resolver(palette);

	/* if the video didn't change, indicate as much */
	if (!has_video_changed())
		return UPDATE_HAS_NOT_CHANGED;

	for (int y = min_y; y <= max_y; y++)
	{
		const scanline_record *scanline = &m_scanlines[y];
		pixel_t *RESTRICT pixels = bitmap_addr(bitmap, y, 0);

		/* render the scanline */
		if (m_scanlines[y].m_line_in_row == uint8_t(~0))
		{
			/* this is a border scanline */
			render_scanline<0, &gime_device::emit_dummy_samples>(scanline, pixels, min_x, max_x, &resolver);
		}
		else if (m_legacy_video && (scanline->m_ff99_value & 0x10))
		{
			/* this is a legacy body scanline with narrow dots */
			if ((scanline->m_ff22_value & MODE_AG) && !(m_sam_state & SAM_STATE_V0))
				render_scanline<128, &gime_device::emit_mc6847_samples<1, false, true>>(scanline, pixels, min_x, max_x, &resolver);
			else
				render_scanline<64, &gime_device::emit_mc6847_samples<2, false, true>>(scanline, pixels, min_x, max_x, &resolver);
		}
		else if (m_legacy_video)
		{
			/* this is a legacy body scanline */
			switch(scanline->m_ff22_value & (MODE_AG|MODE_GM2|MODE_GM1|MODE_GM0))
			{
				case MODE_AG:
				case MODE_AG|MODE_GM0:
				case MODE_AG|MODE_GM1|MODE_GM0:
				case MODE_AG|MODE_GM2|MODE_GM0:
					if (m_sam_state & SAM_STATE_V0)
						render_scanline<16, &gime_device::emit_mc6847_samples<2>>(scanline, pixels, min_x, max_x, &resolver);
					else
						render_scanline<32, &gime_device::emit_mc6847_samples<1>>(scanline, pixels, min_x, max_x, &resolver);
					break;

				case MODE_AG|MODE_GM1:
				case MODE_AG|MODE_GM2:
				case MODE_AG|MODE_GM2|MODE_GM1:
					if (m_sam_state & SAM_STATE_V0)
						render_scanline<16, &gime_device::emit_mc6847_samples<2, true>>(scanline, pixels, min_x, max_x, &resolver);
					else
						render_scanline<32, &gime_device::emit_mc6847_samples<2>>(scanline, pixels, min_x, max_x, &resolver);
					break;

				case MODE_AG|MODE_GM2|MODE_GM1|MODE_GM0:
					// SAM V0 also selects 16-byte rows in the highest legacy
					// two-color mode; each bit then spans two logical pixels.
					if (m_sam_state & SAM_STATE_V0)
						render_scanline<16, &gime_device::emit_mc6847_samples<4>>(scanline, pixels, min_x, max_x, &resolver);
					else
						render_scanline<32, &gime_device::emit_mc6847_samples<2>>(scanline, pixels, min_x, max_x, &resolver);
					break;

				default:
					render_scanline<32, &gime_device::emit_mc6847_samples<2>>(scanline, pixels, min_x, max_x, &resolver);
					break;
			}
		}
		else if (scanline->m_resolution_changed)
		{
			/* GIME graphics or text, with changes within the scanline */
			render_scanline<SCREEN_WIDTH / 8, &gime_device::emit_recorded_pixels>(scanline, pixels, min_x, max_x, &resolver);
		}
		else if (scanline->m_ff98_value & 0x80)
		{
			/* GIME graphics */
			switch(scanline->m_ff99_value & 0x1f)
			{
				case 0x00:  render_scanline< 16, &gime_device::emit_gime_graphics_samples< 4, 1> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x01:  render_scanline< 16, &gime_device::emit_gime_graphics_samples< 8, 2> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x02:
				case 0x03:  render_scanline< 16, &gime_device::emit_gime_graphics_samples<16, 4> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x04:  render_scanline< 20, &gime_device::emit_gime_graphics_samples< 4, 1> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x05:  render_scanline< 20, &gime_device::emit_gime_graphics_samples< 8, 2> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x06:
				case 0x07:  render_scanline< 20, &gime_device::emit_gime_graphics_samples<16, 4> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x08:  render_scanline< 32, &gime_device::emit_gime_graphics_samples< 2, 1> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x09:  render_scanline< 32, &gime_device::emit_gime_graphics_samples< 4, 2> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x0a:
				case 0x0b:  render_scanline< 32, &gime_device::emit_gime_graphics_samples< 8, 4> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x0c:  render_scanline< 40, &gime_device::emit_gime_graphics_samples< 2, 1> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x0d:  render_scanline< 40, &gime_device::emit_gime_graphics_samples< 4, 2> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x0e:
				case 0x0f:  render_scanline< 40, &gime_device::emit_gime_graphics_samples< 8, 4> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x10:  render_scanline< 64, &gime_device::emit_gime_graphics_samples< 1, 1> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x11:  render_scanline< 64, &gime_device::emit_gime_graphics_samples< 2, 2> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x12:
				case 0x13:  render_scanline< 64, &gime_device::emit_gime_graphics_samples< 4, 4> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x14:  render_scanline< 80, &gime_device::emit_gime_graphics_samples< 1, 1> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x15:  render_scanline< 80, &gime_device::emit_gime_graphics_samples< 2, 2> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x16:
				case 0x17:  render_scanline< 80, &gime_device::emit_gime_graphics_samples< 4, 4> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x18:
				case 0x19:  render_scanline<128, &gime_device::emit_gime_graphics_samples< 1, 2> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x1a:
				case 0x1b:  render_scanline<128, &gime_device::emit_gime_graphics_samples< 2, 4> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x1c:
				case 0x1d:  render_scanline<160, &gime_device::emit_gime_graphics_samples< 1, 2> >(scanline, pixels, min_x, max_x, &resolver); break;
				case 0x1e:
				case 0x1f:  render_scanline<160, &gime_device::emit_gime_graphics_samples< 2, 4> >(scanline, pixels, min_x, max_x, &resolver); break;
			}
		}
		else
		{
			/* GIME text */
			switch(scanline->m_ff99_value & 0x14)
			{
				case 0x00:  render_scanline<32, &gime_device::emit_gime_text_samples<2> >(scanline, pixels, min_x, max_x, &resolver);  break;
				case 0x04:  render_scanline<40, &gime_device::emit_gime_text_samples<2> >(scanline, pixels, min_x, max_x, &resolver);  break;
				case 0x10:  render_scanline<64, &gime_device::emit_gime_text_samples<1> >(scanline, pixels, min_x, max_x, &resolver);  break;
				case 0x14:  render_scanline<80, &gime_device::emit_gime_text_samples<1> >(scanline, pixels, min_x, max_x, &resolver);  break;
			}
		}
	}
	return 0;
}



//-------------------------------------------------
//  update_composite
//-------------------------------------------------

bool gime_device::update_composite(bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	update_value(&m_displayed_rgb, false);
	const pixel_t *palette = (m_gime_registers[0x08] & 0x10)
		? m_composite_bw_palette
		: m_composite_palette;
	return update_screen(bitmap, cliprect, palette);
}



//-------------------------------------------------
//  update_rgb
//-------------------------------------------------

bool gime_device::update_rgb(bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	update_value(&m_displayed_rgb, true);
	return update_screen(bitmap, cliprect, m_rgb_palette);
}



//-------------------------------------------------
//  decode_gime_font_rom
//-------------------------------------------------

void gime_device::decode_gime_font_rom(const uint8_t *raw_rom, uint8_t dest[][12], int char_count, int row_offset, const int *source_order)
{
	// Physical row-to-column group wiring on the GIME die.
	// subcols[row][even/odd char] gives the bit-group index within a
	// 16-entry column band.
	static constexpr uint8_t subcols[8][2] = { { 0, 4 }, { 15, 11 }, { 1, 2 },
		{ 14, 13 }, { 6, 3 }, { 9, 12 }, { 7, 5 }, { 8, 10 } };

	for (int i = 0; i < char_count; i++)
	{
		// When a reordering table is supplied (lo-res case), the raw ROM
		// index differs from the output index.
		int raw_ch = source_order ? source_order[i] : i;

		for (int r = 0; r < 8; r++)
		{
			uint8_t row_accumulator = 0;

			// Extract each of the 5 horizontal pixel columns.
			for (int c = 0; c < 5; c++)
			{
				// Base bit index for this character/column group.
				size_t bix = ((size_t)(raw_ch / 2)) * 80 + (c * 16);

				// Odd column bands (1, 3) are wired in reverse order.
				if (c == 1 || c == 3)
					bix += 15 - subcols[r][raw_ch % 2];
				else
					bix += subcols[r][raw_ch % 2];

				// Extract the single bit from the packed byte array.
				int bit_offset = 7 - (int)(bix % 8);
				uint8_t bit_val = (raw_rom[bix / 8] >> bit_offset) & 1;

				row_accumulator = (row_accumulator << 1) | bit_val;
			}

			// The 5 active pixels occupy bits 6..2 of the output byte,
			// matching the mc6847 character_map pixel layout.
			dest[i][row_offset + r] = row_accumulator << 2;
		}
	}
}



//**************************************************************************
//  PALETTE RESOLVER MEMBER CLASS
//**************************************************************************

//-------------------------------------------------
//  palette_resolver::palette_resolver
//-------------------------------------------------

inline gime_device::palette_resolver::palette_resolver(const pixel_t *palette)
	: m_palette(palette)
{
	memset(m_resolved_palette, 0, sizeof(m_resolved_palette));
	memset(m_resolved_colors, 0, sizeof(m_resolved_colors));
	m_resolved = false;
}



//-------------------------------------------------
//  palette_resolver::get_palette
//-------------------------------------------------

inline const gime_device::pixel_t *gime_device::palette_resolver::get_palette(const uint8_t *colors)
{
	if (UNEXPECTED(!m_resolved || memcmp(m_resolved_colors, colors, sizeof(m_resolved_colors))))
	{
		for (int i = 0; i < 16; i++)
			m_resolved_palette[i] = lookup(colors[i]);
		memcpy(m_resolved_colors, colors, sizeof(m_resolved_colors));
		m_resolved = true;
	}
	return m_resolved_palette;
}



//-------------------------------------------------
//  palette_resolver::lookup
//-------------------------------------------------

inline gime_device::pixel_t gime_device::palette_resolver::lookup(uint8_t color)
{
	assert(color <= 63);
	return m_palette[color];
}



//-------------------------------------------------
//  searchpath - shared GIME ROM search path
//-------------------------------------------------

std::vector<std::string> gime_device::searchpath() const
{
	auto result = device_t::searchpath();
	result.emplace(result.begin(), "gime");
	return result;
}


//-------------------------------------------------
//  rom_region - device-specific ROM region
//-------------------------------------------------

ROM_START( gime_rom ) // extracted from decap imagery
	ROM_REGION( 0x0280, "chargen", 0 )
	ROM_LOAD( "gime_charset.bin", 0x0000, 0x0280, CRC(9cc28f64) SHA1(f3e031759e51dff34ce4772edf20fb6f1d9e8ed8) )
ROM_END

const tiny_rom_entry *gime_device::device_rom_region() const
{
	return ROM_NAME( gime_rom );
}


//**************************************************************************
//  VARIATIONS
//**************************************************************************

DEFINE_DEVICE_TYPE(GIME_NTSC, gime_ntsc_device, "gime_ntsc", "TCC1014 (VC2645QC) GIME (NTSC)")
DEFINE_DEVICE_TYPE(GIME_PAL,  gime_pal_device,  "gime_pal",  "TCC1014 (VC2645QC) GIME (PAL)")

gime_ntsc_device::gime_ntsc_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: gime_device(mconfig, GIME_NTSC, tag, owner, clock, false) { }

gime_pal_device::gime_pal_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: gime_device(mconfig, GIME_PAL, tag, owner, clock, true) { }

template class device_finder<gime_device, false>;
template class device_finder<gime_device, true>;
