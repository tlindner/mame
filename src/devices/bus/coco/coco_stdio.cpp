// license:BSD-3-Clause
// copyright-holders:tim lindner
/***************************************************************************

    coco_stdio.cpp

    Imaginary cartridge that connects Color BASIC's console to MAME's
    standard input and output.

        POLCAT ($A000)  returns characters from standard input
        CHROUT ($A002)  copies screen output to standard output

    There is no ROM and nothing is patched. The cartridge watches the CPU
    bus for the first opcode of each routine:

        POLCAT  If a character is waiting, the cartridge drives the bus with
                LDA #character, RTS in place of the ROM. Otherwise the ROM
                runs as usual, so the emulated keyboard keeps working.
        CHROUT  Register A is copied to standard output when DEVNUM selects
                the screen. The ROM then runs as usual.

    Color BASIC 1.2 and later have a second keyboard entry point at $A1C1,
    which returns early if no key is down. It is handled like POLCAT.

    The BREAK check made before each BASIC statement also polls the keyboard,
    and would throw away typed-ahead input while a program runs. It is only
    given BREAK ($03) and pause ($13). All other characters wait for INPUT,
    LINE INPUT, INKEY$ or the command line.

    Characters are passed through unchanged, except:

        Input   LF and CR LF become CR, DEL becomes BS, NUL is dropped
        Output  CR becomes LF, BS erases the previous character

    Examples:

        printf '10 PRINT "HI"\nRUN\n' | mame coco3 -ext stdio

        mame coco2 -ext multi -ext:multi:slot1 stdio -ext:multi:slot4 fdc

    If standard input is a terminal, its line buffering and echo are turned
    off so each key reaches BASIC at once, and restored when MAME exits. Esc
    and End send BREAK, and discard any typed-ahead input so that they always
    stop the program. None of this is done on Windows.

    Do not combine this with MAME's -console option, which also reads
    standard input.

***************************************************************************/

#include "emu.h"
#include "coco_stdio.h"

#include "cpu/m6809/m6809.h"

#include <condition_variable>
#include <cstdio>
#include <mutex>
#include <queue>
#include <string_view>
#include <thread>

#ifdef _WIN32
#include <io.h>
#else
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <termios.h>
#include <unistd.h>
#endif


namespace {

//**************************************************************************
//  TERMINAL SETUP
//**************************************************************************

#ifndef _WIN32

termios f_saved_termios;

void restore_terminal()
{
	tcsetattr(STDIN_FILENO, TCSANOW, &f_saved_termios);
}

void restore_terminal_and_quit(int signum)
{
	// only async-signal-safe calls are allowed here
	restore_terminal();
	std::signal(signum, SIG_DFL);
	raise(signum);
}

void setup_terminal()
{
	// a background job would be stopped for changing the terminal
	if (!isatty(STDIN_FILENO) || (tcgetpgrp(STDIN_FILENO) != getpgrp()) || tcgetattr(STDIN_FILENO, &f_saved_termios))
		return;

	std::atexit(restore_terminal);
	for (int const signum : { SIGHUP, SIGINT, SIGQUIT, SIGTERM })
	{
		// leave signals alone if something else handles or ignores them
		struct sigaction current;
		if (!sigaction(signum, nullptr, &current) && !(current.sa_flags & SA_SIGINFO) && (current.sa_handler == SIG_DFL))
			std::signal(signum, restore_terminal_and_quit);
	}

	// deliver each key at once, and let BASIC do the echo
	termios settings = f_saved_termios;
	settings.c_lflag &= ~(ICANON | ECHO);
	settings.c_cc[VMIN] = 1;
	settings.c_cc[VTIME] = 0;
	tcsetattr(STDIN_FILENO, TCSANOW, &settings);
}

#else

void setup_terminal()
{
}

#endif


//**************************************************************************
//  STANDARD INPUT READER
//**************************************************************************

// Reads block, so they happen on a separate thread. That thread can't be
// interrupted while it waits, so a single reader is shared by every machine
// started in this process, and is deliberately never destroyed.

class stdin_reader
{
public:
	static stdin_reader &instance()
	{
		static stdin_reader *const s_instance = new stdin_reader;
		return *s_instance;
	}

	// returns 0 if nothing is waiting, or if only BREAK and pause are wanted
	// and something else is next
	u8 get(bool break_check)
	{
		u8 key;
		{
			std::lock_guard<std::mutex> lock(m_mutex);
			if (m_queue.empty())
				return 0;
			key = m_queue.front();
			if (break_check && (key != 0x03) && (key != 0x13))
				return 0;
			m_queue.pop();
		}
		m_space_available.notify_one();
		return key;
	}

private:
	static constexpr size_t MAX_QUEUED = 4096;

	stdin_reader()
	{
		setup_terminal();
		std::thread([this] () { run(); }).detach();
	}

	static int read_stdin(u8 *buffer, unsigned length)
	{
#ifdef _WIN32
		return _read(0, buffer, length);
#else
		int result;
		do
			result = ::read(STDIN_FILENO, buffer, length);
		while ((result < 0) && (errno == EINTR));
		return result;
#endif
	}

	// returns the length of the code sent by Esc or End, or 0 if not found
	static int match_break_key(std::string_view input)
	{
		// other keys send ESC and more characters, all at once
		if ((input[0] == '\x1b') && ((input.length() == 1) || (input[1] == '\x1b')))
			return 1;

		for (std::string_view const sequence : { "\x1b[F", "\x1bOF", "\x1b[4~", "\x1b[8~", "\x1b[1;2F" })
		{
			if (input.substr(0, sequence.length()) == sequence)
				return sequence.length();
		}
		return 0;
	}

	void send_break()
	{
		std::lock_guard<std::mutex> lock(m_mutex);
		m_queue = std::queue<u8>();
		m_queue.push(0x03);
	}

	void run()
	{
#ifdef _WIN32
		bool const terminal = false;
#else
		bool const terminal = isatty(STDIN_FILENO);
#endif
		u8 buffer[256];
		bool last_was_cr = false;
		int length;
		while ((length = read_stdin(buffer, sizeof(buffer))) > 0)
		{
			for (int i = 0; i < length; i++)
			{
				if (terminal)
				{
					int const matched = match_break_key(std::string_view(reinterpret_cast<char const *>(&buffer[i]), length - i));
					if (matched)
					{
						send_break();
						last_was_cr = false;
						i += matched - 1;
						continue;
					}
				}

				u8 ch = buffer[i];
				bool const skip = (ch == 0x00) || ((ch == 0x0a) && last_was_cr);
				last_was_cr = (ch == 0x0d);
				if (skip)
					continue;

				if (ch == 0x0a)
					ch = 0x0d;
				else if (ch == 0x7f)
					ch = 0x08;

				std::unique_lock<std::mutex> lock(m_mutex);
				m_space_available.wait(lock, [this] () { return m_queue.size() < MAX_QUEUED; });
				m_queue.push(ch);
			}
		}
	}

	std::mutex m_mutex;
	std::condition_variable m_space_available;
	std::queue<u8> m_queue;
};


//**************************************************************************
//  TYPE DECLARATIONS
//**************************************************************************

class coco_stdio_device :
		public device_t,
		public device_cococart_interface
{
public:
	// construction/destruction
	coco_stdio_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	// device-level overrides
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	// Color BASIC addresses
	static constexpr u16 DEVNUM = 0x006f;       // current device number, 0 = screen
	static constexpr u16 POLCAT_VECTOR = 0xa000;
	static constexpr u16 CHROUT_VECTOR = 0xa002;
	static constexpr u16 KEYIN = 0xa1c1;        // POLCAT in 1.0 and 1.1, quick check in later versions
	static constexpr u16 KEYIN12 = 0xa1cb;      // POLCAT in 1.2 and later
	static constexpr u16 PUTCHR = 0xa282;       // CHROUT in all versions
	static constexpr u16 BREAK_RETURN = 0xadee; // return address of the BREAK check's KEYIN call

	bool is_opcode_fetch(offs_t address);
	bool called_from_break_check();
	void basic_tap(offs_t offset, u8 &data);
	void keyin_entry(offs_t offset, u8 &data);
	void putchr_entry();

	required_device<cpu_device> m_maincpu;
	address_space *m_program;
	bool m_taps_installed;

	u16 m_next;     // address of the next byte to replace, 0 if idle
	u8 m_key;       // character being returned, 0 once supplied
};


//-------------------------------------------------
//  coco_stdio_device - constructor
//-------------------------------------------------

coco_stdio_device::coco_stdio_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, COCO_STDIO, tag, owner, clock)
	, device_cococart_interface(mconfig, *this)
	, m_maincpu(*this, ":maincpu")
	, m_program(nullptr)
	, m_taps_installed(false)
	, m_next(0)
	, m_key(0)
{
}


//-------------------------------------------------
//  device_start - device-specific startup
//-------------------------------------------------

void coco_stdio_device::device_start()
{
	save_item(NAME(m_next));
	save_item(NAME(m_key));

	stdin_reader::instance();

	// the cartridge space only covers unmapped addresses, so go to the CPU
	m_program = &m_maincpu->space(AS_PROGRAM);
}


//-------------------------------------------------
//  device_reset - device-specific reset
//-------------------------------------------------

void coco_stdio_device::device_reset()
{
	m_next = 0;
	m_key = 0;

	// the CoCo 1/2 SAM reinstalls its RAM views while starting, which discards
	// existing taps, so wait until everything has started.  The tap covers
	// all of Color BASIC because with a smaller one the CPU's opcode cache
	// hides the first fetch after a jump from elsewhere in the same ROM.
	if (!m_taps_installed)
	{
		m_taps_installed = true;
		m_program->install_read_tap(
				0xa000, 0xbfff, "coco_stdio",
				[this] (offs_t offset, u8 &data, u8 mem_mask) { basic_tap(offset, data); });
	}
}


//-------------------------------------------------
//  is_opcode_fetch - tell instruction fetches
//  inside Color BASIC from PEEKs, the CoCo 3's
//  ROM to RAM copy, and unrelated code that is
//  mapped at the same address
//-------------------------------------------------

bool coco_stdio_device::is_opcode_fetch(offs_t address)
{
	if ((m_maincpu->pcbase() != address) || (m_maincpu->pc() != address + 1))
		return false;

	u16 const polcat = m_program->read_word(POLCAT_VECTOR);
	return ((polcat == KEYIN) || (polcat == KEYIN12)) && (m_program->read_word(CHROUT_VECTOR) == PUTCHR);
}


//-------------------------------------------------
//  called_from_break_check - look at the return
//  address on the stack
//-------------------------------------------------

bool coco_stdio_device::called_from_break_check()
{
	return m_program->read_word_unaligned(m_maincpu->state_int(M6809_S)) == BREAK_RETURN;
}


//-------------------------------------------------
//  basic_tap - watch, and sometimes replace, what
//  the CPU reads from Color BASIC
//-------------------------------------------------

void coco_stdio_device::basic_tap(offs_t offset, u8 &data)
{
	if (machine().side_effects_disabled())
		return;

	// The program counter has moved on if this is a real fetch. It has not for
	// the dummy reads made when an interrupt arrives between the instructions.
	if (m_next && (offset == m_next) && (m_maincpu->pc() == offset + 1))
	{
		// supply the rest of LDA #key, RTS
		if (m_key)
		{
			data = m_key;
			m_key = 0;
			m_next++;
		}
		else
		{
			data = 0x39; // RTS
			m_next = 0;
		}
		return;
	}

	switch (offset)
	{
	case KEYIN:
	case KEYIN12:
		if (is_opcode_fetch(offset))
			keyin_entry(offset, data);
		break;

	case PUTCHR:
		if (is_opcode_fetch(offset))
			putchr_entry();
		break;
	}
}


//-------------------------------------------------
//  keyin_entry - replace the keyboard routine
//  with LDA #key, RTS if a character is waiting
//-------------------------------------------------

void coco_stdio_device::keyin_entry(offs_t offset, u8 &data)
{
	u8 const key = stdin_reader::instance().get(called_from_break_check());
	if (!key)
		return;

	m_key = key;
	m_next = offset + 1;
	data = 0x86; // LDA #
}


//-------------------------------------------------
//  putchr_entry - copy screen output to stdout
//-------------------------------------------------

void coco_stdio_device::putchr_entry()
{
	if (m_program->read_byte(DEVNUM))
		return;

	u8 const ch = m_maincpu->state_int(M6809_A);
	switch (ch)
	{
	case 0x08:
		std::fputs("\b \b", stdout);
		break;

	case 0x0d:
		std::fputc('\n', stdout);
		break;

	default:
		std::fputc(ch, stdout);
		break;
	}
	std::fflush(stdout);
}

} // anonymous namespace


//**************************************************************************
//  GLOBAL VARIABLES
//**************************************************************************

DEFINE_DEVICE_TYPE_PRIVATE(COCO_STDIO, device_cococart_interface, coco_stdio_device, "coco_stdio", "CoCo Standard I/O Console")
