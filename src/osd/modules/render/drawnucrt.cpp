// license:BSD-3-Clause
// copyright-holders:Martin Donlon
//============================================================
//
//  drawnucrt.cpp - output to a nuCRT board
//
//  Frames are drawn in software and sent over USB. The board
//  reports when each field starts, and emusync uses those times
//  to start emulation as late as possible, so that a frame
//  arrives just before the beam needs it.
//
//============================================================

#include "render_module.h"

#include "modules/osdmodule.h"

#if defined(USE_NUCRT)

// emu
#include "emu.h"
#include "emusync.h"
#include "rendersw.hxx"
#include "video.h"

#include "window.h"

#if defined(OSD_WINDOWS)
#include "winmain.h"
#elif defined(OSD_SDL)
#include "osdsdl.h"
#endif

#include <nucrt.h>
#include <switchres/switchres.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>


namespace osd {

namespace {

// 640x480 interlaced at 59.94 Hz, for when the board refuses a mode
const modeline FALLBACK_MODE = {
	12272727,
	640, 662, 720, 780,
	480, 486, 492, 525,
	1, 0, 0, 0,
	59.94, 15734.0 };

constexpr double MARGIN_FLOOR = 0.5;    // ms
constexpr double MARGIN_CAP   = 4.0;    // ms
constexpr double MARGIN_STEP  = 0.25;   // ms added after late lines

constexpr int REOPEN_FRAMES   = 120;    // how often to look for an unplugged board
constexpr int MESSAGE_SIZE    = 256;    // the library asks for 200 or more


class renderer_nucrt : public osd_renderer
{
public:
	renderer_nucrt(osd_window &window)
		: osd_renderer(window)
		, m_sync(window.sync())
	{
	}

	virtual ~renderer_nucrt();

	virtual int create() override;
	virtual render_primitive_list *get_primitives() override;
	virtual int draw(const int update) override;

private:
	osd_options &options() const { return downcast<osd_options &>(window().machine().options()); }
	display_manager *display() const;

	bool open_device();
	void close_device();
	void device_lost();
	bool check(int err, const char *what);

	void update_mode();
	bool set_mode(modeline const &mode);
	int try_mode(nucrt_mode &mode, nucrt_mode_result &result);

	void update_realtime();
	bool register_field();
	void adjust_margin(nucrt_field const &field);
	void check_shown(nucrt_field const &field);
	void submit(bool synced);

	emusync &           m_sync;

	nucrt *             m_dev = nullptr;
	nucrt_caps          m_caps = {};
	nucrt_format        m_format = NUCRT_FMT_RGB888;
	bool                m_format_auto = true;
	int                 m_reopen = 0;

	modeline            m_requested = {};           // what switchres last asked for
	bool                m_mode_set = false;
	bool                m_fallback = false;
	bool                m_interlace = false;
	bool                m_bilinear = false;
	int                 m_width = FALLBACK_MODE.hactive;
	int                 m_height = FALLBACK_MODE.vactive;
	float               m_pixel_aspect = 1.0;
	uint64_t            m_field_ns = 0;
	double              m_line_ns = 0;
	uint64_t            m_realtime_ns = 0;

	nucrt_field         m_newest = {};              // may not have reached its active lines
	nucrt_field         m_passed = {};              // has
	bool                m_have_newest = false;
	bool                m_have_passed = false;

	uint32_t            m_sent_field = 0;           // the last one a frame was sent for
	uint32_t            m_sent_frame = 0;           // its number
	int                 m_behind[2] = { 0, 0 };     // reports in a row of an older frame, by parity
	int64_t             m_sent_ahead = 0;           // ns from then to its first line
	uint32_t            m_overrun_field = 0;        // no margin would have saved it
	double              m_margin = 1.0;             // ms
	double              m_margin_min = MARGIN_FLOOR;
	double              m_margin_floor = MARGIN_FLOOR;

	std::vector<uint32_t> m_bitmap;

	// totals for the log
	uint64_t            m_frames_sent = 0;
	uint64_t            m_frames_busy = 0;
	uint64_t            m_frames_late = 0;
	uint64_t            m_lines_late = 0;
	uint64_t            m_frames_overrun = 0;
	uint64_t            m_frames_behind = 0;
	uint64_t            m_frames_deferred = 0;
	uint64_t            m_frames_skipped = 0;
};


//============================================================
//  device
//============================================================

int renderer_nucrt::create()
{
	// a board shows one picture
	if (window().index() != 0)
		return 0;

	char const *const format = options().nucrt_format();
	m_format_auto = !strcmp(format, OSDOPTVAL_AUTO);
	if (!strcmp(format, "rgb565"))
		m_format = NUCRT_FMT_RGB565;
	else if (!m_format_auto && strcmp(format, "rgb888"))
	{
		osd_printf_error("nucrt: unknown -nucrt_format %s (use auto, rgb888 or rgb565)\n", format);
		return 1;
	}

	// only the library knows what the options are
	char message[MESSAGE_SIZE] = "";
	int const err = nucrt_check_options(options().nucrt_options(), message, sizeof(message));
	if (err)
	{
		osd_printf_error("nucrt: -nucrt_options: %s\n", message[0] ? message : nucrt_strerror(err));
		return 1;
	}

	m_margin = std::clamp<double>(options().nucrt_margin(), 0.0, MARGIN_CAP);
	m_margin_min = std::min(m_margin, MARGIN_FLOOR);
	m_margin_floor = m_margin_min;

	return open_device() ? 0 : 1;
}

renderer_nucrt::~renderer_nucrt()
{
	if (m_frames_sent)
	{
		osd_printf_verbose("nucrt: %d frames sent, %d dropped because the link was busy\n", m_frames_sent, m_frames_busy);
		osd_printf_verbose("nucrt: %d fields had late lines (%d lines), %d of them because emulation ran past the first line; final margin %.2f ms\n",
				m_frames_late, m_lines_late, m_frames_overrun, m_margin);
		osd_printf_verbose("nucrt: %d fields showed an older frame than the one sent for them, %d frames appeared a field or more late, %d frames skipped\n", m_frames_behind, m_frames_deferred, m_frames_skipped);
		nucrt_status status;
		if (m_dev && !nucrt_get_status(m_dev, &status))
			osd_printf_verbose("nucrt: clock %+.2f ppm, within %.0f us; %d events missed, %d bad blocks\n",
					status.clock_ppm, status.clock_error_ns / 1e3, status.events_missed, status.blocks_bad);
	}
	close_device();
}

bool renderer_nucrt::open_device()
{
	char const *const serial = options().nucrt_serial();
	int err = nucrt_open(strcmp(serial, OSDOPTVAL_AUTO) ? serial : nullptr, &m_dev);
	if (err)
	{
		m_dev = nullptr;
		if (!m_reopen)
			osd_printf_error("nucrt: can't open the board: %s\n", nucrt_strerror(err));
		return false;
	}

	err = nucrt_get_caps(m_dev, &m_caps);
	if (err)
	{
		osd_printf_error("nucrt: can't read the board's limits: %s\n", nucrt_strerror(err));
		nucrt_close(m_dev);
		m_dev = nullptr;
		return false;
	}

	osd_printf_verbose("nucrt: firmware %d, gateware %d, link %d Mbit/s, pixel clock %.3f-%.3f MHz, line rate %.2f-%.2f kHz\n",
			m_caps.firmware, m_caps.gateware, m_caps.link_mbps,
			m_caps.pclock_min / 1e6, m_caps.pclock_max / 1e6, m_caps.hfreq_min / 1e3, m_caps.hfreq_max / 1e3);

	// The board drops these when it is closed, and what isn't named keeps its
	// saved value. They have to be in place before the first mode.
	char text[MESSAGE_SIZE] = "";
	err = nucrt_set_options(m_dev, options().nucrt_options(), NUCRT_THIS_SESSION, text, sizeof(text));
	if (err)
	{
		if (!m_reopen)
			osd_printf_error("nucrt: can't set -nucrt_options: %s\n", text[0] ? text : nucrt_strerror(err));
		nucrt_close(m_dev);
		m_dev = nullptr;
		return false;
	}
	err = nucrt_get_options(m_dev, NUCRT_IN_USE, text, sizeof(text));
	osd_printf_verbose("nucrt: board options in use: %s\n", err ? nucrt_strerror(err) : text);

	m_sync.set_timing_source([this] () { return register_field(); });
	return true;
}

void renderer_nucrt::close_device()
{
	if (m_realtime_ns)
	{
		emusync::osd_set_realtime(0);
		m_realtime_ns = 0;
	}
	if (m_dev)
	{
		m_sync.set_timing_source(nullptr);
		m_sync.set_fullscreen(false);
		nucrt_close(m_dev);
		m_dev = nullptr;
	}
	m_mode_set = false;
}

void renderer_nucrt::device_lost()
{
	osd_printf_error("nucrt: the board was unplugged\n");

	// without field times, MAME has to go back to its own throttling
	close_device();
	m_reopen = REOPEN_FRAMES;
}

// Returns true on success
bool renderer_nucrt::check(int err, const char *what)
{
	if (err >= 0)
		return true;
	if (err == NUCRT_E_GONE)
		device_lost();
	else
		osd_printf_verbose("nucrt: %s: %s\n", what, nucrt_strerror(err));
	return false;
}


//============================================================
//  modes
//============================================================

display_manager *renderer_nucrt::display() const
{
#if defined(OSD_WINDOWS)
	auto &osd = downcast<windows_osd_interface &>(window().machine().osd());
#else
	auto &osd = downcast<sdl_osd_interface &>(window().machine().osd());
#endif
	return osd.switchres()->switchres().display(window().index());
}

int renderer_nucrt::try_mode(nucrt_mode &mode, nucrt_mode_result &result)
{
	mode.format = m_format;
	int err = nucrt_set_mode(m_dev, &mode, &result);

	// 16-bit pixels need two thirds of the bandwidth and memory
	if (m_format_auto && (err == NUCRT_E_BANDWIDTH || err == NUCRT_E_FRAME_SIZE || err == NUCRT_E_OUTPUT))
	{
		nucrt_mode_result result16 = {};
		mode.format = NUCRT_FMT_RGB565;
		if (!nucrt_set_mode(m_dev, &mode, &result16))
		{
			osd_printf_verbose("nucrt: using 16-bit colour: %s\n", result.message);
			result = result16;
			return 0;
		}
	}
	return err;
}

bool renderer_nucrt::set_mode(modeline const &mode)
{
	nucrt_mode m = {};
	m.size       = sizeof(m);
	m.pclock_num = mode.pclock;
	m.pclock_den = 1;
	m.hactive    = mode.hactive;
	m.hbegin     = mode.hbegin;
	m.hend       = mode.hend;
	m.htotal     = mode.htotal;
	m.vactive    = mode.vactive;
	m.vbegin     = mode.vbegin;
	m.vend       = mode.vend;
	m.vtotal     = mode.vtotal;
	m.interlace  = mode.interlace ? 1 : 0;
	m.hsync_positive = mode.hsync ? 1 : 0;
	m.vsync_positive = mode.vsync ? 1 : 0;

	nucrt_mode_result result = {};
	int const err = try_mode(m, result);
	if (err == NUCRT_E_GONE)
	{
		device_lost();
		return false;
	}
	if (err)
	{
		osd_printf_error("nucrt: mode %dx%d%s refused: %s\n", mode.hactive, mode.vactive, mode.interlace ? "i" : "p",
				result.message[0] ? result.message : nucrt_strerror(err));
		return false;
	}

	double const pclock = result.pclock_den ? double(result.pclock_num) / result.pclock_den : double(mode.pclock);
	double const frame_ns = 1e9 * mode.htotal * mode.vtotal / pclock;

	m_mode_set = true;
	m_interlace = m.interlace;
	m_width = mode.hactive;
	m_height = mode.vactive;
	m_line_ns = frame_ns / mode.vtotal;
	m_field_ns = std::llround(m_interlace ? frame_ns / 2 : frame_ns);

	display_manager *const disp = display();
	m_bilinear = options().autofilter() && disp && disp->is_stretched();
	double const aspect = disp ? disp->monitor_aspect() : 4.0 / 3.0;
	m_pixel_aspect = aspect / (double(m_width) / m_height);

	osd_printf_verbose("nucrt: %dx%d%s, %.6f MHz, %.4f fields per second, %d-bit\n",
			m_width, m_height, m_interlace ? "i" : "p", pclock / 1e6, 1e9 / m_field_ns, m.format == NUCRT_FMT_RGB565 ? 16 : 24);

	// start timing afresh, with enough fields to know the phase
	m_sync.reset();
	m_sync.set_fullscreen(true);
	m_sync.set_vratio(m_height, mode.vtotal);
	m_sync.set_interlace(m_interlace);
	m_have_newest = m_have_passed = false;
	m_sent_frame = 0;
	m_behind[0] = m_behind[1] = 0;

	nucrt_field field = {};
	nucrt_last_field(m_dev, &field);    // fails if none has been reported yet
	for (int i = 0; m_dev && i < 3; i++)
		if (check(nucrt_wait_field(m_dev, field.field, 100, &field), "waiting for a field"))
			register_field();
	return m_dev != nullptr;
}

// Follow whatever switchres has selected
void renderer_nucrt::update_mode()
{
	display_manager *const disp = display();
	modeline *const selected = disp ? disp->selected_mode() : nullptr;
	modeline const &wanted = selected ? *selected : FALLBACK_MODE;

	if (m_mode_set && !modeline_is_different(const_cast<modeline *>(&wanted), &m_requested))
		return;

	m_requested = wanted;
	m_fallback = false;
	if (set_mode(wanted) || !m_dev)
		return;

	// The game no longer matches the refresh rate, so it can't be synced to it
	m_fallback = true;
	if (!set_mode(FALLBACK_MODE) && m_dev)
	{
		osd_printf_error("nucrt: the board refused 640x480 interlaced too, so there is no picture\n");
		m_mode_set = true;      // don't try again until switchres picks another mode
		m_field_ns = 0;
	}
}


//============================================================
//  timing
//============================================================

// Called by emusync: tell it when the last field's active lines began
bool renderer_nucrt::register_field()
{
	if (!m_dev)
		return false;

	nucrt_field field;
	if (nucrt_last_field(m_dev, &field))
		return false;

	if (!m_have_newest || field.field != m_newest.field)
	{
		// The report arrives at the blank before the active lines, so
		// normally it is the one before that has passed
		if (m_have_newest)
		{
			m_passed = m_newest;
			m_have_passed = true;
		}
		m_newest = field;
		m_have_newest = true;
		adjust_margin(field);
		check_shown(field);
	}

	if (m_newest.active_ns <= nucrt_now())
	{
		m_passed = m_newest;
		m_have_passed = true;
	}

	if (!m_have_passed)
		return false;

	m_sync.register_vblank_in_ns(m_passed.field, m_passed.active_ns);
	return true;
}

// Widen the margin after late lines, and narrow it slowly while there are
// none. The floor remembers what was too narrow, so that it isn't tried
// again every few seconds.
void renderer_nucrt::adjust_margin(nucrt_field const &field)
{
	if (field.late_lines)
	{
		m_frames_late++;
		m_lines_late += field.late_lines;
		if (field.field - 1 == m_sent_field)
		{
			if (m_sent_ahead < 0)
				m_frames_overrun++;
			osd_printf_verbose("nucrt: field %d had %d late lines: sent %.2f ms before its first line with a margin of %.2f, first data at line %d\n",
					m_sent_field, field.late_lines, m_sent_ahead / 1e6, m_margin, field.first_data_line);
		}
		else
			osd_printf_verbose("nucrt: field %d had %d late lines, and the next frame sent was for field %d\n", field.field - 1, field.late_lines, m_sent_field);

		// the report is about the field before
		if (field.field - 1 != m_overrun_field)
		{
			m_margin_floor = std::min(m_margin + 0.1, MARGIN_CAP);
			m_margin = std::min(m_margin + MARGIN_STEP, MARGIN_CAP);
		}
	}
	else
	{
		m_margin_floor -= (m_margin_floor - m_margin_min) * 0.00005;
		m_margin -= (m_margin - m_margin_floor) * 0.002;
	}
	m_sync.set_fd_margin(m_margin);
}

// The board shows one new frame per field. If two are waiting, the older one
// goes first and every later frame queues behind it, a whole field late for
// good. No lines are late then, so compare the frame numbers instead.
void renderer_nucrt::check_shown(nucrt_field const &field)
{
	// the report is about the field before
	uint32_t const shown_in = field.field - 1;
	if (field.fields_late)
	{
		m_frames_deferred++;
		osd_printf_verbose("nucrt: a frame appeared in field %d, %d fields late\n", shown_in, field.fields_late);
	}

	if (!m_sent_frame || shown_in != m_sent_field)
		return;

	int &behind = m_behind[m_interlace ? shown_in & 1 : 0];
	if (field.shown_frame && int32_t(field.shown_frame - m_sent_frame) < 0)
	{
		m_frames_behind++;
		behind++;
	}
	else
		behind = std::min(behind, 0);
}

// Normal threads wake milliseconds late, on macOS at least. Loading can keep
// the thread busy for seconds, which would make the system demote it, so wait
// until the game is running.
void renderer_nucrt::update_realtime()
{
	if (m_field_ns && m_field_ns != m_realtime_ns && window().machine().phase() == machine_phase::RUNNING)
	{
		if (!emusync::osd_set_realtime(m_field_ns))
			osd_printf_verbose("nucrt: no real-time scheduling, so frames may arrive late\n");
		m_realtime_ns = m_field_ns;
	}
}


//============================================================
//  drawing
//============================================================

render_primitive_list *renderer_nucrt::get_primitives()
{
	if (!m_dev && m_reopen && !--m_reopen)
	{
		m_reopen = REOPEN_FRAMES;
		if (open_device())
		{
			osd_printf_info("nucrt: the board is back\n");
			m_reopen = 0;
		}
	}

	if (m_dev)
		update_mode();

	window().target()->set_bounds(m_width, m_height, m_pixel_aspect);
	return &window().target()->get_primitives();
}

int renderer_nucrt::draw(const int update)
{
	if (!m_dev || !m_mode_set)
		return 0;

	update_realtime();

	m_bitmap.resize(size_t(m_width) * m_height);
	window().m_primlist->acquire_lock();
	if (m_bilinear)
		software_renderer<uint32_t, 0,0,0, 16,8,0, false, true>::draw_primitives(*window().m_primlist, m_bitmap.data(), m_width, m_height, m_width);
	else
		software_renderer<uint32_t, 0,0,0, 16,8,0, false, false>::draw_primitives(*window().m_primlist, m_bitmap.data(), m_width, m_height, m_width);
	window().m_primlist->release_lock();

	// Drawing counts as emulation time, because it delays the frame as much
	if (m_fallback)
		m_sync.set_sync_refresh(false);
	bool const synced = m_sync.handle_throttle() && window().machine().video().throttled();
	m_sync.predraw_sync();
	submit(synced);

	// Handling window events can take over 10 ms on macOS while the mouse
	// pointer is over the window. Do it now, while there is time to spare, so
	// that little is left for the update just before the next frame is emulated.
	window().machine().osd().input_update(false);

	m_sync.postdraw_sync();

	// Never go a whole second without sleeping, or macOS takes real-time
	// scheduling away
	emusync::osd_realtime_yield();

	return 0;
}

void renderer_nucrt::submit(bool synced)
{
	int const pitch = m_width * 4;
	uint8_t const *const pixels = reinterpret_cast<uint8_t const *>(m_bitmap.data());

	uint32_t field;
	int32_t line;
	int err = nucrt_raster_at(m_dev, nucrt_now(), &field, &line);
	if (err == NUCRT_E_NOTREADY)
		return;
	if (!check(err, "beam position"))
		return;

	if (!synced)
	{
		// The game runs at its own speed, so show whole frames only
		err = nucrt_submit(m_dev, pixels, pitch, NUCRT_SRC_XRGB8888, NUCRT_QUEUE, 0, nullptr);
	}
	else
	{
		// A field begins at its blank, so this is normally the field about to
		// be drawn. If emulation ran a little over, the rest of the field can
		// still be new. If it ran over by a lot, aim for the next one.
		int const field_lines = m_interlace ? m_height / 2 : m_height;
		if (line >= field_lines / 2)
			field++;

		// Leave a field without a new frame rather than fall behind for good
		int &behind = m_behind[m_interlace ? field & 1 : 0];
		if ((m_sent_frame && int32_t(field - m_sent_field) <= 0) || behind >= 2)
		{
			if (behind >= 2)
				behind = -2;    // give the next reports time to show it
			m_frames_skipped++;
			return;
		}

		uint64_t active;
		if (!nucrt_time_of(m_dev, field, 0, &active))
		{
			m_sent_field = field;
			m_sent_ahead = int64_t(active - nucrt_now());
		}

		// One frame that took far too long says nothing about the margin
		if (line * m_line_ns > MARGIN_CAP * 1e6)
			m_overrun_field = field;

		if (m_interlace)
		{
			int const second = (m_newest.second_field ? 1 : 0) ^ ((field - m_newest.field) & 1);
			err = nucrt_submit_field(m_dev, pixels + second * pitch, pitch * 2, NUCRT_SRC_XRGB8888, NUCRT_JIT, field, second, &m_sent_frame);
		}
		else
			err = nucrt_submit(m_dev, pixels, pitch, NUCRT_SRC_XRGB8888, NUCRT_JIT, field, &m_sent_frame);
	}

	if (err == NUCRT_E_BUSY)
		m_frames_busy++;
	else if (check(err, "sending a frame"))
		m_frames_sent++;
}


//============================================================
//  module
//============================================================

class video_nucrt : public osd_module, public render_module
{
public:
	video_nucrt() : osd_module(OSD_RENDERER_PROVIDER, "nucrt") { }

	virtual int init(osd_interface &osd, osd_options const &options) override { return 0; }

	virtual std::unique_ptr<osd_renderer> create(osd_window &window) override
	{
		return std::make_unique<renderer_nucrt>(window);
	}

protected:
	virtual unsigned flags() const override { return FLAG_INTERACTIVE; }
};

} // anonymous namespace

} // namespace osd

#else // defined(USE_NUCRT)

namespace osd { namespace { MODULE_NOT_SUPPORTED(video_nucrt, OSD_RENDERER_PROVIDER, "nucrt") } }

#endif // defined(USE_NUCRT)


MODULE_DEFINITION(RENDERER_NUCRT, osd::video_nucrt)
