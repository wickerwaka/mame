// license:BSD-3-Clause
// copyright-holders:Antonio Giner, intealls, Martin Donlon
//============================================================
//
//  emusync_macosx.cpp - macOS raster synchronization
//
//============================================================

#include "emu.h"
#include "emusync.h"

#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>

#include <algorithm>


//============================================================
//  macOS gives no access to the raster of its own displays
//============================================================

bool emusync::osd_init(uint64_t monitor_handle, std::function<bool(void)> get_vblank_timestamp_external, std::function<uint64_t(void)> get_frame_counter_external)
{
	return false;
}

void emusync::osd_deinit()
{
}

bool emusync::get_vblank_timestamp_default()
{
	return false;
}


//============================================================
//  ns_to_mach
//============================================================

static uint64_t ns_to_mach(uint64_t ns)
{
	mach_timebase_info_data_t timebase;
	mach_timebase_info(&timebase);
	return ns * timebase.denom / timebase.numer;
}


//============================================================
//  emusync::osd_set_realtime
//
//  A normal thread typically wakes 3 to 5 ms late, and a
//  time-constraint one within 0.1 ms. If such a thread goes
//  about a second without blocking, and busy waiting does not
//  count as blocking, macOS drops it to the lowest priority for
//  a second or two. So call osd_realtime_yield every frame.
//============================================================

bool emusync::osd_set_realtime(uint64_t period_ns)
{
	thread_port_t const thread = mach_thread_self();
	kern_return_t result;

	if (period_ns)
	{
		thread_time_constraint_policy_data_t policy;
		policy.period      = ns_to_mach(period_ns);
		policy.computation = ns_to_mach(std::min<uint64_t>(period_ns * 6 / 10, 45'000'000));
		policy.constraint  = ns_to_mach(period_ns * 95 / 100);
		policy.preemptible = 1;
		result = thread_policy_set(thread, THREAD_TIME_CONSTRAINT_POLICY, (thread_policy_t)&policy, THREAD_TIME_CONSTRAINT_POLICY_COUNT);
	}
	else
	{
		thread_standard_policy_data_t policy = {};
		result = thread_policy_set(thread, THREAD_STANDARD_POLICY, (thread_policy_t)&policy, THREAD_STANDARD_POLICY_COUNT);
	}

	mach_port_deallocate(mach_task_self(), thread);
	return result == KERN_SUCCESS;
}


//============================================================
//  emusync::osd_realtime_yield
//============================================================

void emusync::osd_realtime_yield()
{
	mach_wait_until(mach_absolute_time() + ns_to_mach(20'000));
}
