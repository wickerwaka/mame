// license:BSD-3-Clause
// copyright-holders:Antonio Giner, intealls
//============================================================
//
//  emusync_macosx.cpp - macOS raster synchronization
//
//============================================================

#include "emu.h"
#include "emusync.h"

bool emusync::osd_init(uint64_t, std::function<bool(void)>, std::function<uint64_t(void)>)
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
