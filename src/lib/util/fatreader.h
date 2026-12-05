// license:BSD-3-Clause
// copyright-holders:David Kroeker
/***************************************************************************

    fatreader.h

    Read-only FAT12/16/32 and exFAT filesystem reader

    Lists directories and loads files from a FAT or exFAT volume that
    starts at the beginning of the medium or in the first partition of an
    MBR partition table.  The medium is read through a callback, so it can
    be an image file, a hard disk or anything else addressed by byte
    offset.  Long file names are kept to 7-bit ASCII.

***************************************************************************/
#ifndef MAME_LIB_UTIL_FATREADER_H
#define MAME_LIB_UTIL_FATREADER_H

#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>


namespace util {

class fat_reader
{
public:
	struct entry
	{
		std::string short_name;     // 8.3 as "NAME.EXT" (FAT); long name on exFAT
		std::string long_name;      // long name, or the 8.3 name when there is none
		bool is_dir = false;
		uint32_t cluster = 0;
		uint64_t size = 0;
		bool contiguous = false;    // exFAT NoFatChain
	};

	// reads length bytes at offset into buffer; false on failure
	using read_func = std::function<bool (uint64_t offset, void *buffer, uint32_t length)>;

	// a file or directory larger than this isn't read (a damaged entry
	// could otherwise ask for the whole medium)
	static constexpr uint64_t MAX_READ = 256 << 20;

	bool mount(read_func read);
	void unmount() { m_type = NONE; }
	bool mounted() const { return m_type != NONE; }

	// the root directory's cluster (0 = the fixed FAT12/16 root directory)
	uint32_t root() const { return m_root; }

	// a directory's entries, without "." and ".."; pass a directory
	// entry's cluster, size and contiguous flag (exFAT needs them)
	std::vector<entry> list(uint32_t cluster, uint64_t size = 0, bool contiguous = false) const;

	// a file's contents; false on a read error or a damaged chain
	bool load(const entry &e, std::vector<uint8_t> &data) const;

private:
	enum type_t { NONE, FAT12, FAT16, FAT32, EXFAT };

	uint32_t next_cluster(uint32_t cluster) const;
	uint64_t cluster_offset(uint32_t cluster) const { return m_heap + uint64_t(cluster - 2) * m_cluster_size; }
	bool read_chain(uint32_t cluster, uint64_t limit, bool contiguous, std::vector<uint8_t> &data) const;

	read_func m_read;
	type_t m_type = NONE;
	uint64_t m_base = 0;            // partition start
	uint32_t m_bps = 512;
	uint32_t m_cluster_size = 0;
	uint64_t m_fat = 0;             // first FAT
	uint64_t m_heap = 0;            // cluster 2
	uint64_t m_root_dir = 0;        // FAT12/16 fixed root
	uint32_t m_root_entries = 0;
	uint32_t m_root = 0;            // root cluster (0 = fixed FAT12/16 root)
	uint32_t m_clusters = 0;
};

} // namespace util

#endif // MAME_LIB_UTIL_FATREADER_H
