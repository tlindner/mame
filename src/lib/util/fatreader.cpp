// license:BSD-3-Clause
// copyright-holders:David Kroeker
/***************************************************************************

    fatreader.cpp

    Read-only FAT12/16/32 and exFAT filesystem reader

***************************************************************************/

#include "fatreader.h"

#include "multibyte.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <utility>


namespace util {

namespace {

// long names keep 7-bit ASCII; anything else becomes '_'
std::string ucs2_to_ascii(const std::u16string &s)
{
	std::string out;
	for (char16_t c : s)
		out += (c && c < 0x80) ? char(c) : '_';
	return out;
}

} // anonymous namespace


bool fat_reader::mount(read_func read)
{
	m_read = std::move(read);
	m_type = NONE;
	uint8_t sec[512];

	// MBR with a partition table, or a filesystem from sector 0
	m_base = 0;
	if (!m_read(0, sec, 512))
		return false;
	bool const boot0 = (sec[0] == 0xeb || sec[0] == 0xe9) && sec[510] == 0x55 && sec[511] == 0xaa;
	if (!boot0 && sec[510] == 0x55 && sec[511] == 0xaa)
	{
		for (int i = 0; i < 4; i++)
		{
			uint8_t const *const p = &sec[446 + i * 16];
			uint32_t const lba = get_u32le(p + 8);
			if (p[4] && lba)
			{
				m_base = uint64_t(lba) * 512;
				break;
			}
		}
		if (!m_read(m_base, sec, 512))
			return false;
	}

	if (!std::memcmp(&sec[3], "EXFAT   ", 8))
	{
		// sectors of 512 to 4096 bytes, clusters of at most 32 MiB
		uint8_t const bps_shift = sec[108];
		uint8_t const spc_shift = sec[109];
		if (bps_shift < 9 || bps_shift > 12 || (bps_shift + spc_shift) > 25)
			return false;
		m_bps = 1U << bps_shift;
		m_cluster_size = m_bps << spc_shift;
		m_fat = m_base + uint64_t(get_u32le(&sec[80])) * m_bps;
		m_heap = m_base + uint64_t(get_u32le(&sec[88])) * m_bps;
		m_clusters = get_u32le(&sec[92]);
		m_root = get_u32le(&sec[96]);
		if (!m_clusters || m_root < 2 || (m_root - 2) >= m_clusters)
			return false;
		m_type = EXFAT;
		return true;
	}

	m_bps = get_u16le(&sec[11]);
	uint32_t const spc = sec[13];
	uint32_t const reserved = get_u16le(&sec[14]);
	uint32_t const fats = sec[16];
	m_root_entries = get_u16le(&sec[17]);
	uint32_t const total = get_u16le(&sec[19]) ? get_u16le(&sec[19]) : get_u32le(&sec[32]);
	uint32_t const fat_size = get_u16le(&sec[22]) ? get_u16le(&sec[22]) : get_u32le(&sec[36]);
	if (!m_bps || (m_bps & (m_bps - 1)) || !spc || !fats || !fat_size)
		return false;

	uint32_t const root_sectors = (m_root_entries * 32 + m_bps - 1) / m_bps;
	uint32_t const first_data = reserved + fats * fat_size + root_sectors;
	if (total <= first_data)
		return false;
	m_cluster_size = spc * m_bps;
	m_clusters = (total - first_data) / spc;
	m_fat = m_base + uint64_t(reserved) * m_bps;
	m_root_dir = m_base + uint64_t(reserved + fats * fat_size) * m_bps;
	m_heap = m_base + uint64_t(first_data) * m_bps;
	m_type = (m_clusters < 4085) ? FAT12 : (m_clusters < 65525) ? FAT16 : FAT32;
	m_root = (m_type == FAT32) ? get_u32le(&sec[44]) : 0;
	return true;
}

uint32_t fat_reader::next_cluster(uint32_t cluster) const
{
	uint8_t b[4];
	switch (m_type)
	{
	case FAT12:
		if (!m_read(m_fat + cluster + cluster / 2, b, 2))
			return 0;
		{
			uint16_t const v = get_u16le(b);
			uint32_t const next = (cluster & 1) ? (v >> 4) : (v & 0xfff);
			return (next >= 0xff8 || next < 2) ? 0 : next;
		}
	case FAT16:
		if (!m_read(m_fat + cluster * 2, b, 2))
			return 0;
		{
			uint32_t const next = get_u16le(b);
			return (next >= 0xfff8 || next < 2) ? 0 : next;
		}
	case FAT32:
		if (!m_read(m_fat + uint64_t(cluster) * 4, b, 4))
			return 0;
		{
			uint32_t const next = get_u32le(b) & 0x0fff'ffff;
			return (next >= 0x0fff'fff8 || next < 2) ? 0 : next;
		}
	case EXFAT:
		if (!m_read(m_fat + uint64_t(cluster) * 4, b, 4))
			return 0;
		{
			uint32_t const next = get_u32le(b);
			return (next >= 0xffff'fff7 || next < 2) ? 0 : next;
		}
	default:
		return 0;
	}
}

bool fat_reader::read_chain(uint32_t cluster, uint64_t limit, bool contiguous, std::vector<uint8_t> &data) const
{
	data.clear();
	if (limit != ~uint64_t(0) && limit > MAX_READ)
		return false;
	uint32_t guard = m_clusters + 2;
	while (cluster >= 2 && data.size() < limit && guard--)
	{
		if (data.size() >= MAX_READ)
			return false;   // a looped or damaged cluster chain
		size_t const pos = data.size();
		uint32_t const count = uint32_t(std::min<uint64_t>(m_cluster_size, limit - pos));
		data.resize(pos + count);
		if (!m_read(cluster_offset(cluster), &data[pos], count))
			return false;
		cluster = contiguous ? (cluster + 1) : next_cluster(cluster);
	}
	return data.size() >= limit || limit == ~uint64_t(0);
}

bool fat_reader::load(const entry &e, std::vector<uint8_t> &data) const
{
	if (!e.size)
	{
		data.clear();
		return true;
	}
	return read_chain(e.cluster, e.size, e.contiguous, data) && data.size() == e.size;
}

std::vector<fat_reader::entry> fat_reader::list(uint32_t cluster, uint64_t size, bool contiguous) const
{
	std::vector<entry> result;
	std::vector<uint8_t> dir;

	if (m_type == NONE)
		return result;
	if (m_type != EXFAT && cluster == 0)
	{
		dir.resize(m_root_entries * 32);
		if (!m_read(m_root_dir, dir.data(), dir.size()))
			return result;
	}
	else if (contiguous && size)
	{
		if (!read_chain(cluster, size, true, dir))
			return result;
	}
	else
	{
		if (!read_chain(cluster, ~uint64_t(0), false, dir))
			return result;
	}

	if (m_type == EXFAT)
	{
		// file entry 85, stream extension C0, file name entries C1
		for (size_t i = 0; i + 32 <= dir.size(); i += 32)
		{
			uint8_t const *const e = &dir[i];
			if (e[0] == 0x00)
				break;
			if (e[0] != 0x85)
				continue;
			uint8_t const secondaries = e[1];
			uint16_t const attr = get_u16le(e + 4);
			// a file has a stream extension entry and at least one name entry
			if (secondaries < 2 || (i + (secondaries + 1) * 32) > dir.size() || dir[i + 32] != 0xc0)
				continue;
			uint8_t const *const s = &dir[i + 32];
			entry ent;
			ent.is_dir = attr & 0x10;
			ent.contiguous = s[1] & 0x02;
			ent.cluster = get_u32le(s + 20);
			ent.size = get_u64le(s + 24);
			uint8_t const name_len = s[3];
			std::u16string name;
			for (uint32_t n = 2; n <= secondaries && name.size() < name_len; n++)
			{
				uint8_t const *const f = &dir[i + n * 32];
				if (f[0] != 0xc1)
					break;
				for (int c = 0; c < 15 && name.size() < name_len; c++)
					name += char16_t(get_u16le(f + 2 + c * 2));
			}
			ent.long_name = ucs2_to_ascii(name);
			ent.short_name = ent.long_name;
			result.push_back(std::move(ent));
			i += secondaries * 32;
		}
		return result;
	}

	std::u16string lfn;
	for (size_t i = 0; i + 32 <= dir.size(); i += 32)
	{
		uint8_t const *const e = &dir[i];
		if (e[0] == 0x00)
			break;
		if (e[0] == 0xe5)
		{
			lfn.clear();
			continue;
		}
		if (e[11] == 0x0f)
		{
			// long name pieces come last part first
			std::u16string part;
			static constexpr int LFN_OFFSETS[] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };
			for (int o : LFN_OFFSETS)
			{
				char16_t const c = get_u16le(e + o);
				if (c == 0 || c == 0xffff)
					break;
				part += c;
			}
			if (e[0] & 0x40)
				lfn = part;
			else
				lfn = part + lfn;
			continue;
		}
		if (e[11] & 0x08)
		{
			lfn.clear();
			continue;   // volume label
		}

		std::string name(reinterpret_cast<const char *>(e), 8);
		std::string ext(reinterpret_cast<const char *>(e + 8), 3);
		name.erase(name.find_last_not_of(' ') + 1);
		ext.erase(ext.find_last_not_of(' ') + 1);
		if (!name.empty() && uint8_t(name[0]) == 0x05)
			name[0] = char(0xe5);
		if (name == "." || name == "..")
		{
			lfn.clear();
			continue;
		}

		entry ent;
		ent.short_name = ext.empty() ? name : (name + "." + ext);
		if (!lfn.empty())
		{
			ent.long_name = ucs2_to_ascii(lfn);
		}
		else
		{
			// Windows NT case bits: 0x08 lowercase name, 0x10 lowercase extension
			std::string n = name, x = ext;
			if (e[12] & 0x08)
				std::transform(n.begin(), n.end(), n.begin(), [] (char c) { return char(std::tolower(uint8_t(c))); });
			if (e[12] & 0x10)
				std::transform(x.begin(), x.end(), x.begin(), [] (char c) { return char(std::tolower(uint8_t(c))); });
			ent.long_name = x.empty() ? n : (n + "." + x);
		}
		lfn.clear();
		ent.is_dir = e[11] & 0x10;
		ent.cluster = ((m_type == FAT32) ? (uint32_t(get_u16le(e + 20)) << 16) : 0) | get_u16le(e + 26);
		ent.size = get_u32le(e + 28);
		result.push_back(std::move(ent));
	}
	return result;
}

} // namespace util
