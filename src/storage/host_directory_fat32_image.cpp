#include "host_directory_fat32_image.h"

#include "fat_volume_layout.h"
#include "../peripherals/compactflash/compactflash_fat_common.h"

#include <cerfcore/core/byte_order.h>
#include <cerfcore/core/host_file_bytes.h>
#include <cerfcore/core/host_fs_path.h>
#include <cerfcore/core/utf16.h>
#include <cerfcore/platform/host_path_name.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <deque>
#include <filesystem>
#include <system_error>

namespace cerfcore {

namespace {

constexpr uint32_t kBytesPerSec = 512u;
constexpr uint32_t kSecPerClus  = 1u;        /* 512-byte clusters, matching CompactFlashFat32Builder */
constexpr uint32_t kReserved    = 32u;       /* FAT32 reserved sectors */
constexpr uint32_t kNumFats     = 2u;
constexpr uint32_t kRootClus    = 2u;
constexpr uint32_t kMinClusters = 66000u;    /* > 65525 -> valid FAT32 */
constexpr uint32_t kEoc         = 0x0FFFFFFFu;
constexpr uint8_t  kAttrDirectory = 0x10u;
constexpr uint8_t  kAttrArchive   = 0x20u;
constexpr uint8_t  kAttrVolumeId  = 0x08u;

/* mspart.dll (the WinCE storage-manager partition driver) only ever
   creates a "PartN"/"DSKn:" device for a partition table entry whose
   type byte it recognizes (confirmed by decompiling it: it walks a
   fixed partition-table list checking for FAT type codes 0x01/0x04/
   0x06/0x0B/0x0C/0x0E, and the 0xAA55 signature at +0x1FE) - a bare
   FAT32 volume with no MBR at LBA0 at all produces zero recognized
   entries, so no store is ever created for the guest to open, no
   matter how valid the FAT32 content itself is. This is the fix for a
   real chevy_mylink boot symptom (BYOMLoader's "IseMMCMount->
   OpenStore() is failed") - same single-partition, whole-cylinder-
   aligned MBR layout compactflash_fat16.cpp already uses for its own
   FAT16 cards, with 0x0C (FAT32, LBA) as the partition type. */
constexpr uint32_t kPartStart   = 63u;
constexpr uint32_t kPartType    = 0x0Cu;
constexpr uint32_t kSecPerTrack = 63u;
constexpr uint32_t kHeads       = 16u;

/* MBR CHS byte-pack: [head][sector | cyl[9:8]][cyl[7:0]], cyl clamped to
   10 bits - same packing compactflash_fat16.cpp's own PackChs uses. */
void PackChs(uint32_t lba, uint8_t out[3]) {
    uint32_t c = lba / (kSecPerTrack * kHeads);
    const uint32_t rem = lba % (kSecPerTrack * kHeads);
    uint32_t h = rem / kSecPerTrack;
    uint32_t s = rem % kSecPerTrack + 1;
    if (c > 1023) { c = 1023; h = kHeads - 1; s = kSecPerTrack; }
    out[0] = static_cast<uint8_t>(h);
    out[1] = static_cast<uint8_t>((s & 0x3F) | ((c >> 8) << 6));
    out[2] = static_cast<uint8_t>(c & 0xFF);
}

struct FatNode {
    std::u16string       name;
    uint8_t               sfn[11] = {};
    uint8_t               ntres   = 0;
    uint32_t              lfn_count = 0;
    bool                  is_dir = false;
    uint32_t              first_clus = 0;
    uint32_t              clusters   = 0;   /* files: data clusters; dirs: own-table clusters */
    uint32_t              size       = 0;   /* files only; always 0 for a directory */
    std::vector<uint8_t>  data;             /* files only */
    std::vector<FatNode>  children;         /* dirs only */
};

uint32_t DirEntryCount(const FatNode& dir, bool is_root) {
    uint32_t n = is_root ? 1u : 2u;  /* root: volume label; else: dot + dotdot */
    for (const auto& c : dir.children) n += c.lfn_count + 1u;
    return n;
}

uint32_t ClustersForEntries(uint32_t entry_count) {
    return std::max<uint32_t>(1u, (entry_count * 32u + kBytesPerSec * kSecPerClus - 1u) /
                                      (kBytesPerSec * kSecPerClus));
}

/* Short-name collision scope is one FAT directory, covering both file and
   subdirectory children together (Microsoft FAT32 spec: short names are
   unique within one directory regardless of entry type) - distinct from
   cf_fat::CollectEntries, which only ever sees a flat list of files. */
void AssignShortNames(std::vector<FatNode>& children) {
    std::vector<std::array<uint8_t, 11>> used;
    auto taken = [&](const uint8_t* s) {
        for (const auto& u : used) if (std::memcmp(u.data(), s, 11) == 0) return true;
        return false;
    };
    int index = 1;
    for (auto& c : children) {
        cf_fat::ShortName sn = cf_fat::MakeShortName(c.name, index);
        if (taken(sn.sfn)) {
            cf_fat::MakeMangledSfn(c.name, index, sn.sfn);
            sn.ntres = 0;
            sn.needs_lfn = true;
        }
        ++index;
        std::memcpy(c.sfn, sn.sfn, 11);
        c.ntres = sn.ntres;
        c.lfn_count = sn.needs_lfn ? cf_fat::LfnSlotCount(c.name) : 0u;
        std::array<uint8_t, 11> a{};
        std::memcpy(a.data(), sn.sfn, 11);
        used.push_back(a);
    }
}

bool WalkDirectory(const std::filesystem::path& dir_path, FatNode& node, bool is_root,
                   std::string& error) {
    node.is_dir = true;
    std::vector<std::filesystem::directory_entry> listed;
    std::error_code ec;
    for (const auto& de : std::filesystem::directory_iterator(dir_path, ec)) listed.push_back(de);
    if (ec) {
        error = "cannot list directory " + dir_path.string() + ": " + ec.message();
        return false;
    }
    std::sort(listed.begin(), listed.end(),
             [](const auto& a, const auto& b) { return a.path().filename() < b.path().filename(); });

    for (const auto& de : listed) {
        const bool is_dir = de.is_directory(ec);
        const bool is_file = !ec && de.is_regular_file(ec);
        if (!is_dir && !is_file) continue;  /* skip symlinks, devices, sockets, etc. */

        FatNode child;
        child.name = Utf8ToUtf16(host_platform::HostPathDisplayName(de.path().string()));
        if (is_dir) {
            if (!WalkDirectory(de.path(), child, false, error)) return false;
        } else {
            if (!TryReadHostFileBytes(de.path().string(), child.data)) {
                error = "cannot read " + de.path().string();
                return false;
            }
            child.size = static_cast<uint32_t>(child.data.size());
            child.clusters = child.data.empty()
                                 ? 0u
                                 : (child.size + kBytesPerSec * kSecPerClus - 1u) /
                                       (kBytesPerSec * kSecPerClus);
        }
        node.children.push_back(std::move(child));
    }

    AssignShortNames(node.children);
    node.clusters = ClustersForEntries(DirEntryCount(node, is_root));
    return true;
}

void AssignClusterNumbers(FatNode& root, uint32_t& next_cluster) {
    std::deque<FatNode*> queue{&root};
    while (!queue.empty()) {
        FatNode* dir = queue.front();
        queue.pop_front();
        for (auto& child : dir->children) {
            if (child.clusters == 0u) { child.first_clus = 0u; continue; }
            child.first_clus = next_cluster;
            next_cluster += child.clusters;
            if (child.is_dir) queue.push_back(&child);
        }
    }
}

void WriteFatChain(uint8_t* fat0, uint32_t fat_sectors, uint32_t first_clus, uint32_t clusters) {
    auto set_fat = [&](uint32_t clus, uint32_t val) {
        cerf::le::Put32(fat0 + clus * 4u, val);
        cerf::le::Put32(fat0 + fat_sectors * kBytesPerSec + clus * 4u, val);
    };
    for (uint32_t c = 0; c < clusters; ++c)
        set_fat(first_clus + c, c + 1u < clusters ? first_clus + c + 1u : kEoc);
}

void EmitDotEntry(uint8_t* dir, const char name[11], uint32_t first_clus) {
    std::memcpy(dir, name, 11);
    dir[11] = kAttrDirectory;
    cerf::le::Put16(dir + 20, static_cast<uint16_t>(first_clus >> 16));
    cerf::le::Put16(dir + 26, static_cast<uint16_t>(first_clus & 0xFFFFu));
    cerf::le::Put32(dir + 28, 0u);
}

void WriteDirectoryTable(uint8_t* image, uint32_t data_start, uint32_t clus_bytes,
                         const FatNode& dir, bool is_root, uint32_t parent_first_clus,
                         const std::string& volume_label) {
    uint8_t* out = image + data_start + (dir.first_clus - kRootClus) * clus_bytes;
    if (is_root) {
        uint8_t label[11];
        std::memset(label, ' ', 11);
        std::memcpy(label, volume_label.data(), std::min<size_t>(11, volume_label.size()));
        std::memcpy(out, label, 11);
        out[11] = kAttrVolumeId;
        out += 32;
    } else {
        EmitDotEntry(out, ".          ", dir.first_clus);
        out += 32;
        EmitDotEntry(out, "..         ", parent_first_clus);
        out += 32;
    }
    for (const auto& c : dir.children)
        out = cf_fat::EmitFileDir(out, c.name, c.sfn, c.lfn_count, c.ntres, c.first_clus, c.size,
                                  c.is_dir ? kAttrDirectory : kAttrArchive);

    for (const auto& c : dir.children) {
        if (c.is_dir) {
            WriteDirectoryTable(image, data_start, clus_bytes, c, false, dir.first_clus,
                                volume_label);
        } else if (!c.data.empty()) {
            std::memcpy(image + data_start + (c.first_clus - kRootClus) * clus_bytes,
                        c.data.data(), c.data.size());
        }
    }
}

}  /* namespace */

bool HostDirectoryFat32Image::Build(const std::string& root_dir, const std::string& volume_label,
                                    std::string& error) {
    const std::filesystem::path root_path = HostFsPath(root_dir);
    FatNode root;
    if (!WalkDirectory(root_path, root, /*is_root=*/true, error)) return false;

    root.first_clus = kRootClus;
    uint32_t next_cluster = kRootClus + root.clusters;
    AssignClusterNumbers(root, next_cluster);
    const uint32_t used_clusters = next_cluster - kRootClus;

    const uint32_t data_clusters = std::max(used_clusters, kMinClusters);
    const uint32_t fat_entries   = data_clusters + 2u;
    const uint32_t fat_sectors   = (fat_entries * 4u + kBytesPerSec - 1u) / kBytesPerSec;
    const uint32_t vol_sectors   = kReserved + kNumFats * fat_sectors + data_clusters * kSecPerClus;
    /* Whole-cylinder card size: else CE's FATFS/partition driver derives
       fewer clusters from the disk's (smaller) CHS size than this BPB
       reports - same reasoning compactflash_fat16.cpp's own total_sectors
       rounding already relies on. */
    const uint32_t kCylSectors = kSecPerTrack * kHeads;
    const uint32_t total_sectors =
        ((kPartStart + vol_sectors + kCylSectors - 1u) / kCylSectors) * kCylSectors;

    image_.assign(static_cast<size_t>(total_sectors) * kBytesPerSec, 0u);

    fat_volume_layout::MbrPartition part;
    part.status = 0x80;
    PackChs(kPartStart, part.chs_first);
    part.type = static_cast<uint8_t>(kPartType);
    PackChs(kPartStart + vol_sectors - 1u, part.chs_last);
    part.start_lba = kPartStart;
    part.sectors = vol_sectors;
    fat_volume_layout::WriteMbrPartition(image_.data(), 0, part);
    fat_volume_layout::WriteBootSignature(image_.data());

    uint8_t* bs = image_.data() + static_cast<size_t>(kPartStart) * kBytesPerSec;

    fat_volume_layout::Bpb bpb;
    bpb.jump[0] = 0xEB; bpb.jump[1] = 0x58; bpb.jump[2] = 0x90;
    bpb.oem_name = "MSWIN4.1";
    bpb.bytes_per_sector = static_cast<uint16_t>(kBytesPerSec);
    bpb.sectors_per_cluster = static_cast<uint8_t>(kSecPerClus);
    bpb.reserved_sectors = static_cast<uint16_t>(kReserved);
    bpb.num_fats = static_cast<uint8_t>(kNumFats);
    bpb.media = 0xF8;
    bpb.sectors_per_track = static_cast<uint16_t>(kSecPerTrack);
    bpb.num_heads = static_cast<uint16_t>(kHeads);
    bpb.hidden_sectors = kPartStart;
    bpb.total_sectors32 = vol_sectors;
    fat_volume_layout::WriteBpb(bs, bpb);

    uint8_t padded_label[11];
    std::memset(padded_label, ' ', 11);
    std::memcpy(padded_label, volume_label.data(), std::min<size_t>(11, volume_label.size()));
    std::string label11(reinterpret_cast<char*>(padded_label), 11);

    fat_volume_layout::Fat32Extension ext;
    ext.fat_size32 = fat_sectors;
    ext.root_cluster = kRootClus;
    ext.fsinfo_sector = 1;
    ext.backup_boot_sector = 6;
    ext.volume = {.drive_number = 0x80,
                  .volume_id    = fat_volume_layout::NewVolumeId(),
                  .volume_label = label11.c_str(),
                  .fs_type      = "FAT32   "};
    fat_volume_layout::WriteFat32Extension(bs, ext);
    fat_volume_layout::WriteBootSignature(bs);

    fat_volume_layout::WriteFsInfo(bs + kBytesPerSec, data_clusters - used_clusters,
                                   kRootClus + used_clusters);
    std::memcpy(bs + 6u * kBytesPerSec, bs, kBytesPerSec);

    uint8_t* fat0 = bs + kReserved * kBytesPerSec;
    cerf::le::Put32(fat0 + 0u, 0x0FFFFFF8u);
    cerf::le::Put32(fat0 + 4u, kEoc);
    cerf::le::Put32(fat0 + fat_sectors * kBytesPerSec + 0u, 0x0FFFFFF8u);
    cerf::le::Put32(fat0 + fat_sectors * kBytesPerSec + 4u, kEoc);

    std::deque<const FatNode*> fat_queue{&root};
    while (!fat_queue.empty()) {
        const FatNode* dir = fat_queue.front();
        fat_queue.pop_front();
        for (const auto& c : dir->children) {
            if (c.clusters == 0u) continue;
            WriteFatChain(fat0, fat_sectors, c.first_clus, c.clusters);
            if (c.is_dir) fat_queue.push_back(&c);
        }
    }
    WriteFatChain(fat0, fat_sectors, kRootClus, root.clusters);

    const uint32_t data_start = (kReserved + kNumFats * fat_sectors) * kBytesPerSec;
    WriteDirectoryTable(bs, data_start, kSecPerClus * kBytesPerSec, root, true, 0u, label11);

    sector_count_ = total_sectors;
    return true;
}

bool HostDirectoryFat32Image::ReadSectors(uint64_t lba, uint32_t count, void* dst) {
    if (lba + count > sector_count_) return false;
    std::memcpy(dst, image_.data() + lba * kSectorSize, static_cast<size_t>(count) * kSectorSize);
    return true;
}

bool HostDirectoryFat32Image::WriteSectors(uint64_t lba, uint32_t count, const void* src) {
    if (lba + count > sector_count_) return false;
    std::memcpy(image_.data() + lba * kSectorSize, src, static_cast<size_t>(count) * kSectorSize);
    return true;
}

}
