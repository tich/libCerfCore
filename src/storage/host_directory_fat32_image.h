#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace cerfcore {

/* Builds a complete, valid FAT32 filesystem image in host memory from a real
   host directory tree, recursively - every file and subdirectory under
   root_dir becomes a file or subdirectory on the volume, with the same
   names and the same nesting. Unlike CompactFlashFat32Builder (which places
   a flat list of files at the volume root, for the "Generate CF card"
   automation command), this walks subdirectories, so it can present a
   real, multi-level host directory - for example a captured SD card
   content dump - as a mountable volume with no separate "build an image
   first" step and no host .img file.

   The volume is read-write at the DiskImage-compatible sector interface,
   but a WriteSectors call modifies only this in-memory image, never the
   backing host files: the host directory is a read-only source for the
   volume's initial content, not a mounted passthrough. */
class HostDirectoryFat32Image {
public:
    HostDirectoryFat32Image()                                       = default;
    HostDirectoryFat32Image(const HostDirectoryFat32Image&)            = delete;
    HostDirectoryFat32Image& operator=(const HostDirectoryFat32Image&) = delete;

    static constexpr uint32_t kSectorSize = 512u;

    /* volume_label is padded/truncated to the 11-byte FAT volume label
       field. Returns false (with error set) on any host I/O error walking
       root_dir. */
    bool Build(const std::string& root_dir, const std::string& volume_label, std::string& error);

    uint64_t SectorCount() const { return sector_count_; }

    bool ReadSectors (uint64_t lba, uint32_t count, void*       dst);
    bool WriteSectors(uint64_t lba, uint32_t count, const void* src);

private:
    std::vector<uint8_t> image_;
    uint64_t              sector_count_ = 0;
};

}
