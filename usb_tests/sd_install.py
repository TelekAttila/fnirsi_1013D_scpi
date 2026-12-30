"""Look at, save or replace the firmware on the scope's SD card over USB.

Usage:
  python sd_install.py <COM port> info
  python sd_install.py <COM port> backup <file>
  python sd_install.py <COM port> install <scope.bin> <backup file> [--empty-card-area]
  python sd_install.py <COM port> convert <bootloader.bin> <updater.bin> <scope.bin> <backup file>

The scope has to run this firmware (a build that has the #SDREAD / #FWBUF / #SDWRITE commands),
usually a development build loaded into RAM over FEL.

Card layout, all in front of the first partition:
  sector 16   boot loader (loaded by the processor's boot ROM)
  sector 80   updater            (old layout, boot loader up to v0.05: the scope program)
  sector 708..713  calibration, settings, display configuration and (firmware 1.01) further
                   settings (never written here)
  sector 750  scope program      (old layout: empty)

info     shows what the card holds. Reads only.
backup   saves the card from sector 0 to the end of the scope program (partition table, boot
         loader, programs, settings), at least sectors 0..1499, to a file.
install  replaces the scope program at sector 750. The card must have the new layout already:
         it refuses when sector 750 holds no program, unless --empty-card-area is given.
convert  turns a card with the old layout into the new one: writes the scope program, then
         the updater, then the boot loader. Use a boot loader that pairs with the scope
         program (upstream "bootloader v0.7.bin" and "updater v0.02r.bin" for v0.27; that
         boot loader starts v1.01 too).

Both writing actions first check every image (header mark, length, checksum), check that
nothing reaches the settings sectors or the partition, and save the card to <backup file>:
everything from sector 0 to the end of the longer of the scope program on the card and the new
one. Each program is written with its first sector last, each sector is read back
by the scope before it answers, and at the end everything is read back and compared.

If writing a scope program or updater is interrupted, the boot loader finds no valid program
and goes on to the updater or to FEL mode. While the BOOT LOADER is being written (a few
seconds) the card cannot start the scope at all: do not switch the scope off, and run the
command again if it fails. The running firmware is in RAM and stays usable.
"""
import os
import re
import struct
import sys
import time
import zlib

import serial

BOOT_LOADER_SECTOR = 16
UPDATER_SECTOR = 80
SETTINGS_FIRST_SECTOR = 708
SETTINGS_LAST_SECTOR = 710
PROGRAM_SECTOR = 750
BACKUP_SECTORS = 1500          # the least a backup holds
SECTOR = 512
CHUNK = 128
EGON_STAMP = 0x5F0A6C39


class ScopeError(Exception):
    pass


class Scope:
    def __init__(self, port_name):
        self.port = serial.Serial(port_name, 115200, timeout=5)
        self.port.dtr = True
        self.port.rts = True
        time.sleep(0.3)
        self.port.reset_input_buffer()

    def close(self):
        self.port.close()

    def command(self, text):
        self.port.write(text.encode("ascii") + b"\n")
        reply = self.port.readline().decode("ascii", errors="replace").strip()
        if not reply:
            raise ScopeError("no reply to %s" % text.split(",")[0])
        return reply

    def read_sector(self, sector):
        reply = self.command("#SDREAD,%d" % sector)
        fields = reply.split(",")
        if fields[:2] != ["#OK", "SDREAD"] or int(fields[2]) != sector or len(fields[3]) != SECTOR * 2:
            raise ScopeError("reading card sector %d failed: %s" % (sector, reply[:60]))
        return bytes.fromhex(fields[3])

    def write_sector(self, sector, data):
        for offset in range(0, SECTOR, CHUNK):
            reply = self.command("#FWBUF,%d,%s" % (offset, data[offset:offset + CHUNK].hex()))
            if reply != "#OK,FWBUF":
                raise ScopeError("sending card sector %d failed: %s" % (sector, reply))
        reply = self.command("#SDWRITE,%d,%d" % (sector, zlib.adler32(data)))
        if reply != "#OK,SDWRITE,%d" % sector:
            raise ScopeError("writing card sector %d failed: %s" % (sector, reply))


def image_problem(image, mark=b"eGON.EXE"):
    """Returns None for a valid program image, otherwise what is wrong with it."""
    if len(image) < SECTOR or len(image) % SECTOR:
        return "size %d is not a multiple of %d" % (len(image), SECTOR)
    if image[4:12] != mark:
        return "no %s header" % mark.decode("ascii")
    length = struct.unpack_from("<I", image, 16)[0]
    if length != len(image):
        return "header says %d bytes, the image has %d" % (length, len(image))
    stored = struct.unpack_from("<I", image, 12)[0]
    words = struct.unpack("<%dI" % (len(image) // 4), image)
    if (sum(words) - stored + EGON_STAMP) & 0xFFFFFFFF != stored:
        return "checksum is wrong"
    return None


def describe(image, mark=b"eGON.EXE"):
    problem = image_problem(image, mark)
    return "%d bytes (%d sectors), checksum 0x%08x, %s" % (
        len(image), len(image) // SECTOR, struct.unpack_from("<I", image, 12)[0],
        "valid" if problem is None else "INVALID: " + problem)


def first_partition_start(scope):
    """Lowest start sector of the partitions in the card's partition table, or None when there is no table."""
    mbr = scope.read_sector(0)
    if mbr[510:512] != b"\x55\xaa":
        return None
    starts = []
    for entry in range(4):
        kind = mbr[446 + entry * 16 + 4]
        start = struct.unpack_from("<I", mbr, 446 + entry * 16 + 8)[0]
        if kind and start:
            starts.append(start)
    return min(starts) if starts else None


def read_sectors(scope, first, count, what):
    data = bytearray()
    for index in range(count):
        data += scope.read_sector(first + index)
        if (index + 1) % 250 == 0:
            print("  %s: read %d of %d sectors" % (what, index + 1, count))
    return bytes(data)


def card_program(scope, sector, mark=b"eGON.EXE"):
    """The program that starts at a card sector as bytes, or None when there is no header."""
    header = scope.read_sector(sector)
    if header[4:12] != mark:
        return None
    length = struct.unpack_from("<I", header, 16)[0]
    sectors = (length + SECTOR - 1) // SECTOR
    if sectors < 1 or sectors > 4096:
        raise ScopeError("the program header at sector %d gives an implausible length (%d bytes)" % (sector, length))
    return header + read_sectors(scope, sector + 1, sectors - 1, "sector %d" % sector)


def program_version(image):
    """A version text found in a program image, for telling the user what it is."""
    for pattern in (rb"BOOT fw v?[0-9.]+", rb"Updater firmware: v[0-9.a-z]+", rb"v[0-9]\.[0-9]{2}[a-z0-9]{0,3}\x00"):
        found = re.search(pattern, image)
        if found:
            return found.group().rstrip(b"\x00").decode("ascii")
    return "unknown version"


def write_program(scope, sector, image, what):
    """Write a program image: header sector cleared first and written last."""
    sectors = len(image) // SECTOR
    started = time.time()
    scope.write_sector(sector, bytes(SECTOR))
    for index in range(1, sectors):
        scope.write_sector(sector + index, image[index * SECTOR:(index + 1) * SECTOR])
        if index % 100 == 0:
            print("  %s: written %d of %d sectors" % (what, index, sectors))
    scope.write_sector(sector, image[:SECTOR])
    print("%s written to sector %d in %.0f s" % (what, sector, time.time() - started))


def verify_program(scope, sector, image, what):
    if read_sectors(scope, sector, len(image) // SECTOR, what) != image:
        raise ScopeError("VERIFY FAILED: %s read back from the card differs from the image" % what)
    print("%s verified" % what)


def backup_sector_count(scope, new_image=None):
    """Sectors a backup has to hold: up to the end of the scope program on the card and of the new one."""
    count = BACKUP_SECTORS
    header = scope.read_sector(PROGRAM_SECTOR)
    if header[4:12] == b"eGON.EXE":
        length = struct.unpack_from("<I", header, 16)[0]
        sectors = (length + SECTOR - 1) // SECTOR
        if sectors > 4096:
            raise ScopeError("the program header at sector %d gives an implausible length (%d bytes)" % (PROGRAM_SECTOR, length))
        count = max(count, PROGRAM_SECTOR + sectors)
    if new_image is not None:
        count = max(count, PROGRAM_SECTOR + len(new_image) // SECTOR)
    return count


def save_backup(scope, path, new_image=None):
    if os.path.exists(path):
        raise ScopeError("the backup file %s exists already; choose another name" % path)
    count = backup_sector_count(scope, new_image)
    data = read_sectors(scope, 0, count, "backup")
    with open(path, "wb") as out:
        out.write(data)
    print("card sectors 0..%d saved to %s" % (count - 1, path))


def load_image(path, mark, what):
    with open(path, "rb") as source:
        image = source.read()
    problem = image_problem(image, mark)
    if problem:
        raise ScopeError("%s is not a valid %s image: %s" % (path, what, problem))
    print("%s image: %s, %s" % (what, describe(image, mark), program_version(image)))
    return image


def show_info(scope):
    for sector, mark, what in ((BOOT_LOADER_SECTOR, b"eGON.BT0", "boot loader"),
                               (UPDATER_SECTOR, b"eGON.EXE", "updater (old layout: scope program)"),
                               (PROGRAM_SECTOR, b"eGON.EXE", "scope program")):
        program = card_program(scope, sector, mark)
        if program is None:
            print("sector %d, %s: nothing" % (sector, what))
        else:
            print("sector %d, %s: %s, %s" % (sector, what, describe(program, mark), program_version(program)))
    print("boot choice byte: %d" % scope.read_sector(SETTINGS_LAST_SECTOR)[0x1F])


def main():
    arguments = sys.argv[1:]
    counts = {"info": (2,), "backup": (3,), "install": (4, 5), "convert": (6,)}
    if len(arguments) < 2 or arguments[1] not in counts or len(arguments) not in counts[arguments[1]]:
        sys.stderr.write(__doc__)
        return 1
    action = arguments[1]
    allow_empty = action == "install" and len(arguments) == 5
    if allow_empty and arguments[4] != "--empty-card-area":
        sys.stderr.write(__doc__)
        return 1

    scope = Scope(arguments[0])
    try:
        print("scope:", scope.command("#VER"))
        partition = first_partition_start(scope)
        print("first partition starts at sector:", partition if partition is not None else "no partition table found")

        if action == "info":
            show_info(scope)
            return 0

        if action == "backup":
            save_backup(scope, arguments[2])
            return 0

        if partition is None:
            raise ScopeError("cannot tell where the first partition starts; not writing")

        if action == "install":
            image = load_image(arguments[2], b"eGON.EXE", "scope program")
            if PROGRAM_SECTOR + len(image) // SECTOR > partition:
                raise ScopeError("the scope program would reach into the partition (sector %d); not writing" % partition)
            if scope.read_sector(PROGRAM_SECTOR)[4:12] != b"eGON.EXE" and not allow_empty:
                raise ScopeError("sector %d holds no scope program: this card does not have the new layout "
                                 "(see convert); not writing" % PROGRAM_SECTOR)
            save_backup(scope, arguments[3], image)
            write_program(scope, PROGRAM_SECTOR, image, "scope program")
            verify_program(scope, PROGRAM_SECTOR, image, "scope program")
            return 0

        # convert
        boot_loader = load_image(arguments[2], b"eGON.BT0", "boot loader")
        updater = load_image(arguments[3], b"eGON.EXE", "updater")
        image = load_image(arguments[4], b"eGON.EXE", "scope program")
        if BOOT_LOADER_SECTOR + len(boot_loader) // SECTOR > UPDATER_SECTOR:
            raise ScopeError("the boot loader would reach into the updater; not writing")
        if UPDATER_SECTOR + len(updater) // SECTOR > SETTINGS_FIRST_SECTOR:
            raise ScopeError("the updater would reach into the settings sectors; not writing")
        if PROGRAM_SECTOR + len(image) // SECTOR > partition:
            raise ScopeError("the scope program would reach into the partition (sector %d); not writing" % partition)
        save_backup(scope, arguments[5], image)

        write_program(scope, PROGRAM_SECTOR, image, "scope program")
        verify_program(scope, PROGRAM_SECTOR, image, "scope program")
        write_program(scope, UPDATER_SECTOR, updater, "updater")
        verify_program(scope, UPDATER_SECTOR, updater, "updater")
        print("writing the boot loader: do not switch the scope off now")
        write_program(scope, BOOT_LOADER_SECTOR, boot_loader, "boot loader")
        verify_program(scope, BOOT_LOADER_SECTOR, boot_loader, "boot loader")
        print("card converted:")
        show_info(scope)
        return 0
    except ScopeError as error:
        print("ERROR: %s" % error)
        return 1
    finally:
        scope.close()


if __name__ == "__main__":
    sys.exit(main())
