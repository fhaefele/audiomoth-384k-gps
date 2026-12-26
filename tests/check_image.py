"""Check the application-only binary against the MicroMoth linker layout."""

import struct
import sys
from pathlib import Path

ORIGIN = 0x4000
FLASH_END = 0x40000
STACK_TOP = 0x20008000


def check_image(image: bytes) -> None:
    if not 8 <= len(image) <= FLASH_END - ORIGIN:
        raise ValueError("firmware size outside application flash")
    stack, reset = struct.unpack_from("<II", image)
    if stack != STACK_TOP:
        raise ValueError("unexpected initial stack pointer")
    if not reset & 1 or not ORIGIN + 8 <= reset - 1 < ORIGIN + len(image):
        raise ValueError("invalid Thumb reset vector for application at 0x4000")
    print(f"{len(image)} bytes, initial SP {stack:#x}, reset vector {reset:#x}")


if __name__ == "__main__":
    check_image(Path(sys.argv[1]).read_bytes())
