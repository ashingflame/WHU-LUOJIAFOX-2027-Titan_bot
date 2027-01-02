/* Keep the shared board layout. Reserve H723XG sectors 6 and 7 exclusively
   for the two trajectory slots. No loadable trajectory section in the ELF. */
INCLUDE ../chassis/STM32H723XG_FLASH_modified.ld
ASSERT(LOADADDR(.data) + SIZEOF(.data) <= 0x080C0000, "Teach firmware overlaps trajectory slots")
ASSERT(ORIGIN(FLASH) + LENGTH(FLASH) == 0x08100000, "Unexpected Flash geometry")
